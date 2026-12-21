#!/usr/bin/env python3
"""ST3215 系统辨识数据分析.

输入: OpenOCD+GDB dump 出的 servo_id_log.bin
固件在控制数据角度坐标系(舵机ID1为90~150度)下进行阶跃/多正弦/斜坡激励,
日志中的目标与反馈角度单位均为0.01度.
输出: 控制台模型参数 + servo_id_seg*.csv + servo_id_*.png

用法:
    python tools/servo_id_fit.py servo_id_log.bin
"""

import json
import os
import struct
import sys

import numpy as np
from scipy import signal

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MAGIC = 0x53494432  # "SID2"
HEADER = struct.Struct("<5IhHiiii")    # magic, done, ns, nseg, period_us,
                                        # direction, servo_id, offset_cdeg,
                                        # center_cdeg, min_cdeg, max_cdeg
SEGMENT = struct.Struct("<BBHHh")      # servo_id, test_id, count, period_ms, amplitude_cdeg
MAX_SEGMENTS = 4
SAMPLE_DTYPE = np.dtype([
    ("t_cmd", "<u4"),
    ("t_fdb", "<u4"),
    ("target", "<i2"),    # 控制数据角度, 0.01deg
    ("pos", "<u2"),       # 控制数据角度, 0.01deg
    ("speed", "<i2"),
    ("load", "<i2"),
])
assert HEADER.size == 40
assert SEGMENT.size == 8
assert SAMPLE_DTYPE.itemsize == 16
SAMPLE_BASE = HEADER.size + SEGMENT.size * MAX_SEGMENTS  # 72
DEG_PER_UNIT = 0.087

# 对接 mini-wheellegged-robot 当前配置(rl/mini_wlr/env_cfg.py + 2024.xml)的假设值
RL_SIM_DT_S = 0.005
RL_SERVO_ARM_XML = 0.0234   # 2024.xml 主动关节 armature
RL_SERVO_DAMP_XML = 0.038   # 2024.xml 主动关节 damping
RL_SERVO_FRICTIONLOSS_XML = 0.149
RL_SERVO_LINKAGE_INERTIA_XML = 2.5e-3  # 2024.xml 左前链连杆+轮绕舵机轴粗略贡献(仅用于拆分提示)
RL_SERVO_KP_CURRENT = 37.2
RL_SERVO_KD_CURRENT = 1.23
RL_SERVO_DELAY_STEPS_CURRENT = (0, 6)
ST3215_LOAD_FULL_NM = 2.94  # 负载反馈 ±1000 = ±2.94 N·m (按 RL 模型 forcerange)


def load_log(path):
    data = open(path, "rb").read()
    if len(data) < SAMPLE_BASE:
        raise ValueError("file too small: %d bytes" % len(data))

    (magic, done, ns, nseg, period_us, direction, servo_id,
     offset_cdeg, center_cdeg, min_cdeg, max_cdeg) = HEADER.unpack_from(data, 0)
    if magic != MAGIC:
        raise ValueError("bad magic 0x%08X (expect 0x%08X)" % (magic, MAGIC))
    if nseg > MAX_SEGMENTS:
        raise ValueError("nseg=%d > %d" % (nseg, MAX_SEGMENTS))
    max_samples = (len(data) - SAMPLE_BASE) // SAMPLE_DTYPE.itemsize
    if ns > max_samples:
        raise ValueError("sample_count=%d exceeds file capacity %d" % (ns, max_samples))

    segments = [SEGMENT.unpack_from(data, HEADER.size + i * SEGMENT.size)
                for i in range(nseg)]
    samples = np.frombuffer(data, dtype=SAMPLE_DTYPE, count=ns, offset=SAMPLE_BASE)
    return {
        "done": done,
        "ns": ns,
        "segments": segments,
        "period_us": period_us,
        "direction": direction,
        "servo_id": servo_id,
        "offset_deg": offset_cdeg / 100.0,
        "center_deg": center_cdeg / 100.0,
        "min_deg": min_cdeg / 100.0,
        "max_deg": max_cdeg / 100.0,
        "samples": samples,
    }


def dedup(t, y):
    keep = np.concatenate(([True], np.diff(t) > 1e-9))
    return t[keep], y[keep]


def _json_safe(x):
    if isinstance(x, dict):
        return {k: _json_safe(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_json_safe(v) for v in x]
    if isinstance(x, np.ndarray):
        return _json_safe(x.tolist())
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.floating, float)):
        v = float(x)
        return v if np.isfinite(v) else None
    return x


def decode_load_units(load_raw):
    """ST3215负载反馈: BIT10方向, 低10位幅值(0.1%/unit), 返回带符号原始单位."""
    raw = np.asarray(load_raw).astype(np.uint16)
    mag = (raw & 0x3FF).astype(np.float64)
    return mag * np.where(raw & 0x400, -1.0, 1.0)


def segment_arrays(smp, period_us):
    t0 = float(smp["t_cmd"][0])
    t_cmd = (smp["t_cmd"].astype(np.float64) - t0) * 1e-6
    t_fdb = (smp["t_fdb"].astype(np.float64) - t0) * 1e-6
    t_cmd = np.maximum.accumulate(t_cmd)
    t_fdb = np.maximum.accumulate(t_fdb)

    target = smp["target"].astype(np.float64) * 0.01
    pos = smp["pos"].astype(np.float64) * 0.01
    bad = smp["pos"] == 0xFFFF  # 固件读超时标记
    pos[bad] = np.nan

    fs = 1e6 / period_us
    n = len(smp)
    t = np.arange(n) / fs

    if np.count_nonzero(~bad) < 20:
        raise ValueError("too many read timeouts (%d/%d)" % (np.count_nonzero(bad), n))

    tc, uc = dedup(t_cmd, target)
    tf, yf = dedup(t_fdb[~bad], pos[~bad])
    u = np.interp(t, tc, uc)
    y = np.interp(t, tf, yf)

    raw = {
        "t_s": t_cmd,
        "target_deg": target,
        "pos_deg": pos,
        "error_deg": target - pos,
        "speed_raw": smp["speed"].astype(np.int16),
        "load_raw": smp["load"].astype(np.int16),
    }
    return fs, t, u, y, raw


def arx22(u, y, fs, max_delay_s=0.05):
    """y[k]=a1*y[k-1]+a2*y[k-2]+b1*u[k-d]+b2*u[k-d-1]+bias, 最小二乘."""
    n = len(y)
    dmax = int(round(max_delay_s * fs))
    best = None
    for d in range(dmax + 1):
        k0 = max(2, d + 1)
        if n - k0 < 50:
            continue
        phi = np.column_stack([
            y[k0 - 1:n - 1],
            y[k0 - 2:n - 2],
            u[k0 - d:n - d],
            u[k0 - d - 1:n - d - 1],
            np.ones(n - k0),
        ])
        yk = y[k0:]
        theta, _, _, _ = np.linalg.lstsq(phi, yk, rcond=None)
        yhat = phi @ theta
        denom = np.linalg.norm(yk - np.mean(yk))
        fit = 100.0 * (1.0 - np.linalg.norm(yk - yhat) / denom) if denom > 1e-12 else -np.inf
        if best is None or fit > best["fit"]:
            best = {"d": d, "theta": theta, "fit": fit}

    if best is None:
        return None

    a1, a2, b1, b2 = best["theta"][:4]
    bias = best["theta"][4]
    den = np.array([1.0, -a1, -a2])
    poles = np.roots(den)
    dc = (b1 + b2) / (1.0 - a1 - a2) if abs(1.0 - a1 - a2) > 1e-9 else np.nan

    info = {
        "d": best["d"],
        "delay_ms": best["d"] / fs * 1000.0,
        "a1": a1, "a2": a2, "b1": b1, "b2": b2,
        "bias": bias,
        "fit": best["fit"],
        "dc_gain": dc,
        "poles": poles,
        "fn_hz": np.nan,
        "zeta": np.nan,
    }
    if np.all(np.abs(poles) < 1.0):
        p = poles.astype(np.complex128)
        if np.all(np.abs(p.imag) < 1e-8) and np.all(p.real > 0.0):
            # 两个正实极点: s1,s2 = ln(p)*fs; 等效二阶 wn^2=s1*s2, 2*zeta*wn=-(s1+s2)
            s_real = np.log(p.real) * fs
            if np.all(s_real < 0.0):
                wn = float(np.sqrt(s_real[0] * s_real[1]))
                info["fn_hz"] = wn / (2.0 * np.pi)
                info["zeta"] = -float(s_real[0] + s_real[1]) / (2.0 * wn) if wn > 1e-9 else np.nan
                info["s_poles"] = s_real
        elif np.max(np.abs(p.imag)) >= 1e-8:
            s = np.log(p) * fs
            s_dom = s[int(np.argmax(s.imag))]
            wn = float(abs(s_dom))
            if wn > 1e-9:
                info["fn_hz"] = wn / (2.0 * np.pi)
                info["zeta"] = -float(s_dom.real) / wn
                info["s_poles"] = np.array([s_dom, np.conj(s_dom)])
    return info


def print_arx(tag, info):
    if info is None:
        print("  ARX: fit failed")
        return
    p = info["poles"]
    print("  ARX(2,2,d=%d): a1=%.5f a2=%.5f b1=%.5f b2=%.5f  FIT=%.1f%%" %
          (info["d"], info["a1"], info["a2"], info["b1"], info["b2"], info["fit"]))
    print("    delay=%.2fms  DC_gain=%.4f  poles=%s" %
          (info["delay_ms"], info["dc_gain"],
           ", ".join("%.4f%+.4fj" % (z.real, z.imag) for z in p)))
    if np.isfinite(info["fn_hz"]):
        print("    equivalent 2nd-order: fn=%.2fHz zeta=%.3f" % (info["fn_hz"], info["zeta"]))


def step_metrics(t, u, y, fs):
    edges = np.where(np.abs(np.diff(u)) > 1.0)[0] + 1
    out = []
    for i, e in enumerate(edges):
        next_e = edges[i + 1] if i + 1 < len(edges) else len(t)
        pre0 = max(0, e - int(0.1 * fs))
        y_prev = float(np.mean(y[pre0:e]))
        tail0 = max(e, next_e - int(0.15 * fs))
        y_ss = float(np.mean(y[tail0:next_e])) if next_e - tail0 > 5 else float(y[-1])
        amp = y_ss - y_prev

        seg = y[e:next_e]
        d = 1.0 if amp >= 0 else -1.0
        rel = (seg - y_prev) * d

        onset_ms = np.nan
        rise_ms = np.nan
        if abs(amp) > 1.0:
            i_on = np.where(rel >= 0.02 * abs(amp))[0]
            if i_on.size:
                onset_ms = i_on[0] / fs * 1000.0
            i10 = np.where(rel >= 0.1 * abs(amp))[0]
            i90 = np.where(rel >= 0.9 * abs(amp))[0]
            if i10.size and i90.size and i90[0] >= i10[0]:
                rise_ms = (i90[0] - i10[0]) / fs * 1000.0

            extreme = float(np.max(rel)) / abs(amp) * 100.0
            overshoot = max(0.0, extreme - 100.0)

            outside = np.where(np.abs(seg - y_ss) > 0.02 * abs(amp))[0]
            settle_ms = (outside[-1] + 1) / fs * 1000.0 if outside.size else 0.0
        else:
            overshoot = np.nan
            settle_ms = np.nan

        out.append({
            "t_s": float(t[e]),
            "from_deg": y_prev,
            "to_deg": y_ss,
            "onset_ms": float(onset_ms),
            "rise_ms": float(rise_ms),
            "overshoot_pct": float(overshoot),
            "settle_ms": float(settle_ms),
        })
        print("    step @%.3fs: %+.1f -> %+.1f deg | onset(2%%)=%.1fms rise(10-90%%)=%.1fms overshoot=%.1f%% settle(2%%)=%.1fms" %
              (t[e], y_prev, y_ss, onset_ms, rise_ms, overshoot, settle_ms))
    return out


def slew_metrics(t, u, y, fs):
    edges = np.where(np.abs(np.diff(u)) > 1.0)[0] + 1
    win = max(5, int(round(0.03 * fs)) | 1)
    if len(y) <= win or not len(edges):
        return {"slew_max_dps": np.nan, "slew_min_dps": np.nan}
    omega = signal.savgol_filter(y, win, 2, deriv=1, delta=1.0 / fs)
    om = omega[min(len(y) - 1, int(edges[0])):]
    return {"slew_max_dps": float(np.max(om)), "slew_min_dps": float(np.min(om))}


def multisine_frf(u, y, fs, period_s=2.0):
    """多正弦稳态段: 取最后两个整周期, 整周期FFT得到频响; 两周期差异作为重复性指标."""
    nper = int(round(period_s * fs))
    if len(u) < 2 * nper:
        raise ValueError("multisine segment shorter than 2 periods")

    f = np.fft.rfftfreq(nper, 1.0 / fs)

    def h_of(uu, yy):
        U = np.fft.rfft(uu)
        Y = np.fft.rfft(yy)
        mag = np.abs(U)
        sel = (mag > 0.15 * np.max(mag)) & (f >= 0.3) & (f <= 10.0)
        return sel, Y / (U + 1e-12)

    sel, h1 = h_of(u[-2 * nper:-nper], y[-2 * nper:-nper])
    _, h2 = h_of(u[-nper:], y[-nper:])
    h = 0.5 * (h1 + h2)
    repeat = 1.0 - float(np.median(np.abs(h1[sel] - h2[sel]) /
                                   (np.abs(h1[sel]) + np.abs(h2[sel]) + 1e-12)))
    return f[sel], h[sel], repeat


def ramp_metrics(t, u, y, fs, center_deg, max_lag_s=0.10):
    """斜坡输入跟踪: 负载下增益/偏置/延迟与跟踪误差."""
    u_rel = u - center_deg
    y_rel = y - center_deg
    n = len(y)
    max_lag = int(round(max_lag_s * fs))
    if n <= 2 * max_lag + 20:
        max_lag = max(1, (n - 20) // 2)
    idx = np.arange(max_lag, n - max_lag)
    if len(idx) < 10:
        raise ValueError("ramp segment too short")

    yy = y_rel[idx]
    best = None
    for lag in range(-max_lag, max_lag + 1):
        A = np.column_stack([u_rel[idx - lag], np.ones(len(idx))])
        theta, _, _, _ = np.linalg.lstsq(A, yy, rcond=None)
        yhat = A @ theta
        err = yy - yhat
        denom = np.linalg.norm(yy - np.mean(yy))
        fit = 100.0 * (1.0 - np.linalg.norm(err) / denom) if denom > 1e-12 else -np.inf
        if best is None or fit > best["fit"]:
            best = {"lag": lag, "gain": theta[0], "bias": theta[1], "fit": fit}

    track_err = u - y
    return {
        "lag_ms": best["lag"] / fs * 1000.0,
        "gain": best["gain"],
        "bias_deg": best["bias"],
        "fit": best["fit"],
        "err_rms": float(np.sqrt(np.mean(track_err ** 2))),
        "err_max": float(np.max(np.abs(track_err))),
    }


def load_torque_on_grid(t, raw, fs):
    units = decode_load_units(raw["load_raw"])
    # 正方向运动时负载反馈为负, 取负号得到电机输出力矩方向
    torque = -units * (ST3215_LOAD_FULL_NM / 1000.0)
    valid = np.isfinite(raw["pos_deg"]) & np.isfinite(raw["t_s"])
    if np.count_nonzero(valid) < 20:
        return np.full_like(t, np.nan, dtype=float)
    tt, yy = dedup(raw["t_s"][valid], torque[valid])
    return np.interp(t, tt, yy)


def load_analysis(step_t, step_u, step_y, step_raw, step_fs,
                  ramp_t, ramp_y, ramp_raw, ramp_fs):
    """从负载反馈估计等效惯量/恒速阻力; 假设1000单位=ST3215_LOAD_FULL_NM."""
    result = {
        "torque_scale_nm_per_1000units": ST3215_LOAD_FULL_NM,
        "j_eff_kgm2": np.nan,
        "j_fit_r2": np.nan,
        "j_fit_samples": 0,
        "drag_torque_const_speed_nm": np.nan,
        "drag_positive_nm": np.nan,
        "drag_negative_nm": np.nan,
        "const_speed_radps": np.nan,
        "drag_equiv_viscous_nms_rad": np.nan,
        "peak_abs_torque_nm": np.nan,
        "j_eff_interpretation": "舵机关节总等效惯量(含装机五连杆+轮), 不是空载舵机armature",
        "drag_interpretation": "恒速总阻力(舵机内部+连杆/轮摩擦+重力), 未剥离被动关节/重力分量",
        "note": "负载换算按1000unit=2.94N·m; 恒速段只能得到总阻力矩, 粘滞与库仑不可分",
    }
    win_s = max(7, int(round(0.075 * step_fs)) | 1)
    if len(step_y) > win_s and step_fs > 0:
        theta = np.deg2rad(step_y)
        omega = signal.savgol_filter(theta, win_s, 2, deriv=1, delta=1.0 / step_fs)
        alpha = signal.savgol_filter(theta, win_s, 2, deriv=2, delta=1.0 / step_fs)
        tau = load_torque_on_grid(step_t, step_raw, step_fs)
        edges = np.where(np.abs(np.diff(step_u)) > 1.0)[0] + 1
        t_start = step_t[edges[0]] if len(edges) else step_t[0]
        mask = (step_t >= t_start) & (np.abs(omega) > 0.05) & np.isfinite(tau)
        if np.count_nonzero(mask) > 20:
            A = np.column_stack([alpha[mask], omega[mask], np.ones(np.count_nonzero(mask))])
            theta_fit, _, _, _ = np.linalg.lstsq(A, tau[mask], rcond=None)
            yhat = A @ theta_fit
            resid = tau[mask] - yhat
            denom = float(np.sum((tau[mask] - np.mean(tau[mask])) ** 2))
            result["j_eff_kgm2"] = float(theta_fit[0])
            result["j_fit_r2"] = float(1.0 - np.sum(resid ** 2) / denom) if denom > 1e-12 else np.nan
            result["j_fit_samples"] = int(np.count_nonzero(mask))
        all_tau = tau[np.isfinite(tau)]
        if len(all_tau):
            result["peak_abs_torque_nm"] = float(np.max(np.abs(all_tau)))
    win_r = max(7, int(round(0.075 * ramp_fs)) | 1)
    if len(ramp_y) > win_r and ramp_fs > 0:
        theta = np.deg2rad(ramp_y)
        omega = signal.savgol_filter(theta, win_r, 2, deriv=1, delta=1.0 / ramp_fs)
        alpha = signal.savgol_filter(theta, win_r, 2, deriv=2, delta=1.0 / ramp_fs)
        tau = load_torque_on_grid(ramp_t, ramp_raw, ramp_fs)
        mask = (np.abs(omega) > 0.3) & (np.abs(alpha) < 2.0) & np.isfinite(tau)
        if np.count_nonzero(mask) > 10:
            mp = mask & (omega > 0)
            mn = mask & (omega < 0)
            drag_p = float(np.median(np.abs(tau[mp]))) if np.count_nonzero(mp) else np.nan
            drag_n = float(np.median(np.abs(tau[mn]))) if np.count_nonzero(mn) else np.nan
            vals = [v for v in (drag_p, drag_n) if np.isfinite(v)]
            wmed = float(np.median(np.abs(omega[mask])))
            drag = float(np.mean(vals)) if vals else np.nan
            result.update({
                "drag_torque_const_speed_nm": drag,
                "drag_positive_nm": drag_p,
                "drag_negative_nm": drag_n,
                "const_speed_radps": wmed,
                "drag_equiv_viscous_nms_rad": drag / wmed if wmed > 1e-9 else np.nan,
            })
    return result


def _model_eval(p, f, kind):
    w = 2.0 * np.pi * f
    if kind == "first":
        k, tau, td = p
        return k / (1.0 + 1j * w * tau) * np.exp(-1j * w * td)
    k, fn, zeta, td = p
    wn = 2.0 * np.pi * fn
    return k / (1.0 - (w / wn) ** 2 + 1j * 2.0 * zeta * w / wn) * np.exp(-1j * w * td)


def _fit_model(f, h, kind):
    from scipy.optimize import least_squares

    if kind == "first":
        p0 = [1.0, 0.05, 0.005]
        lb = [0.1, 0.001, 0.0]
        ub = [2.0, 1.0, 0.05]
    else:
        p0 = [1.0, 3.0, 0.8, 0.005]
        lb = [0.1, 0.2, 0.1, 0.0]
        ub = [2.0, 20.0, 2.0, 0.05]

    scale = np.abs(h) + 1e-6

    def resid(p):
        hm = _model_eval(p, f, kind)
        return np.concatenate([(hm.real - h.real) / scale, (hm.imag - h.imag) / scale])

    res = least_squares(resid, p0, bounds=(lb, ub), max_nfev=5000)
    err = np.sqrt(np.mean(np.abs(_model_eval(res.x, f, kind) - h) ** 2)) / \
        np.sqrt(np.mean(np.abs(h) ** 2)) * 100.0
    return res.x, float(err)


def bandwidth_from_points(f, h):
    mag = np.abs(h)
    low = mag[f <= 1.5]
    if not len(low):
        return np.nan
    g0 = float(np.median(low))
    idx = np.where(mag < g0 / np.sqrt(2.0))[0]
    if not idx.size:
        return np.nan
    i = idx[0]
    if i == 0:
        return float(f[0])
    f1, f2 = f[i - 1], f[i]
    m1, m2 = mag[i - 1], mag[i]
    return float(f1 + (g0 / np.sqrt(2.0) - m1) * (f2 - f1) / (m2 - m1 + 1e-12))


def plot_step(t, u, y, test_id, amp_deg, out_dir):
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    ax[0].plot(t, u, "--", label="target")
    ax[0].plot(t, y, label="position")
    ax[0].set_ylabel("control angle [deg]")
    ax[0].set_title("ST3215 step response (servo %d, +/-%.1f deg)" % (test_id, amp_deg))
    ax[0].grid(True)
    ax[0].legend(loc="best")
    ax[1].plot(t, u - y, label="tracking error")
    ax[1].set_xlabel("time [s]")
    ax[1].set_ylabel("error [deg]")
    ax[1].grid(True)
    ax[1].legend(loc="best")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "servo_id_step.png"), dpi=130)
    plt.close(fig)


def plot_ramp(t, u, y, amp_deg, min_deg, max_deg, out_dir):
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    ax[0].plot(t, u, "--", label="target")
    ax[0].plot(t, y, label="position")
    ax[0].set_ylabel("control angle [deg]")
    ax[0].set_title("ST3215 ramp response (%.0f..%.0f deg, +/-%.1f deg)" %
                    (min_deg, max_deg, amp_deg))
    ax[0].grid(True)
    ax[0].legend(loc="best")
    ax[1].plot(t, u - y, label="tracking error")
    ax[1].set_xlabel("time [s]")
    ax[1].set_ylabel("error [deg]")
    ax[1].grid(True)
    ax[1].legend(loc="best")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "servo_id_ramp.png"), dpi=130)
    plt.close(fig)


def plot_multisine(t, u, y, f, h, p1, p2, servo_id, test_id, amp_deg, out_dir):
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    ax[0, 0].plot(t, u, "--", label="target")
    ax[0, 0].plot(t, y, label="position")
    ax[0, 0].set_title("multisine %d: servo %d, %.1f deg/tone, 0.5-8Hz" %
                       (test_id, servo_id, amp_deg))
    ax[0, 0].set_xlabel("time [s]")
    ax[0, 0].set_ylabel("control angle [deg]")
    ax[0, 0].grid(True)
    ax[0, 0].legend(loc="best")

    ff = np.logspace(np.log10(0.45), np.log10(9.0), 200)
    mag_db = 20.0 * np.log10(np.maximum(np.abs(h), 1e-9))
    ax[0, 1].semilogx(f, mag_db, "o-", label="measured")
    ax[0, 1].semilogx(ff, 20.0 * np.log10(np.maximum(np.abs(_model_eval(p1, ff, "first")), 1e-9)),
                      "--", label="1st-order fit")
    ax[0, 1].semilogx(ff, 20.0 * np.log10(np.maximum(np.abs(_model_eval(p2, ff, "second")), 1e-9)),
                      ":", label="2nd-order fit")
    ax[0, 1].axhline(-3.0, color="r", ls=":", label="-3dB")
    ax[0, 1].set_xlim(0.4, 10)
    ax[0, 1].set_xlabel("frequency [Hz]")
    ax[0, 1].set_ylabel("magnitude [dB]")
    ax[0, 1].grid(True, which="both")
    ax[0, 1].legend(loc="best")

    ph = np.unwrap(np.angle(h)) * 180.0 / np.pi
    ax[1, 0].semilogx(f, ph, "o-", label="measured")
    ax[1, 0].semilogx(ff, np.unwrap(np.angle(_model_eval(p1, ff, "first"))) * 180.0 / np.pi,
                      "--", label="1st-order fit")
    ax[1, 0].semilogx(ff, np.unwrap(np.angle(_model_eval(p2, ff, "second"))) * 180.0 / np.pi,
                      ":", label="2nd-order fit")
    ax[1, 0].set_xlim(0.4, 10)
    ax[1, 0].set_xlabel("frequency [Hz]")
    ax[1, 0].set_ylabel("phase [deg]")
    ax[1, 0].grid(True, which="both")
    ax[1, 0].legend(loc="best")

    ax[1, 1].plot(t, u - y, label="tracking error")
    ax[1, 1].set_xlabel("time [s]")
    ax[1, 1].set_ylabel("error [deg]")
    ax[1, 1].grid(True)
    ax[1, 1].legend(loc="best")

    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "servo_id_multisine%d.png" % test_id), dpi=130)
    plt.close(fig)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "servo_id_log.bin"
    log = load_log(path)
    center_deg = log["center_deg"]
    min_deg = log["min_deg"]
    max_deg = log["max_deg"]
    period_us = log["period_us"] or 5000
    fs_nom = 1e6 / period_us
    out_dir = os.path.dirname(os.path.abspath(path))

    print("file      : %s (%d bytes)" % (os.path.abspath(path), os.path.getsize(path)))
    print("done      : %d%s" % (log["done"], "" if log["done"] else "  (未完成, 数据可能不完整)"))
    print("servo     : id=%d dir=%d offset=%.2fdeg control_range=[%.2f, %.2f]deg center=%.2fdeg" %
          (log["servo_id"], log["direction"], log["offset_deg"],
           min_deg, max_deg, center_deg))
    print("samples   : %d, segments: %d, fs: %.1f Hz" % (log["ns"], len(log["segments"]), fs_nom))

    if log["ns"] == 0:
        print("no samples")
        return

    offset = 0
    step_parsed = None
    ramp_parsed = None
    step_fit = None
    step_results = []
    slew = {"slew_max_dps": np.nan, "slew_min_dps": np.nan}
    ramp_result = None
    multisine_results = {}

    for idx, (sid, test_id, count, period_ms, amp_cdeg) in enumerate(log["segments"]):
        count = min(count, log["ns"] - offset)
        smp = log["samples"][offset:offset + count]
        offset += count
        if count < 50:
            print("[seg %d] too few samples (%d), skip" % (idx, count))
            continue

        fs, t, u, y, raw = segment_arrays(smp, period_us)
        amp_deg = amp_cdeg / 100.0
        if test_id == 0:
            amp_label = "step amp"
        elif test_id == 3:
            amp_label = "ramp amp"
        else:
            amp_label = "tone amp"
        print("\n[seg %d] test=%d servo=%d %s=%.2fdeg samples=%d (%.2fs)" %
              (idx, test_id, sid, amp_label, amp_deg, count, t[-1]))

        csv = os.path.join(out_dir, "servo_id_seg%d.csv" % test_id)
        np.savetxt(csv,
                   np.column_stack([raw["t_s"], raw["target_deg"], raw["pos_deg"],
                                    raw["error_deg"], raw["speed_raw"], raw["load_raw"]]),
                   delimiter=",", fmt="%.6f",
                   header="time_s,target_deg,pos_deg,error_deg,speed_raw,load_raw",
                   comments="")
        print("  saved %s" % csv)

        if test_id == 0:
            info = arx22(u - center_deg, y - center_deg, fs)
            print_arx("ARX", info)
            step_results = step_metrics(t, u, y, fs)
            slew = slew_metrics(t, u, y, fs)
            print("    slew(30ms smooth): max=%.1f dps min=%.1f dps" %
                  (slew["slew_max_dps"], slew["slew_min_dps"]))
            plot_step(t, u, y, sid, amp_deg, out_dir)
            print("  saved servo_id_step.png")
            step_fit = info
            step_parsed = (fs, t, u, y, raw)
        elif test_id == 3:
            m = ramp_metrics(t, u, y, fs, center_deg)
            print("    RAMP: gain=%.3f bias=%.2fdeg lag=%.1fms fit=%.1f%% tracking_err_rms=%.2f max=%.2fdeg" %
                  (m["gain"], m["bias_deg"], m["lag_ms"], m["fit"], m["err_rms"], m["err_max"]))
            plot_ramp(t, u, y, amp_deg, min_deg, max_deg, out_dir)
            print("  saved servo_id_ramp.png")
            ramp_result = m
            ramp_parsed = (fs, t, u, y, raw)
        else:
            # 多正弦: 频域整周期估计比ARX时域拟合可靠, 这里只报FRF与连续模型
            f, h, repeat = multisine_frf(u - center_deg, y - center_deg, fs)
            bw = bandwidth_from_points(f, h)
            g0 = float(np.median(np.abs(h[f <= 1.5])))
            p1, e1 = _fit_model(f, h, "first")
            p2, e2 = _fit_model(f, h, "second")

            print("    FRF: |H|(<=1.5Hz)=%.3f (%.2f dB)  -3dB band ~%.2fHz  2-period repeatability=%.3f" %
                  (g0, 20.0 * np.log10(g0) if g0 > 0 else np.nan, bw, repeat))
            print("    fit 1st-order+delay: K=%.3f tau=%.1fms Td=%.1fms  err=%.1f%%" %
                  (p1[0], p1[1] * 1000.0, p1[2] * 1000.0, e1))
            print("    fit 2nd-order+delay: K=%.3f fn=%.2fHz zeta=%.2f Td=%.1fms  err=%.1f%%" %
                  (p2[0], p2[1], p2[2], p2[3] * 1000.0, e2))

            pos_v = raw["pos_deg"][np.isfinite(raw["pos_deg"])]
            pos_pp = float(np.max(pos_v) - np.min(pos_v)) if len(pos_v) else np.nan
            target_pp = float(np.max(u) - np.min(u))
            zero_frac = float(np.mean(np.diff(pos_v) == 0.0)) if len(pos_v) > 1 else np.nan
            print("    signal: pos_pp=%.2fdeg target_pp=%.2fdeg zero-diff_frac=%.2f" %
                  (pos_pp, target_pp, zero_frac))
            multisine_results[int(test_id)] = {
                "frf_low_gain": g0,
                "bw_from_points_hz": float(bw),
                "repeatability": float(repeat),
                "fit1": {"K": float(p1[0]), "tau_ms": float(p1[1] * 1000.0),
                         "Td_ms": float(p1[2] * 1000.0), "err_pct": float(e1)},
                "fit2": {"K": float(p2[0]), "fn_hz": float(p2[1]),
                         "zeta": float(p2[2]), "Td_ms": float(p2[3] * 1000.0),
                         "err_pct": float(e2)},
                "position_pp_deg": pos_pp,
                "target_pp_deg": target_pp,
                "zero_diff_fraction": zero_frac,
            }
            plot_multisine(t, u, y, f, h, p1, p2, sid, test_id, amp_deg, out_dir)
            print("  saved servo_id_multisine%d.png" % test_id)

    load_res = None
    if step_parsed is not None and ramp_parsed is not None:
        step_fs, step_t, step_u, step_y, step_raw = step_parsed
        ramp_fs, ramp_t, _ramp_u, ramp_y, ramp_raw = ramp_parsed
        load_res = load_analysis(step_t, step_u, step_y, step_raw, step_fs,
                                 ramp_t, ramp_y, ramp_raw, ramp_fs)
        print("\n[LOAD] J_eff_total(含连杆/轮)=%.4f kg·m² (R²=%.3f, n=%d) | drag=%.3f N·m @ ±%.2f rad/s (等效粘滞 %.3f N·m·s/rad) | peak=%.3f N·m" %
              (load_res["j_eff_kgm2"], load_res["j_fit_r2"], load_res["j_fit_samples"],
               load_res["drag_torque_const_speed_nm"], load_res["const_speed_radps"],
               load_res["drag_equiv_viscous_nms_rad"], load_res["peak_abs_torque_nm"]))
        print("       (换算假设1000负载单位=%.2f N·m; 恒速负载只能给总阻力, 粘滞/库仑不可分)" %
              ST3215_LOAD_FULL_NM)

    large_ms = multisine_results.get(1) or multisine_results.get(2) or {}
    frf_td_ms = large_ms.get("fit2", {}).get("Td_ms", np.nan)
    arx_delay_ms = step_fit["delay_ms"] if step_fit is not None else np.nan
    onsets = [s["onset_ms"] for s in step_results if np.isfinite(s["onset_ms"])]
    onset_med = float(np.median(onsets)) if onsets else np.nan

    rl_equivalent = {
        "SERVO_KP_current": RL_SERVO_KP_CURRENT,
        "SERVO_KD_current": RL_SERVO_KD_CURRENT,
        "delay_steps_current": list(RL_SERVO_DELAY_STEPS_CURRENT),
    }
    if step_fit is not None and np.isfinite(step_fit.get("fn_hz", np.nan)):
        fn = step_fit["fn_hz"]
        zeta = step_fit["zeta"]
        wn = 2.0 * np.pi * fn

        def pd_for(j_eff):
            return {
                "SERVO_KP_eq_Nm_per_rad": float(j_eff * wn * wn),
                "SERVO_KD_eq_Nms_per_rad": float(2.0 * zeta * j_eff * wn - RL_SERVO_DAMP_XML),
            }

        rl_equivalent["using_xml_armature"] = {
            "armature_kgm2": RL_SERVO_ARM_XML,
            "damping_nms_rad": RL_SERVO_DAMP_XML,
            **pd_for(RL_SERVO_ARM_XML),
        }
        j_total_xml = RL_SERVO_ARM_XML + RL_SERVO_LINKAGE_INERTIA_XML
        rl_equivalent["using_xml_total_inertia_estimate"] = {
            "armature_kgm2": RL_SERVO_ARM_XML,
            "linkage_wheel_inertia_estimate_kgm2": RL_SERVO_LINKAGE_INERTIA_XML,
            "total_inertia_kgm2": j_total_xml,
            **pd_for(j_total_xml),
            "note": "连杆+轮惯量为按2024.xml几何的粗估; 精确值需MuJoCo计算安装姿态质量阵",
        }
        if load_res is not None and np.isfinite(load_res.get("drag_torque_const_speed_nm", np.nan)):
            eq_kd = rl_equivalent["using_xml_armature"]["SERVO_KD_eq_Nms_per_rad"]
            omega = load_res["const_speed_radps"]
            pred_drag = (eq_kd + RL_SERVO_DAMP_XML) * omega + RL_SERVO_FRICTIONLOSS_XML
            rl_equivalent["drag_check_with_xml_and_eq_Nm"] = {
                "measured_drag_nm": load_res["drag_torque_const_speed_nm"],
                "predicted_with_eq_and_xml_nm": float(pred_drag),
                "const_speed_radps": omega,
                "frictionloss_xml_Nm": RL_SERVO_FRICTIONLOSS_XML,
                "note": "measured drag含连杆/轮重力与摩擦, 对比仅作数量级校验",
            }
        if load_res is not None and np.isfinite(load_res.get("j_eff_kgm2", np.nan)):
            j_load = load_res["j_eff_kgm2"]
            rl_equivalent["using_load_total_inertia"] = {
                "j_eff_total_at_joint_incl_linkage_kgm2": float(j_load),
                "suggested_armature_kgm2": float(j_load - RL_SERVO_LINKAGE_INERTIA_XML),
                **pd_for(j_load),
                "note": "负载J_eff已含装着的连杆/轮; 直接写入XML armature会与XML连杆/轮惯量重复计入",
            }

    rl_summary = {
        "robot_project": "mini-wheellegged-robot",
        "log_file": os.path.abspath(path),
        "servo_id": log["servo_id"],
        "direction": log["direction"],
        "control_range_deg": [min_deg, max_deg],
        "center_deg": center_deg,
        "experiment_conditions": {
            "mounted_linkage": True,
            "servo_joint": "ID1 = servo_fl (left-front active joint)" if log["servo_id"] == 1 else "servo %d" % log["servo_id"],
            "unloaded_baseline": False,
            "posture": "control angle 120deg center, step +/-10deg, ramp 90..150deg",
            "closed_loop_includes_linkage": True,
            "load_feedback_includes_linkage_wheel_gravity_friction_inertia": True,
        },
        "quantization": {
            "position_lsb_deg": DEG_PER_UNIT,
            "position_lsb_rad": float(np.deg2rad(DEG_PER_UNIT)),
        },
        "command_delay": {
            "frf_td_ms": frf_td_ms,
            "frf_td_steps_at_5ms": frf_td_ms / (RL_SIM_DT_S * 1000.0) if np.isfinite(frf_td_ms) else np.nan,
            "arx_delay_ms": arx_delay_ms,
            "arx_delay_steps_at_5ms": arx_delay_ms / (RL_SIM_DT_S * 1000.0) if np.isfinite(arx_delay_ms) else np.nan,
            "step_onset_median_ms": onset_med,
            "step_onset_steps_at_5ms": onset_med / (RL_SIM_DT_S * 1000.0) if np.isfinite(onset_med) else np.nan,
        },
        "closed_loop": {
            "arx_fit_pct": step_fit["fit"] if step_fit is not None else np.nan,
            "dc_gain": step_fit["dc_gain"] if step_fit is not None else np.nan,
            "fn_hz": step_fit["fn_hz"] if step_fit is not None else np.nan,
            "zeta": step_fit["zeta"] if step_fit is not None else np.nan,
            "steps": step_results,
            "slew": slew,
            "multisine": multisine_results,
            "ramp": ramp_result,
        },
        "load_feedback": load_res,
        "rl_equivalent": rl_equivalent,
        "not_identifiable": [
            "SERVO torque limit: 测试峰值负载%.2f N·m < %.2f N·m, 未饱和, 无法辨识" %
            (load_res["peak_abs_torque_nm"] if load_res else np.nan, ST3215_LOAD_FULL_NM),
            "粘滞阻尼与库仑摩擦无法从单一恒速段分离",
            "内环真实PID参数/指令限速器结构: 仅能得到闭环等效参数",
            "只测了装连杆的ID1(左前关节), 无空载对照/其余关节/姿态对比, 无法分离舵机内部与连杆/轮负载",
            "连杆/轮重力、被动关节摩擦与舵机自身摩擦/惯量不可分",
            "编码器零点漂移/回差/迟滞",
            "负载反馈换算依赖假设: 1000单位 = 2.94 N·m",
        ],
    }

    print("\n=== RL 参数汇总 (mini-wheellegged-robot) ===")
    if step_fit is not None:
        print("  闭环: K=%.3f fn=%.2fHz zeta=%.3f | ARX delay=%.1fms | FRF Td=%.1fms | step onset=%.1fms" %
              (step_fit["dc_gain"], step_fit["fn_hz"], step_fit["zeta"],
               arx_delay_ms, frf_td_ms, onset_med))
        print("  指令斜率(30ms平滑): max=%.1f dps min=%.1f dps" %
              (slew["slew_max_dps"], slew["slew_min_dps"]))
    if load_res is not None:
        print("  负载(装机含连杆/轮): J_eff_total=%.4f kg·m² (R²=%.3f), drag=%.3f N·m @ ±%.2f rad/s, peak=%.3f N·m" %
              (load_res["j_eff_kgm2"], load_res["j_fit_r2"],
               load_res["drag_torque_const_speed_nm"], load_res["const_speed_radps"],
               load_res["peak_abs_torque_nm"]))
    if "using_xml_armature" in rl_equivalent:
        eq = rl_equivalent["using_xml_armature"]
        print("  等效PD(仅XML armature=%.4f, damping=%.4f): SERVO_KP≈%.3f (当前%.1f), SERVO_KD≈%.3f (当前%.2f)" %
              (eq["armature_kgm2"], eq["damping_nms_rad"],
               eq["SERVO_KP_eq_Nm_per_rad"], RL_SERVO_KP_CURRENT,
               eq["SERVO_KD_eq_Nms_per_rad"], RL_SERVO_KD_CURRENT))
        if "drag_check_with_xml_and_eq_Nm" in rl_equivalent:
            dc = rl_equivalent["drag_check_with_xml_and_eq_Nm"]
            print("  阻力校验: 实测总drag=%.3f N·m @ %.2f rad/s; 等效KD+XML damping/frictionloss预测=%.3f N·m" %
                  (dc["measured_drag_nm"], dc["const_speed_radps"], dc["predicted_with_eq_and_xml_nm"]))
    if "using_xml_total_inertia_estimate" in rl_equivalent:
        eq = rl_equivalent["using_xml_total_inertia_estimate"]
        print("  等效PD(XML armature+连杆/轮粗估总惯量=%.4f): SERVO_KP≈%.3f, SERVO_KD≈%.3f" %
              (eq["total_inertia_kgm2"], eq["SERVO_KP_eq_Nm_per_rad"], eq["SERVO_KD_eq_Nms_per_rad"]))
    if "using_load_total_inertia" in rl_equivalent:
        eq = rl_equivalent["using_load_total_inertia"]
        print("  等效PD(负载测得总惯量=%.4f, 含连杆/轮): SERVO_KP≈%.3f, SERVO_KD≈%.3f; 若写XML armature建议≈%.4f(扣除连杆/轮粗估)" %
              (eq["j_eff_total_at_joint_incl_linkage_kgm2"],
               eq["SERVO_KP_eq_Nm_per_rad"], eq["SERVO_KD_eq_Nms_per_rad"],
               eq["suggested_armature_kgm2"]))
    print("  延迟: FRF Td=%.1fms(%.1f step@5ms), ARX=%.1fms(%.1f step), onset=%.1fms(%.1f step); 当前env_cfg steps=(%d,%d)" %
          (frf_td_ms, frf_td_ms / 5.0, arx_delay_ms, arx_delay_ms / 5.0,
           onset_med, onset_med / 5.0,
           RL_SERVO_DELAY_STEPS_CURRENT[0], RL_SERVO_DELAY_STEPS_CURRENT[1]))
    print("  不可辨识: 扭矩上限(峰值未饱和), 粘滞/库仑分离, 内环真实PID结构, 舵机内部与连杆/轮负载分离, 零点漂移/回差")
    print("  注: 闭环与负载量均含装着的五连杆+轮; J_eff/drag为关节总等效量, 不是空载舵机参数")

    saved = os.path.join(out_dir, "servo_rl_params.json")
    with open(saved, "w", encoding="utf-8") as f:
        json.dump(_json_safe(rl_summary), f, ensure_ascii=False, indent=2)
    print("  saved %s" % saved)

    print("\nnote: 本次ID1(左前主动关节)装着五连杆+轮测试, 闭环与负载量均含连杆/轮负载;")
    print("      J_eff/drag为舵机关节总等效量, 不是空载舵机参数; 做控制建模建议补测空载/其他关节对照.")


if __name__ == "__main__":
    main()
