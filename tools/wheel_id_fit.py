#!/usr/bin/env python3
"""G431 单轮速度系统辨识数据分析.

输入: OpenOCD+GDB dump 出的 wheel_id_log.bin (WHEEL_ID_MODE=1 编译生成)
激励: 阶跃(0 -> +300 -> -300 -> 0 dps) + 多正弦(0.5~8Hz) + 斜坡(0 -> +450 -> -450 -> 0 dps)
输出: 控制台模型参数 + wheel_id_seg*.csv + wheel_id_*.png

用法:
    python tools/wheel_id_fit.py wheel_id_log.bin
"""

import json
import os
import struct
import sys

import numpy as np

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MAGIC = 0x57494431  # "WID1"
HEADER = struct.Struct("<8I")  # magic, done, ns, nseg, period_us, motor_id, connected, reserved
SEGMENT = struct.Struct("<BBHHh")  # motor_id, test_id, count, period_ms, amplitude_0p1dps
MAX_SEGMENTS = 4
SAMPLE_DTYPE = np.dtype([
    ("t_us", "<u4"),
    ("target_dps", "<f4"),
    ("speed_dps", "<f4"),
    ("target_rpm", "<f4"),
])
assert HEADER.size == 32
assert SEGMENT.size == 8
assert SAMPLE_DTYPE.itemsize == 16
SAMPLE_BASE = HEADER.size + SEGMENT.size * MAX_SEGMENTS  # 64

# 对接 mini-wheellegged-robot 当前配置(rl/mini_wlr/env_cfg.py + 2024.xml)的假设值
RL_SIM_DT_S = 0.005
RL_WHEEL_INERTIA_XML = 2.633819868987364e-5 + 1e-5  # 2024.xml 轮绕轴惯量 + joint armature
RL_WHEEL_DAMP_XML = 1e-5
RL_WHEEL_KD_CURRENT = 1.9e-3
RL_WHEEL_TORQUE_LIMIT_NM = 0.048
RL_WHEEL_FW_MAX_SPEED_RADPS = 122.4
RL_WHEEL_MAX_SPEED_RADPS = 20.0
RL_WHEEL_DELAY_STEPS_CURRENT = (0, 2)
G431_TARGET_SLEW_RPM_PER_MS = 2.0
WHEEL_SPEED_LSB_DPS = 360.0 / 4096.0 / 0.002  # G431 2ms差分/4096计数 => 43.945dps
RL_WHEEL_OBS_NOISE_CURRENT_RADPS = 0.3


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


def load_log(path):
    data = open(path, "rb").read()
    if len(data) < SAMPLE_BASE:
        raise ValueError("file too small: %d bytes" % len(data))

    (magic, done, ns, nseg, period_us, motor_id, connected, reserved) = \
        HEADER.unpack_from(data, 0)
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
        "motor_id": motor_id,
        "connected": connected,
        "reserved": reserved,
        "samples": samples,
    }


def segment_arrays(smp, period_us):
    raw_t = smp["t_us"].astype(np.int64)
    d = np.diff(raw_t)
    # 兼容32位DWT微秒计数回绕
    d = np.where(d < -(1 << 31), d + (1 << 32), d)
    d = np.where(d > (1 << 31), d - (1 << 32), d)
    t_raw = np.concatenate(([0], np.cumsum(d))).astype(np.float64) * 1e-6
    t_raw = np.maximum.accumulate(t_raw)

    target = smp["target_dps"].astype(np.float64)
    speed = smp["speed_dps"].astype(np.float64)
    target_rpm = smp["target_rpm"].astype(np.float64)

    fs = 1e6 / period_us
    n = len(smp)
    t = np.arange(n) / fs
    u = np.interp(t, t_raw, target)
    y = np.interp(t, t_raw, speed)

    raw = {
        "t_s": t_raw,
        "target_dps": target,
        "speed_dps": speed,
        "target_rpm": target_rpm,
    }
    return fs, t, u, y, raw


def arx22(u, y, fs, max_delay_s=0.15):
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


def print_arx(info):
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
    elif np.any(np.abs(p.imag) < 1e-8) and np.any(p.real <= 0.0):
        print("    equivalent 2nd-order: skipped (ARX含负实极点, 非物理)")


def step_metrics(t, u, y, fs, quant_lsb=0.0):
    edges = np.where(np.abs(np.diff(u)) > 5.0)[0] + 1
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

        rise_ms = np.nan
        if abs(amp) > 5.0:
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

        flag = " (2%阈值<速度LSB, 仅供参考)" if quant_lsb and np.isfinite(settle_ms) and 0.02 * abs(amp) < quant_lsb else ""
        out.append({
            "t_s": float(t[e]),
            "from_dps": y_prev,
            "to_dps": y_ss,
            "rise_ms": float(rise_ms),
            "overshoot_pct": float(overshoot),
            "settle_ms": float(settle_ms),
            "settle_quantized_unreliable": bool(quant_lsb and np.isfinite(settle_ms) and 0.02 * abs(amp) < quant_lsb),
        })
        print("    step @%.3fs: %+.1f -> %+.1f dps | rise(10-90%%)=%.1fms overshoot=%.1f%% settle(2%%)=%.1fms%s" %
              (t[e], y_prev, y_ss, rise_ms, overshoot, settle_ms, flag))
    return out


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


def ramp_metrics(t, u, y, fs, max_lag_s=0.10, valid=None):
    """斜坡输入跟踪: 增益/偏置/延迟与跟踪误差; valid=False的故障样本不参与拟合/误差."""
    n = len(y)
    max_lag = int(round(max_lag_s * fs))
    if n <= 2 * max_lag + 20:
        max_lag = max(1, (n - 20) // 2)
    idx = np.arange(max_lag, n - max_lag)
    if valid is not None:
        idx = idx[valid[idx]]
    if len(idx) < 10:
        raise ValueError("ramp segment too short")

    yy = y[idx]
    best = None
    for lag in range(-max_lag, max_lag + 1):
        A = np.column_stack([u[idx - lag], np.ones(len(idx))])
        theta, _, _, _ = np.linalg.lstsq(A, yy, rcond=None)
        yhat = A @ theta
        err = yy - yhat
        denom = np.linalg.norm(yy - np.mean(yy))
        fit = 100.0 * (1.0 - np.linalg.norm(err) / denom) if denom > 1e-12 else -np.inf
        if best is None or fit > best["fit"]:
            best = {"lag": lag, "gain": theta[0], "bias": theta[1], "fit": fit}

    tmask = valid if valid is not None else np.ones(n, dtype=bool)
    track_err = (u - y)[tmask]
    return {
        "lag_ms": best["lag"] / fs * 1000.0,
        "gain": best["gain"],
        "bias_dps": best["bias"],
        "bias_radps": float(np.deg2rad(best["bias"])),
        "fit": best["fit"],
        "err_rms": float(np.sqrt(np.mean(track_err ** 2))),
        "err_max": float(np.max(np.abs(track_err))),
        "n_dropped": int(np.count_nonzero(~tmask)),
    }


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
        p0 = [1.0, 0.02, 0.005]
        lb = [0.1, 0.0005, 0.0]
        ub = [2.0, 0.5, 0.05]
    else:
        p0 = [1.0, 5.0, 0.8, 0.005]
        lb = [0.1, 0.2, 0.1, 0.0]
        ub = [2.0, 50.0, 2.0, 0.05]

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


def model_bandwidth_hz(p):
    """二阶+延迟拟合模型的 -3dB 带宽(需外推时注意激励上限8Hz)."""
    from scipy.optimize import brentq

    k, fn, zeta, _td = p
    target = k / np.sqrt(2.0)

    def g(f):
        return float(abs(_model_eval(p, np.array([f]), "second")[0])) - target

    f_hi = max(fn * 4.0, 1.0)
    try:
        for _ in range(20):
            if g(f_hi) < 0.0:
                break
            f_hi *= 2.0
        if g(f_hi) >= 0.0:
            return np.nan
        return float(brentq(g, 1e-4, f_hi))
    except Exception:
        return np.nan


def plot_step(t, u, y, motor_id, amp_dps, out_dir):
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    ax[0].plot(t, u, "--", label="target")
    ax[0].plot(t, y, label="speed")
    ax[0].set_ylabel("speed [dps]")
    ax[0].set_title("G431 wheel motor %d step response (+/-%.0f dps)" % (motor_id, amp_dps))
    ax[0].grid(True)
    ax[0].legend(loc="best")
    ax[1].plot(t, u - y, label="tracking error")
    ax[1].set_xlabel("time [s]")
    ax[1].set_ylabel("error [dps]")
    ax[1].grid(True)
    ax[1].legend(loc="best")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "wheel_id_step.png"), dpi=130)
    plt.close(fig)


def plot_ramp(t, u, y, motor_id, amp_dps, out_dir):
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    ax[0].plot(t, u, "--", label="target")
    ax[0].plot(t, y, label="speed")
    ax[0].set_ylabel("speed [dps]")
    ax[0].set_title("G431 wheel motor %d ramp response (+/-%.0f dps)" % (motor_id, amp_dps))
    ax[0].grid(True)
    ax[0].legend(loc="best")
    ax[1].plot(t, u - y, label="tracking error")
    ax[1].set_xlabel("time [s]")
    ax[1].set_ylabel("error [dps]")
    ax[1].grid(True)
    ax[1].legend(loc="best")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "wheel_id_ramp.png"), dpi=130)
    plt.close(fig)


def plot_multisine(t, u, y, f, h, p1, p2, motor_id, amp_dps, out_dir):
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    ax[0, 0].plot(t, u, "--", label="target")
    ax[0, 0].plot(t, y, label="speed")
    ax[0, 0].set_title("multisine: motor %d, %.1f dps/tone, 0.5-8Hz" % (motor_id, amp_dps))
    ax[0, 0].set_xlabel("time [s]")
    ax[0, 0].set_ylabel("speed [dps]")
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
    ax[1, 1].set_ylabel("error [dps]")
    ax[1, 1].grid(True)
    ax[1, 1].legend(loc="best")

    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "wheel_id_multisine.png"), dpi=130)
    plt.close(fig)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "wheel_id_log.bin"
    log = load_log(path)
    period_us = log["period_us"] or 5000
    fs_nom = 1e6 / period_us
    out_dir = os.path.dirname(os.path.abspath(path))

    print("file      : %s (%d bytes)" % (os.path.abspath(path), os.path.getsize(path)))
    print("done      : %d%s" % (log["done"], "" if log["done"] else "  (未完成, 数据可能不完整)"))
    print("motor     : id=%d connected=%d" %
          (log["motor_id"], log["connected"]))
    if not log["connected"]:
        print("WARNING   : connected=0, 测试时未收到该轮电机反馈, 反馈数据无效!")
    print("samples   : %d, segments: %d, fs: %.1f Hz (period=%dus)" %
          (log["ns"], len(log["segments"]), fs_nom, period_us))

    if log["ns"] == 0:
        print("no samples")
        return

    offset = 0
    step_arx = None
    step_result = None
    multisine_result = None
    ramp_result = None
    max_cmd_dps = 0.0
    total_dropped = 0

    for idx, (motor_id, test_id, count, period_ms, amp_0p1dps) in enumerate(log["segments"]):
        count = min(count, log["ns"] - offset)
        smp = log["samples"][offset:offset + count]
        offset += count
        if count < 50:
            print("[seg %d] too few samples (%d), skip" % (idx, count))
            continue

        fs, t, u, y, raw = segment_arrays(smp, period_us)
        amp_dps = amp_0p1dps / 10.0
        seg_period_us = int(period_ms) * 1000 if period_ms else period_us
        seg_fs = 1e6 / seg_period_us
        if abs(seg_fs - fs) > 1e-6:
            fs = seg_fs
            t = np.arange(len(smp)) / fs
            u = np.interp(t, raw["t_s"], raw["target_dps"])
            y = np.interp(t, raw["t_s"], raw["speed_dps"])

        if test_id == 0:
            amp_label = "step amp"
        elif test_id == 2:
            amp_label = "ramp amp"
        else:
            amp_label = "tone amp"
        print("\n[seg %d] test=%d motor=%d %s=%.1fdps samples=%d (%.2fs)" %
              (idx, test_id, motor_id, amp_label, amp_dps, count, t[-1]))

        # 指令换算校验: Motor::targetSpeed(dps) -> target_rpm = dps/6
        rpm_err = np.max(np.abs(raw["target_rpm"] - raw["target_dps"] / 6.0))
        valid = np.abs(raw["target_rpm"] - raw["target_dps"] / 6.0) < 1e-3
        n_bad = int(np.count_nonzero(~valid))
        total_dropped += n_bad
        max_cmd_dps = max(max_cmd_dps, float(np.max(np.abs(raw["target_dps"]))))
        print("  target_rpm sanity: max|rpm - dps/6|=%.4f rpm, max|cmd|=%.1f dps, dropped=%d" %
              (rpm_err, float(np.max(np.abs(raw["target_dps"]))), n_bad))
        if n_bad:
            bad_idx = np.where(~valid)[0]
            show = ", ".join(str(int(i)) for i in bad_idx[:8])
            print("    WARNING: %d 个连通/超时故障样本(seg idx: %s%s), 已从拟合/误差统计剔除" %
                  (n_bad, show, "..." if n_bad > 8 else ""))

        csv = os.path.join(out_dir, "wheel_id_seg%d.csv" % test_id)
        np.savetxt(csv,
                   np.column_stack([raw["t_s"], raw["target_dps"], raw["speed_dps"],
                                    raw["target_rpm"]]),
                   delimiter=",", fmt="%.6f",
                   header="time_s,target_dps,speed_dps,target_rpm",
                   comments="")
        print("  saved %s" % csv)

        if test_id == 0:
            info = arx22(u, y, fs)
            print_arx(info)
            print("    feedback quantization: speed LSB=%.3f dps (%.3f rad/s), 唯一速度值=%d个" %
                  (WHEEL_SPEED_LSB_DPS, np.deg2rad(WHEEL_SPEED_LSB_DPS),
                   len(np.unique(np.round(raw["speed_dps"], 4)))))
            step_arx = info
            step_result = step_metrics(t, u, y, fs, quant_lsb=WHEEL_SPEED_LSB_DPS)
            plot_step(t, u, y, motor_id, amp_dps, out_dir)
            print("  saved wheel_id_step.png")
        elif test_id == 2:
            m = ramp_metrics(t, u, y, fs, valid=valid)
            print("    RAMP: gain=%.3f bias=%.2fdps(%.4f rad/s) lag=%.1fms fit=%.1f%% tracking_err_rms=%.1fdps max=%.1fdps dropped=%d" %
                  (m["gain"], m["bias_dps"], m["bias_radps"], m["lag_ms"], m["fit"],
                   m["err_rms"], m["err_max"], m["n_dropped"]))
            ramp_result = m
            plot_ramp(t, u, y, motor_id, amp_dps, out_dir)
            print("  saved wheel_id_ramp.png")
        else:
            # 多正弦: 频域整周期估计比ARX时域拟合可靠, 这里只报FRF与连续模型
            f, h, repeat = multisine_frf(u, y, fs)
            bw = bandwidth_from_points(f, h)
            g0 = float(np.median(np.abs(h[f <= 1.5])))
            p1, e1 = _fit_model(f, h, "first")
            p2, e2 = _fit_model(f, h, "second")
            bw_model = model_bandwidth_hz(p2)
            if 0.0 <= p2[2] < 1.0 / np.sqrt(2.0):
                model_peak_f = float(p2[1] * np.sqrt(1.0 - 2.0 * p2[2] ** 2))
            else:
                model_peak_f = 0.0
            model_peak_g = float(abs(_model_eval(p2, np.array([model_peak_f]), "second")[0]))
            peak_idx = int(np.argmax(np.abs(h)))
            peak_mag = float(np.abs(h[peak_idx]))
            peak_f = float(f[peak_idx])

            bw_txt = ("%.2fHz" % bw) if np.isfinite(bw) else "nan(实测点未穿越-3dB)"
            print("    FRF: |H|(<=1.5Hz)=%.3f (%.2f dB)  -3dB(实测点)~%s  2-period repeatability=%.3f" %
                  (g0, 20.0 * np.log10(g0) if g0 > 0 else np.nan, bw_txt, repeat))
            print("    measured peak: |H|=%.3f (%.2f dB) @ %.2fHz; model peak |H|=%.3f @ %.2fHz, -3dB~%.2fHz (外推)" %
                  (peak_mag, 20.0 * np.log10(peak_mag) if peak_mag > 0 else np.nan,
                   peak_f, model_peak_g, model_peak_f, bw_model))
            print("    fit 1st-order+delay: K=%.3f tau=%.1fms Td=%.1fms  err=%.1f%%%s" %
                  (p1[0], p1[1] * 1000.0, p1[2] * 1000.0, e1,
                   "  (结构不匹配)" if e1 > 10.0 else ""))
            print("    fit 2nd-order+delay: K=%.3f fn=%.2fHz zeta=%.2f Td=%.1fms  err=%.1f%%" %
                  (p2[0], p2[1], p2[2], p2[3] * 1000.0, e2))

            multisine_result = {
                "frf_low_gain": g0,
                "bw_from_points_hz": float(bw),
                "bw_from_model_hz": float(bw_model),
                "repeatability": float(repeat),
                "measured_peak_gain": peak_mag,
                "measured_peak_freq_hz": peak_f,
                "model_peak_gain": model_peak_g,
                "model_peak_freq_hz": model_peak_f,
                "fit1": {"K": float(p1[0]), "tau_ms": float(p1[1] * 1000.0),
                         "Td_ms": float(p1[2] * 1000.0), "err_pct": float(e1)},
                "fit2": {"K": float(p2[0]), "fn_hz": float(p2[1]),
                         "zeta": float(p2[2]), "Td_ms": float(p2[3] * 1000.0),
                         "err_pct": float(e2)},
            }
            plot_multisine(t, u, y, f, h, p1, p2, motor_id, amp_dps, out_dir)
            print("  saved wheel_id_multisine.png")

    rl_equivalent = {
        "WHEEL_KD_current": RL_WHEEL_KD_CURRENT,
        "wheel_effective_inertia_xml_kgm2": RL_WHEEL_INERTIA_XML,
        "wheel_damping_xml_nms_rad": RL_WHEEL_DAMP_XML,
        "delay_steps_current": list(RL_WHEEL_DELAY_STEPS_CURRENT),
        "G431_target_slew_radps2": G431_TARGET_SLEW_RPM_PER_MS * (2.0 * np.pi / 60.0) / 1e-3,
        "G431_target_slew_dps_per_s": G431_TARGET_SLEW_RPM_PER_MS * 6.0 / 1e-3,
        "WHEEL_FW_MAX_SPEED_current": RL_WHEEL_FW_MAX_SPEED_RADPS,
        "WHEEL_MAX_SPEED_current": RL_WHEEL_MAX_SPEED_RADPS,
        "WHEEL_torque_limit_current_Nm": RL_WHEEL_TORQUE_LIMIT_NM,
    }
    if multisine_result is not None:
        p2 = multisine_result["fit2"]
        fn = p2["fn_hz"]
        td_ms = p2["Td_ms"]
        if fn > 0.0:
            tau_eq = 1.0 / (2.0 * np.pi * fn)
            kd_fn = RL_WHEEL_INERTIA_XML / tau_eq - RL_WHEEL_DAMP_XML
            bw_model = multisine_result["bw_from_model_hz"]
            kd_bw = (RL_WHEEL_INERTIA_XML * 2.0 * np.pi * bw_model - RL_WHEEL_DAMP_XML
                     if np.isfinite(bw_model) else np.nan)
            rl_equivalent.update({
                "current_P_only_tau_eq_ms": RL_WHEEL_INERTIA_XML /
                (RL_WHEEL_KD_CURRENT + RL_WHEEL_DAMP_XML) * 1000.0,
                "WHEEL_KD_eq_from_fn_Nms_rad": float(kd_fn),
                "WHEEL_KD_eq_from_model_bw_Nms_rad": float(kd_bw),
                "Td_ms": td_ms,
                "Td_steps_at_5ms": td_ms / (RL_SIM_DT_S * 1000.0),
                "RL_P_only_droop_at_frictionloss_current_radps":
                    float(0.002 / kd_fn) if kd_fn > 1e-9 else np.nan,
            })

    rl_summary = {
        "robot_project": "mini-wheellegged-robot",
        "log_file": os.path.abspath(path),
        "motor_id": log["motor_id"],
        "connected": log["connected"],
        "quantization": {
            "speed_lsb_dps": WHEEL_SPEED_LSB_DPS,
            "speed_lsb_radps": float(np.deg2rad(WHEEL_SPEED_LSB_DPS)),
            "half_lsb_radps": float(0.5 * np.deg2rad(WHEEL_SPEED_LSB_DPS)),
            "current_env_cfg_obs_noise_radps": RL_WHEEL_OBS_NOISE_CURRENT_RADPS,
            "half_lsb_exceeds_current_obs_noise":
                bool(0.5 * np.deg2rad(WHEEL_SPEED_LSB_DPS) > RL_WHEEL_OBS_NOISE_CURRENT_RADPS),
        },
        "step": {
            "arx": step_arx,
            "metrics": step_result,
        },
        "multisine": multisine_result,
        "ramp_clean": ramp_result,
        "dropped_fault_samples": total_dropped,
        "rl_equivalent": rl_equivalent,
        "not_identifiable": [
            "WHEEL_FW_MAX_SPEED=%.1f rad/s: 最大测试指令%.1fdps=%.2f rad/s, 远未到高速饱和" %
            (RL_WHEEL_FW_MAX_SPEED_RADPS, max_cmd_dps, float(np.deg2rad(max_cmd_dps))),
            "WHEEL_MAX_SPEED=%.1f rad/s: 测试范围未覆盖" % RL_WHEEL_MAX_SPEED_RADPS,
            "WHEEL torque limit=±%.3f N·m: 反馈无电流/力矩, 无法辨识" % RL_WHEEL_TORQUE_LIMIT_NM,
            "wheel joint damping vs frictionloss: 只有闭环速度反馈, 无自由滑行/电流数据",
            "tire/ground friction 1.2: 未做地面接触/打滑测试",
            "RL PdVelocityAction为纯P一阶结构, 无法精确复现实测二阶欠阻尼谐振/超调",
            "ramp 中连通超时样本已剔除(%d个)" % total_dropped,
        ],
    }

    print("\n=== RL 参数汇总 (mini-wheellegged-robot) ===")
    if multisine_result is not None:
        p2 = multisine_result["fit2"]
        print("  闭环: K=%.3f fn=%.2fHz zeta=%.3f Td=%.2fms | measured peak |H|=%.2f@%.2fHz | model peak=%.2f@%.2fHz, -3dB~%.2fHz(外推)" %
              (p2["K"], p2["fn_hz"], p2["zeta"], p2["Td_ms"],
               multisine_result["measured_peak_gain"], multisine_result["measured_peak_freq_hz"],
               multisine_result["model_peak_gain"], multisine_result["model_peak_freq_hz"],
               multisine_result["bw_from_model_hz"]))
        print("  RL等效 WHEEL_KD: 匹配fn≈%.3e (当前%.3e), 匹配-3dB带宽≈%.3e N·m·s/rad" %
              (rl_equivalent.get("WHEEL_KD_eq_from_fn_Nms_rad", np.nan),
               RL_WHEEL_KD_CURRENT,
               rl_equivalent.get("WHEEL_KD_eq_from_model_bw_Nms_rad", np.nan)))
        print("  延迟: Td=%.2fms=%.2f step@5ms; 当前env_cfg steps=(%d,%d); G431目标斜率=%.1f rad/s² (%.0f dps/s)" %
              (rl_equivalent.get("Td_ms", np.nan), rl_equivalent.get("Td_steps_at_5ms", np.nan),
               RL_WHEEL_DELAY_STEPS_CURRENT[0], RL_WHEEL_DELAY_STEPS_CURRENT[1],
               rl_equivalent["G431_target_slew_radps2"],
               rl_equivalent["G431_target_slew_dps_per_s"]))
        print("  P-only模型+XML frictionloss=2e-3 稳态下垂≈%.2f rad/s; 实测斜坡bias=%.4f rad/s (闭环有积分作用, 近零静差)" %
              (rl_equivalent.get("RL_P_only_droop_at_frictionloss_current_radps", np.nan),
               ramp_result["bias_radps"] if ramp_result else np.nan))
    if ramp_result is not None:
        print("  斜坡: gain=%.4f bias=%.2fdps(%.4f rad/s) lag=%.1fms rms=%.1fdps max=%.1fdps dropped=%d" %
              (ramp_result["gain"], ramp_result["bias_dps"], ramp_result["bias_radps"],
               ramp_result["lag_ms"], ramp_result["err_rms"], ramp_result["err_max"],
               ramp_result["n_dropped"]))
    print("  反馈量化: LSB=%.3f dps (%.3f rad/s), 半LSB=%.3f rad/s (当前轮速obs噪声±%.2f rad/s, %s)" %
          (WHEEL_SPEED_LSB_DPS, np.deg2rad(WHEEL_SPEED_LSB_DPS),
           0.5 * np.deg2rad(WHEEL_SPEED_LSB_DPS), RL_WHEEL_OBS_NOISE_CURRENT_RADPS,
           "半LSB已超过当前噪声" if 0.5 * np.deg2rad(WHEEL_SPEED_LSB_DPS) > RL_WHEEL_OBS_NOISE_CURRENT_RADPS else "噪声覆盖量化"))
    print("  不可辨识: 最高速(未打饱和), 扭矩上限(无电流), 轮damping/frictionloss分离, 地面摩擦, 纯P一阶RL结构与二阶谐振差异")

    saved = os.path.join(out_dir, "wheel_rl_params.json")
    with open(saved, "w", encoding="utf-8") as f:
        json.dump(_json_safe(rl_summary), f, ensure_ascii=False, indent=2)
    print("  saved %s" % saved)

    print("\nnote: 速度为G431轮电机闭环后的实际反馈速度, 测到的是内环闭环特性;")
    print("      斜坡增益/延迟反映跟踪误差, 多正弦FRF反映带宽.")


if __name__ == "__main__":
    main()
