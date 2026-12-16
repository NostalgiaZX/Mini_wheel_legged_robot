#!/usr/bin/env python3
"""ST3215 系统辨识数据分析.

输入: OpenOCD+GDB dump 出的 servo_id_log.bin
固件在控制数据角度坐标系(舵机ID1为90~150度)下进行阶跃/多正弦/斜坡激励,
日志中的目标与反馈角度单位均为0.01度.
输出: 控制台模型参数 + servo_id_seg*.csv + servo_id_*.png

用法:
    python tools/servo_id_fit.py servo_id_log.bin
"""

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
        s = np.log(poles.astype(np.complex128)) * fs
        wn = np.abs(s)
        i = int(np.argmin(wn))
        info["fn_hz"] = wn[i] / (2.0 * np.pi)
        info["zeta"] = -np.real(s[i]) / wn[i] if wn[i] > 1e-9 else np.nan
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
        if abs(amp) > 1.0:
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

        print("    step @%.3fs: %+.1f -> %+.1f deg | rise(10-90%%)=%.1fms overshoot=%.1f%% settle(2%%)=%.1fms" %
              (t[e], y_prev, y_ss, rise_ms, overshoot, settle_ms))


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
    for idx, (sid, test_id, count, period_ms, amp_cdeg) in enumerate(log["segments"]):
        count = min(count, log["ns"] - offset)
        if count < 50:
            print("[seg %d] too few samples (%d), skip" % (idx, count))
            continue
        smp = log["samples"][offset:offset + count]
        offset += count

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
            step_metrics(t, u, y, fs)
            plot_step(t, u, y, sid, amp_deg, out_dir)
            print("  saved servo_id_step.png")
        elif test_id == 3:
            m = ramp_metrics(t, u, y, fs, center_deg)
            print("    RAMP: gain=%.3f bias=%.2fdeg lag=%.1fms fit=%.1f%% tracking_err_rms=%.2f max=%.2fdeg" %
                  (m["gain"], m["bias_deg"], m["lag_ms"], m["fit"], m["err_rms"], m["err_max"]))
            plot_ramp(t, u, y, amp_deg, min_deg, max_deg, out_dir)
            print("  saved servo_id_ramp.png")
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

            plot_multisine(t, u, y, f, h, p1, p2, sid, test_id, amp_deg, out_dir)
            print("  saved servo_id_multisine%d.png" % test_id)

    print("\nnote: 若舵机带五连杆负载, 测到的是负载下的闭环特性;")
    print("      做控制建模建议重复测试并对比空载/装机两组结果.")


if __name__ == "__main__":
    main()
