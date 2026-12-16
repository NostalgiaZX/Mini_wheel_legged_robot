#!/usr/bin/env python3
"""G431 单轮速度系统辨识数据分析.

输入: OpenOCD+GDB dump 出的 wheel_id_log.bin (WHEEL_ID_MODE=1 编译生成)
激励: 阶跃(0 -> +300 -> -300 -> 0 dps) + 多正弦(0.5~8Hz) + 斜坡(0 -> +450 -> -450 -> 0 dps)
输出: 控制台模型参数 + wheel_id_seg*.csv + wheel_id_*.png

用法:
    python tools/wheel_id_fit.py wheel_id_log.bin
"""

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
        s = np.log(poles.astype(np.complex128)) * fs
        wn = np.abs(s)
        i = int(np.argmin(wn))
        info["fn_hz"] = wn[i] / (2.0 * np.pi)
        info["zeta"] = -np.real(s[i]) / wn[i] if wn[i] > 1e-9 else np.nan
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


def step_metrics(t, u, y, fs):
    edges = np.where(np.abs(np.diff(u)) > 5.0)[0] + 1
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

        print("    step @%.3fs: %+.1f -> %+.1f dps | rise(10-90%%)=%.1fms overshoot=%.1f%% settle(2%%)=%.1fms" %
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


def ramp_metrics(t, u, y, fs, max_lag_s=0.10):
    """斜坡输入跟踪: 增益/偏置/延迟与跟踪误差."""
    n = len(y)
    max_lag = int(round(max_lag_s * fs))
    if n <= 2 * max_lag + 20:
        max_lag = max(1, (n - 20) // 2)
    idx = np.arange(max_lag, n - max_lag)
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

    track_err = u - y
    return {
        "lag_ms": best["lag"] / fs * 1000.0,
        "gain": best["gain"],
        "bias_dps": best["bias"],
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
    for idx, (motor_id, test_id, count, period_ms, amp_0p1dps) in enumerate(log["segments"]):
        count = min(count, log["ns"] - offset)
        if count < 50:
            print("[seg %d] too few samples (%d), skip" % (idx, count))
            continue
        smp = log["samples"][offset:offset + count]
        offset += count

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
        print("  target_rpm sanity: max|rpm - dps/6|=%.4f rpm, max|cmd|=%.1f dps" %
              (rpm_err, float(np.max(np.abs(raw["target_dps"])))))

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
            step_metrics(t, u, y, fs)
            plot_step(t, u, y, motor_id, amp_dps, out_dir)
            print("  saved wheel_id_step.png")
        elif test_id == 2:
            m = ramp_metrics(t, u, y, fs)
            print("    RAMP: gain=%.3f bias=%.2fdps lag=%.1fms fit=%.1f%% tracking_err_rms=%.1fdps max=%.1fdps" %
                  (m["gain"], m["bias_dps"], m["lag_ms"], m["fit"], m["err_rms"], m["err_max"]))
            plot_ramp(t, u, y, motor_id, amp_dps, out_dir)
            print("  saved wheel_id_ramp.png")
        else:
            # 多正弦: 频域整周期估计比ARX时域拟合可靠, 这里只报FRF与连续模型
            f, h, repeat = multisine_frf(u, y, fs)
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

            plot_multisine(t, u, y, f, h, p1, p2, motor_id, amp_dps, out_dir)
            print("  saved wheel_id_multisine.png")

    print("\nnote: 速度为G431轮电机闭环后的实际反馈速度, 测到的是内环闭环特性;")
    print("      斜坡增益/延迟反映跟踪误差, 多正弦FRF反映带宽.")


if __name__ == "__main__":
    main()
