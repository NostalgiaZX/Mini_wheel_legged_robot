"""D56 WID3/WID4 offline world-model identification. No policy, simulator or GPU required."""
import argparse
import json
from pathlib import Path
import struct

import numpy as np
import torch
from torch import nn

DEFAULT_MODEL = Path(__file__).with_name("d56_v3_4999.npz")
DEFAULT_FIT = ("legs_kp", "legs_kd", "servo_delay_ms", "wheel_kp", "wheel_delay_ms")
FRAME = np.dtype([("tick", "<u4"), ("obs", "<f4", 21), ("action", "<f4", 7)])
N = 400
HISTORY, HORIZON = 12, 5
STEPS = HISTORY + HORIZON - 1


class Forward(nn.Module):
    def __init__(self, path):
        super().__init__()
        self.dynamics = nn.Sequential(nn.Linear(381, 256), nn.SiLU(), nn.Linear(256, 128),
                                      nn.SiLU(), nn.Linear(128, 105))
        with np.load(path, allow_pickle=False) as data:
            self.names = data["names"].tolist()
            self.version = int(data["version"])
            if self.version not in (3, 4) or len(self.names) != 17:
                raise ValueError("Expected D56 v3/v4, 17 parameter labels")
            for key, n in (("scale", 21), ("center", 17), ("radius", 17), ("amin", 7), ("amax", 7)):
                self.register_buffer(key, torch.empty(n))
            self.load_state_dict({k: torch.from_numpy(data[k]) for k in data.files
                                  if k not in ("version", "names")})
        self.eval().requires_grad_(False)

    def residual(self, x, u, z):
        # z in [0,1] for the optimizer, theta in [-1,1] for v3.
        inputs = torch.cat(((x[:, :HISTORY] / self.scale).flatten(1),
                            u.clamp(self.amin, self.amax).flatten(1),
                            (2*z-1).expand(len(x), -1)), 1)
        delta = self.dynamics(inputs).view(-1, HORIZON, 21)
        actual = (x[:, HISTORY:] - x[:, HISTORY-1:HISTORY]) / self.scale
        # Platform is uninstrumented. Its gravity is a duplicate of chassis gravity.
        return (delta - actual)[:, :, :16]


def load_frames(path, version=3):
    path = Path(path)
    if path.suffix.lower() == ".npz":
        with np.load(path, allow_pickle=False) as f:
            if int(f["policy_layout"]) != version or not np.isclose(float(f["dt_s"]), .01):
                raise ValueError("Model and log must use the same layout at 100 Hz")
            x, a = f["obs"].astype("f4"), f["action_applied" if version == 4 else "action_raw"].astype("f4")
            if x.shape not in ((len(x), 21), (len(x), 24)) or a.shape != (len(x), 7):
                raise ValueError("Expected [N,21 or 24] observations and [N,7] commands")
            x = x[:, :21]
            tick = f["time_s"].astype(float) * 1000
            bad = np.zeros(len(x), bool)
            for key in ("done", "disturbed"):
                if key in f:
                    if f[key].shape != bad.shape:
                        raise ValueError(f"Bad {key} shape")
                    bad |= f[key].astype(bool)
            if tick.shape != bad.shape or not np.isfinite(tick).all():
                raise ValueError("Invalid timestamps")
            dt = np.diff(tick)
    else:
        buf = path.read_bytes()
        if len(buf) != 16 + FRAME.itemsize*N or struct.unpack_from("<4I", buf) != (0x34444957 if version == 4 else 0x33444957, 2, N, 10):
            raise ValueError(f"{path}: need a complete WID{version} capture (state=2, count=400)")
        frames = np.frombuffer(buf, FRAME, offset=16)
        x, a = frames["obs"], frames["action"]
        dt = np.diff(frames["tick"]).astype(float)  # uint32 wrap
        bad = np.zeros(N, bool)
    if not np.isfinite(x).all() or not np.isfinite(a).all():
        raise ValueError("Non-finite sample")
    if np.any(np.abs(np.linalg.norm(x[:, :3], axis=1) - 1) > .06):
        raise ValueError("Gravity must be a unit vector")
    if np.any(np.abs(a[:, 4]) > 1e-5) or np.any(np.abs(x[:, 19:]) > 1e-5):
        raise ValueError("Use only fixed-platform logs with a[4]=q_level=dq_level=0")
    if np.any(np.abs(a) > 1.001):
        raise ValueError("Expected normalized commands, not torque or physical targets")
    bad[:-1] |= np.abs(dt-10) > 1.00001
    return torch.tensor(x.copy()), torch.tensor(a.copy()), torch.tensor(bad)


def windows(data):
    x, a, bad = data
    if len(x) < STEPS + 1:
        raise ValueError("Too few frames")
    # Exclude both endpoints of a flagged transition and the first derivative sample.
    valid = ~bad.unfold(0, STEPS+1, 1).any(1)
    valid[0] = False
    idx = valid.nonzero().flatten()
    if len(idx) < 20:
        raise ValueError("Fewer than 20 clean windows. Check timestamps, resets and disturbances")
    idx = idx[::max(1, (len(idx)+1023)//1024)]
    return (x.unfold(0, STEPS+1, 1).transpose(1, 2)[idx],
            a[:-1].unfold(0, STEPS, 1).transpose(1, 2)[idx])


def split(paths, version=3):
    logs = [load_frames(p, version) for p in paths]
    if len(logs) == 1:
        k = int(.8*len(logs[0][0]))
        train, val = [tuple(v[:k] for v in logs[0])], tuple(v[k:] for v in logs[0])
    else:
        train, val = logs[:-1], logs[-1]
    merged = tuple(torch.cat(group) for group in zip(*(windows(t) for t in train)))
    return merged, windows(val)


def curvature(residual, z, kappa):
    # Approximate full Laplace, Eq. 4. Use a subset of non-overlapping windows.
    # Caller supplies separated windows. Variances and Jacobian are in scaled channels.
    r = residual(z)
    var = r.square().mean((0, 1)).clamp_min(1e-5)
    jac = torch.func.jacfwd(residual)(z)
    j = (jac / var.sqrt()[None, None, :, None]).flatten(0, 2).double()
    cov = torch.linalg.inv(j.T @ j / kappa**2 + 12*torch.eye(len(z), dtype=j.dtype))
    sigma = cov.diag().sqrt()
    corr = cov / (sigma[:, None]*sigma[None, :])
    return sigma, corr


def fit(model, train, validation, names, steps=200, kappa=1., fixed=None):
    fixed = fixed or {}
    if not names or len(set(names)) != len(names) or set(names) & set(fixed):
        raise ValueError("Select distinct free parameters, separate from fixed parameters")
    if any(n not in model.names or n.startswith("level_") for n in [*names, *fixed]):
        raise ValueError("Unknown parameter or unavailable platform parameter")
    x, u = train
    leg_std = u[:, -1, :4].std(0).max().item()
    wheel_std = u[:, -1, 5:].std(0).max().item()
    if max(leg_std, wheel_std) < .005:
        raise ValueError("No meaningful command excitation")
    free = [model.names.index(n) for n in names]
    width = 2*model.radius
    low = model.center - model.radius
    baseline = torch.full_like(model.center, .5)
    for name, value in fixed.items():
        i = model.names.index(name)
        scaled = (value-low[i])/width[i]
        if not -1e-5 <= scaled <= 1.00001:
            raise ValueError(f"{name} outside training bounds")
        baseline[i] = scaled.clamp(0, 1)
    basis = torch.eye(len(baseline))[free]

    def full(z):
        return baseline + (z-.5) @ basis

    def loss(pair, z):
        residual = model.residual(*pair, full(z))
        # Robust log loss applied to scaled mean squared error at each predicted step.
        return (.05*torch.log1p(residual.square().mean(-1)/.05)).mean()

    logits = torch.zeros(len(names), requires_grad=True)
    opt = torch.optim.Adam([logits], lr=.055)
    for _ in range(steps):
        opt.zero_grad()
        objective = loss(train, logits.sigmoid())
        objective.backward()
        opt.step()
    z = logits.detach().sigmoid()
    mid = torch.full_like(z, .5)
    values = low + full(z)*width
    def metrics(pair):
        return dict(windows=len(pair[0]), midpoint=loss(pair, mid).item(), fit=loss(pair, z).item())
    scores = metrics(validation)
    sigma, corr = curvature(lambda v: model.residual(x[::17], u[::17], full(v)), z, kappa)
    result = {}
    # Extra checks for short/noisy runs. These flags are not calibrated coverage.
    leg_motion = float(x[:, -1, 6:10].std(0).max())
    wheel_motion = float(x[:, -1, 14:16].std(0).max()*10)
    for j, (name, i) in enumerate(zip(names, free)):
        flags = []
        if name == "wheel_delay_ms":
            flags.append("sub_sample_delay")
        if name in ("friction_left", "friction_right"):
            flags.append("requires_slip_evidence")
        if name in ("wheel_kp", "wheel_delay_ms") and wheel_motion < .2:
            flags.append("weak_wheel_motion")
        if name.startswith(("legs_", "bias_", "servo_")) and leg_motion < .005:
            flags.append("weak_leg_motion")
        if scores["fit"] >= scores["midpoint"]:
            flags.append("no_validation_gain")
        if abs(z[j]-.5) > .45:
            flags.append("near_bound")
        if sigma[j] > .2:
            flags.append("weak_curvature")
        if name.startswith(("legs_", "bias_", "servo_")) and leg_std < .005:
            flags.append("weak_leg_excitation")
        if name.startswith(("wheel_", "friction_")) and wheel_std < .005:
            flags.append("weak_wheel_excitation")
        coupled = [k for l, k in enumerate(names) if j != l and abs(corr[j, l]) >= .7]
        if coupled:
            flags.append("coupled")
        result[name] = dict(candidate=float(values[i]), bounds=[float(low[i]), float(low[i]+width[i])],
                            sigma_uncalibrated=float(sigma[j]*width[i]), flags=flags, coupled=coupled)
    return dict(train=metrics(train), validation=scores, kappa_uncalibrated=kappa,
                calibrated=False, automatic_writeback=False,
                parameters=result, fixed={n: float(values[i]) for i,n in enumerate(model.names) if i not in free},
                normalized_command_std_max=dict(legs=leg_std, wheels=wheel_std))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+", help="WID3/WID4 or matching NPZ. Last run held out if multiple.")
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--fit", nargs="+", default=DEFAULT_FIT)
    parser.add_argument("--fixed", action="append", default=[], metavar="NAME=VALUE")
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--kappa", type=float, default=1.)
    parser.add_argument("-o", "--output", type=Path)
    args = parser.parse_args()
    if args.steps < 1 or not np.isfinite(args.kappa) or args.kappa <= 0:
        parser.error("steps and kappa must be positive")
    if len(set(p.resolve() for p in args.logs)) != len(args.logs):
        parser.error("Repeated input file")
    torch.set_num_threads(min(4, torch.get_num_threads()))
    try:
        fixed = dict(item.split("=",1) for item in args.fixed)
        model = Forward(args.model)
        report = fit(model, *split(args.logs, model.version), args.fit, args.steps, args.kappa,
                     {k: float(v) for k,v in fixed.items()})
        report.update(model=args.model.name, logs=[p.name for p in args.logs],
                      holdout="last_run" if len(args.logs)>1 else "last_20_percent")
        text = json.dumps(report, indent=2, allow_nan=False)
        if args.output:
            if args.output.resolve() in [p.resolve() for p in [*args.logs, args.model]]:
                parser.error("Output would overwrite source data")
            args.output.write_text(text+"\n")
        print(text)
    except (ValueError, KeyError, OSError, RuntimeError) as e:
        parser.error(str(e))


if __name__ == "__main__":
    main()
