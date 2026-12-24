"""导出 actor 策略为 C 头文件 + 黄金测试向量。

用法: python tools/export_policy.py <checkpoint.pt> <输出目录>
输出:
  policy_weights.h   权重 + 归一化参数 (const float, 放 Flash)
  policy_golden.h    黄金测试向量 (obs -> action), 用于校验手写推理
并打印权威的 obs/action 顺序与缩放, 供固件侧对齐。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
from dataclasses import asdict

import numpy as np
import torch

import mini_wlr  # noqa: F401
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg

ckpt, out = Path(sys.argv[1]), Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
task, dev = "MiniWLR-Balance", "cuda:0"

env_cfg = load_env_cfg(task, play=True)
env_cfg.scene.num_envs = 1
agent_cfg = load_rl_cfg(task)
raw = ManagerBasedRlEnv(cfg=env_cfg, device=dev, render_mode=None)
env = RslRlVecEnvWrapper(raw, clip_actions=agent_cfg.clip_actions)
runner = MjlabOnPolicyRunner(env, asdict(agent_cfg), device=dev)
runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=dev)
policy = runner.get_inference_policy(device=dev)

robot = raw.scene["robot"]

# ---- 1. 打印权威顺序 ----
print("=" * 70)
print("MJCF 关节顺序:", robot.joint_names)
print("-" * 70)
print("观测组 actor 各项 (按拼接顺序):")
ofs = 0
_om = raw.observation_manager
for i_t, (name, term) in enumerate(
  zip(_om.active_terms["actor"], _om._group_obs_term_cfgs["actor"])
):
  n = int(np.prod(_om.group_obs_term_dim["actor"][i_t]))
  jn = ""
  if term.params and "asset_cfg" in term.params:
    cfg = term.params["asset_cfg"]
    if cfg.joint_ids is not None:
      jn = "  joints=" + str([robot.joint_names[i] for i in cfg.joint_ids])
  print(f"  [{ofs:2d}:{ofs + n:2d}] {name:20s} scale={term.scale}{jn}")
  ofs += n
print(f"  总计 {ofs} 维")
print("-" * 70)
print("动作项 (按拼接顺序):")
ofs = 0
for name in raw.action_manager.active_terms:
  term = raw.action_manager.get_term(name)
  ids = term._target_ids
  print(f"  [{ofs:2d}:{ofs + term.action_dim:2d}] {name:12s} "
        f"joints={[robot.joint_names[i] for i in ids]}")
  print(f"       scale={term._scale.flatten().tolist() if torch.is_tensor(term._scale) else term._scale}")
  off = getattr(term, "_offset", None)
  print(f"       offset={off.flatten().tolist() if torch.is_tensor(off) else off}")
  clip = getattr(term, "_clip", None)
  print(f"       clip={clip.flatten().tolist() if torch.is_tensor(clip) else clip}")
  for g in ("kp", "kd"):
    if hasattr(term, g):
      print(f"       {g}={getattr(term, g)[0].tolist()}")
  ofs += term.action_dim
print(f"  总计 {ofs} 维;  clip_actions={agent_cfg.clip_actions}")
print("-" * 70)
dq = robot.data.default_joint_pos[0]
print("default_joint_pos:", {n: round(dq[i].item(), 6) for i, n in enumerate(robot.joint_names)})
print("=" * 70)

# ---- 2. 导出权重 ----
_ck = torch.load(str(ckpt), map_location="cpu", weights_only=False)
sd = {k: v.detach().cpu().numpy() for k, v in _ck["actor_state_dict"].items()
      if hasattr(v, "detach")}
mean = sd["obs_normalizer._mean"].reshape(-1)
std = sd["obs_normalizer._std"].reshape(-1)
# rsl_rl EmpiricalNormalization: (x - mean) / (std + eps), eps = 1e-2 (不可省!
# 有的维度 std 仅 0.014, 忽略 eps 会错得离谱)。导出其倒数, MCU 上用乘法。
NORM_EPS = 1e-2
inv_std = 1.0 / (std + NORM_EPS)
W = [sd[f"mlp.{i}.weight"] for i in (0, 2, 4)]
B = [sd[f"mlp.{i}.bias"] for i in (0, 2, 4)]
n_obs, n_act = W[0].shape[1], W[2].shape[0]
assert mean.shape == (n_obs,)


def carr(a: np.ndarray, per_line: int = 8) -> str:
  v = a.reshape(-1)
  lines = [
    "  " + ", ".join(f"{x:+.8e}f" for x in v[i:i + per_line])
    for i in range(0, len(v), per_line)
  ]
  return ",\n".join(lines)


h = [
  "// 自动生成, 请勿手改。来源: tools/export_policy.py",
  f"// checkpoint: {ckpt.name}",
  "#pragma once",
  "",
  f"#define POLICY_N_OBS {n_obs}",
  f"#define POLICY_N_ACT {n_act}",
  f"#define POLICY_N_H1 {W[0].shape[0]}",
  f"#define POLICY_N_H2 {W[1].shape[0]}",
  "",
  "// 观测归一化: x_norm = (x - mean) * inv_std,",
  f"// 其中 inv_std = 1 / (std + {NORM_EPS:g})  (rsl_rl EmpiricalNormalization 的 eps)",
  f"static const float kPolicyObsMean[POLICY_N_OBS] = {{\n{carr(mean)}\n}};",
  "",
  f"static const float kPolicyObsInvStd[POLICY_N_OBS] = {{\n{carr(inv_std)}\n}};",
  "",
]
for i, (w, b) in enumerate(zip(W, B), start=1):
  rows, cols = w.shape
  h += [
    f"// 第 {i} 层: [{rows}][{cols}] (行优先, y = W @ x + b)",
    f"static const float kPolicyW{i}[{rows}][{cols}] = {{",
    ",\n".join("  {" + ", ".join(f"{x:+.8e}f" for x in row) + "}" for row in w),
    "};",
    "",
    f"static const float kPolicyB{i}[{rows}] = {{\n{carr(b)}\n}};",
    "",
  ]
(out / "policy_weights.h").write_text("\n".join(h))
n_param = sum(w.size + b.size for w, b in zip(W, B)) + 2 * n_obs
print(f"[weights] {out / 'policy_weights.h'}  参数 {n_param} 个 = {n_param * 4 / 1024:.1f} KiB")

# ---- 3. 黄金测试向量 ----
obs, _ = env.reset()
term = raw.command_manager.get_term("cmd")
cases = []
torch.manual_seed(0)
for t in range(400):
  term._cmd[:] = torch.tensor(
    [0.3 * np.sin(t / 50), 0.5 * np.cos(t / 37), 0.12], device=dev
  )
  term.time_left[:] = 1e9
  with torch.no_grad():
    act = policy(obs)
  if t % 20 == 0 and len(cases) < 16:
    cases.append(
      (obs["actor"][0].cpu().numpy().copy(), act[0].cpu().numpy().copy())
    )
  obs, _, _, _ = env.step(act)

g = [
  "// 自动生成, 请勿手改。来源: tools/export_policy.py",
  "// 仿真实采的 (obs -> action) 对, 用于校验手写推理数值一致性。",
  "#pragma once",
  "",
  f"#define POLICY_N_GOLDEN {len(cases)}",
  "",
  f"static const float kGoldenObs[POLICY_N_GOLDEN][{n_obs}] = {{",
  ",\n".join("  {" + ", ".join(f"{x:+.8e}f" for x in o) + "}" for o, _ in cases),
  "};",
  "",
  f"static const float kGoldenAct[POLICY_N_GOLDEN][{n_act}] = {{",
  ",\n".join("  {" + ", ".join(f"{x:+.8e}f" for x in a) + "}" for _, a in cases),
  "};",
]
(out / "policy_golden.h").write_text("\n".join(g))
print(f"[golden]  {out / 'policy_golden.h'}  {len(cases)} 组")

# ---- 4. numpy 侧自检: 确认导出的权重能复现 policy 输出 ----
def elu(x):
  return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))


err = 0.0
for o, a in cases:
  x = (o - mean) * inv_std
  x = elu(W[0] @ x + B[0])
  x = elu(W[1] @ x + B[1])
  y = W[2] @ x + B[2]
  err = max(err, float(np.abs(y - a).max()))
print(f"[self-check] numpy 复现最大误差 = {err:.3e}  (应 < 1e-5)")
