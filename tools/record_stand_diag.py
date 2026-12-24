"""纯站立工况诊断: 录像 + 保存逐步 obs/原始动作/映射后的舵机角度与轮速目标。
用法: python record_stand_diag.py <checkpoint.pt> <输出目录> [步数, 默认600]
输出:
  stand_h0.12.mp4   录像
  stand_diag.npz    逐步数据, 见下方 print 的字段说明
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
from dataclasses import asdict

import mediapy as media
import numpy as np
import torch

import mini_wlr  # noqa: F401
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg

ckpt, out = Path(sys.argv[1]), Path(sys.argv[2])
N = int(sys.argv[3]) if len(sys.argv) > 3 else 600
out.mkdir(parents=True, exist_ok=True)
task, dev = "MiniWLR-Balance", "cuda:0"
env_cfg = load_env_cfg(task, play=True)
env_cfg.scene.num_envs = 1
env_cfg.viewer.width, env_cfg.viewer.height = 960, 540
agent_cfg = load_rl_cfg(task)
raw = ManagerBasedRlEnv(cfg=env_cfg, device=dev, render_mode="rgb_array")
env = RslRlVecEnvWrapper(raw, clip_actions=agent_cfg.clip_actions)
runner = MjlabOnPolicyRunner(env, asdict(agent_cfg), device=dev)
runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=dev)
policy = runner.get_inference_policy(device=dev)

term = raw.command_manager.get_term("cmd")
robot = raw.scene["robot"]
wheel_term = raw.action_manager.get_term("wheel_vel")
leg_term = raw.action_manager.get_term("leg_pos")
leg_joint_names = [robot.joint_names[i] for i in leg_term._target_ids]
wheel_joint_names = [robot.joint_names[i] for i in wheel_term._target_ids]

# obs(actor) 拼接顺序(来自 ObservationManager 打印): projected_gravity(3) pitch_rate(1)
# leg_pos(4) leg_vel(4) wheel_vel(2) command(3) = 17 (已去掉上一步动作观测)
OBS_LAYOUT = [
  ("projected_gravity", 3), ("pitch_rate", 1), ("leg_pos", 4), ("leg_vel", 4),
  ("wheel_vel", 2), ("command", 3),
]

VX, WZ, H = 0.0, 0.0, 0.12
obs, _ = env.reset()
frames = []
log_obs, log_act, log_leg_q, log_wheel_v, log_leg_q_act, log_wheel_v_act = [], [], [], [], [], []
fell = False
for t in range(N):
  term._cmd[:] = torch.tensor([VX, WZ, H], device=dev)
  term.time_left[:] = 1e9
  with torch.no_grad():
    act = policy(obs)
  log_obs.append(obs["actor"][0].cpu().numpy().copy())
  log_act.append(act[0].cpu().numpy().copy())
  obs, rew, dones, _ = env.step(act)
  log_leg_q.append(leg_term._processed_actions[0].cpu().numpy().copy())
  log_wheel_v.append(wheel_term._processed_actions[0].cpu().numpy().copy())
  log_leg_q_act.append(robot.data.joint_pos[0, leg_term._target_ids].cpu().numpy().copy())
  log_wheel_v_act.append(robot.data.joint_vel[0, wheel_term._target_ids].cpu().numpy().copy())
  if t % 3 == 0:
    frames.append(raw.render())
  if dones[0] and t < N - 1:
    fell = True

media.write_video(str(out / "stand_h0.12.mp4"), frames, fps=33)

np.savez(
  out / "stand_diag.npz",
  obs=np.stack(log_obs), action_raw=np.stack(log_act),
  leg_target_rad=np.stack(log_leg_q), leg_target_deg=np.degrees(np.stack(log_leg_q)),
  wheel_target_rad_s=np.stack(log_wheel_v),
  leg_actual_rad=np.stack(log_leg_q_act), wheel_actual_rad_s=np.stack(log_wheel_v_act),
  leg_joint_names=np.array(leg_joint_names), wheel_joint_names=np.array(wheel_joint_names),
  obs_layout=np.array([f"{n}:{d}" for n, d in OBS_LAYOUT]),
)
print(f"腿关节顺序: {leg_joint_names}")
print(f"轮关节顺序: {wheel_joint_names}")
print(f"obs(actor) 拼接顺序: {OBS_LAYOUT}  共 {sum(d for _, d in OBS_LAYOUT)} 维")
print(f"保存 {N} 步到 {out / 'stand_diag.npz'}, 录像 {out / 'stand_h0.12.mp4'}")
print(f"episode_reset(摔倒)={fell}")
