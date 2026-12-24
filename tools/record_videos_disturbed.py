"""[加强扰动版] 固定指令场景录像 + 打印跟踪误差。用法: python record_videos.py <checkpoint.pt> <输出目录>"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rl"))
from dataclasses import asdict
from pathlib import Path

import mediapy as media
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
env_cfg.viewer.width, env_cfg.viewer.height = 960, 540

# ---------------- 加强扰动(固定值, 可复现) ----------------
# 训练时各随机化项是逐项独立采样的, 不会在同一个 episode 里全部同时卡到边界值;
# 把它们同时钉在各自边界等于构造训练没见过的"全部最差"叠加工况, 比单项达到边界
# 严重得多。这里把大部分项收到训练范围中段, 只让 push 冲击保留在训练上限, 作为
# 视频里唯一的"亮点"扰动。
# 执行器全是 2024.xml 里的 <motor>(力矩型), command_field 检测为 "effort",
# 不落在 dr.pd_gains / dr.effort_limits 支持的分支里, 增益扰动走 env_cfg 里的
# randomize_pd_gains(按动作项 kp/kd 缩放)。
from mjlab.envs.mdp import dr
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mini_wlr.env_cfg import randomize_pd_gains

ev = env_cfg.events
# 1) 机体质量 +10%(训练 alpha 范围 ±0.1 的中段); 质心偏移约训练 ±1.5cm 边界的一半
ev["base_mass"] = EventTermCfg(mode="startup", func=dr.pseudo_inertia, params={
  "asset_cfg": SceneEntityCfg("robot", body_names=("base_body",)), "alpha_range": (0.05, 0.05)})
ev["base_com"] = EventTermCfg(mode="startup", func=dr.body_com_offset, params={
  "asset_cfg": SceneEntityCfg("robot", body_names=("base_body",)), "operation": "add",
  "ranges": {0: (0.008, 0.008), 1: (0.008, 0.008), 2: (0.008, 0.008)}})
# 2) 舵机 kp/kd 收到训练范围(0.7~1.5)中段, 不卡下限
ev["servo_gains"] = EventTermCfg(mode="startup", func=randomize_pd_gains, params={
  "term_name": "leg_pos", "kp_range": (0.9, 0.9), "kd_range": (0.9, 0.9)})
# 延迟收到训练范围中段(轮 3~7 步, 舵机 10~18 步 @ 200Hz 物理步), 不卡上限
acts = env_cfg.scene.entities["robot"].articulation.actuators
acts[0].delay_min_lag, acts[0].delay_max_lag = 5, 5      # 轮: 25ms
acts[1].delay_min_lag, acts[1].delay_max_lag = 13, 14    # 舵机: 65~70ms
# 3) 腿关节摩擦不均匀: 训练完全没随机化这项, 只加很小的量做"装配不理想"展示
JF = {"joint8_servolf": 0.006, "joint7_servolb": 0.003,
      "joint3_servorf": 0.003, "joint4_servorb": 0.008,
      "joint10_followlf": 0.001, "joint9_followlb": 0.005,
      "joint5_followrf": 0.006, "joint6_followrb": 0.003}
for jn, fv in JF.items():
  ev[f"jf_{jn}"] = EventTermCfg(mode="startup", func=dr.joint_friction, params={
    "asset_cfg": SceneEntityCfg("robot", joint_names=(jn + "$",)), "ranges": (fv, fv), "operation": "abs"})
# ------------------------------------------------------
agent_cfg = load_rl_cfg(task)
raw = ManagerBasedRlEnv(cfg=env_cfg, device=dev, render_mode="rgb_array")
env = RslRlVecEnvWrapper(raw, clip_actions=agent_cfg.clip_actions)
runner = MjlabOnPolicyRunner(env, asdict(agent_cfg), device=dev)
runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=dev)
policy = runner.get_inference_policy(device=dev)

term = raw.command_manager.get_term("cmd")
robot = raw.scene["robot"]
# (名称, vx, wz, height, 推力时刻(步))
SCEN = [
  ("stand_h0.12", 0.0, 0.0, 0.12, None),
  ("forward_0.3", 0.3, 0.0, 0.12, None),
  ("backward_-0.3", -0.3, 0.0, 0.12, None),
  ("turn_0.8", 0.0, 0.8, 0.12, None),
  ("height_sweep", 0.0, 0.0, None, None),
  ("push_x0.4", 0.0, 0.0, 0.12, 300),
]
PUSH_VX = 0.4  # 卡训练时 push_robot 的 x 范围(±0.4)上限, 不超出
N = 600  # 6s @100Hz
for name, vx, wz, h, push in SCEN:
  obs, _ = env.reset()
  frames, ev, ew, eh, fell = [], [], [], [], False
  for t in range(N):
    hh = h if h is not None else (0.14 - 0.05 * min(t / 500, 1.0) if t < 500 else 0.09)
    term._cmd[:] = torch.tensor([vx, wz, hh], device=dev)
    term.time_left[:] = 1e9
    if push is not None and t == push:
      v = torch.zeros(1, 6, device=dev); v[0, 0] = PUSH_VX
      robot.write_root_link_velocity_to_sim(v + robot.data.root_link_vel_w)
    with torch.no_grad():
      act = policy(obs)
    obs, rew, dones, _ = env.step(act)
    if t % 3 == 0:
      frames.append(raw.render())
    d = robot.data
    ev.append(abs(vx - d.root_link_lin_vel_b[0, 0].item()))
    ew.append(abs(wz - d.root_link_ang_vel_b[0, 2].item()))
    eh.append(abs(hh - d.root_link_pos_w[0, 2].item()))
    if dones[0] and t < N - 1:
      fell = True
  media.write_video(str(out / f"{name}.mp4"), frames, fps=33)
  print(f"{name:16s} |ev|={sum(ev)/N:.3f} |ew|={sum(ew)/N:.3f} |eh|={sum(eh)/N*1000:.1f}mm  episode_reset={fell}")
