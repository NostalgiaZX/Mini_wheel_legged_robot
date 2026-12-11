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
from mjlab.envs.mdp import dr
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg

ev = env_cfg.events
# 1) 机体质量 +35%(alpha=0.15 => e^{0.3}); 质心偏前偏上(x+2cm, z+1cm), 分布变差
ev["base_mass"] = EventTermCfg(mode="startup", func=dr.pseudo_inertia, params={
  "asset_cfg": SceneEntityCfg("robot", body_names=("base",)), "alpha_range": (0.15, 0.15)})
ev["base_com"] = EventTermCfg(mode="startup", func=dr.body_com_offset, params={
  "asset_cfg": SceneEntityCfg("robot", body_names=("base",)), "operation": "add",
  "ranges": {0: (0.02, 0.02), 1: (0.005, 0.005), 2: (0.01, 0.01)}})
# 2) 舵机: kp x0.75, kd x0.8, 力矩上限 x0.8; 延迟 30~50ms; 轮电机: 力矩 x0.8, 延迟 10~20ms
ev["servo_gains"] = EventTermCfg(mode="startup", func=dr.pd_gains, params={
  "asset_cfg": SceneEntityCfg("robot", actuator_ids=[0]), "kp_range": (0.75, 0.75), "kd_range": (0.8, 0.8)})
ev["effort_limits"] = EventTermCfg(mode="startup", func=dr.effort_limits, params={
  "asset_cfg": SceneEntityCfg("robot", actuator_ids=[0]), "effort_limit_range": (0.8, 0.8)})
acts = env_cfg.scene.entities["robot"].articulation.actuators
acts[0].delay_min_lag, acts[0].delay_max_lag = 6, 10
acts[1].delay_min_lag, acts[1].delay_max_lag = 2, 4
acts[1].effort_limit = acts[1].effort_limit * 0.8
# 3) 连杆关节摩擦不均匀(干摩擦 N·m, 每个关节取值不同)
JF = {"leg_l_front": 0.030, "leg_l_back": 0.010, "leg_r_front": 0.015, "leg_r_back": 0.040,
      "leg_l_front_passive": 0.005, "leg_l_back_passive": 0.025,
      "leg_r_front_passive": 0.035, "leg_r_back_passive": 0.010}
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
  ("push_x0.5", 0.0, 0.0, 0.12, 300),
]
N = 600  # 6s @100Hz
for name, vx, wz, h, push in SCEN:
  obs, _ = env.reset()
  frames, ev, ew, eh, fell = [], [], [], [], False
  for t in range(N):
    hh = h if h is not None else (0.14 - 0.05 * min(t / 500, 1.0) if t < 500 else 0.09)
    term._cmd[:] = torch.tensor([vx, wz, hh], device=dev)
    term.time_left[:] = 1e9
    if push is not None and t == push:
      v = torch.zeros(1, 6, device=dev); v[0, 0] = 0.5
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
