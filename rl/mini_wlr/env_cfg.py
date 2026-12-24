"""Mini 轮腿小车: 平地平衡 + 速度跟踪 (前进 vx、偏航 wz)。

所有物理参数(舵机/轮电机)均为假设值, 见 ACT_* 常量; 后续用实测辨识结果替换。
关节角定义: 腿舵机关节 q 为 MJCF 关节角(rad), 零位=腿伸直(最高), 右侧范围 [0, 1.047], 左侧镜像 [-1.047, 0]。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import mujoco
import torch

from mjlab.actuator import XmlActuatorCfg
from mjlab.entity import Entity, EntityArticulationInfoCfg, EntityCfg
from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs import mdp as envs_mdp
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionActionCfg, JointVelocityActionCfg
from mjlab.envs.mdp.actions.actions import JointPositionAction, JointVelocityAction
from mjlab.managers.action_manager import ActionTermCfg
from mjlab.managers.command_manager import CommandTerm, CommandTermCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.rl import RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from mjlab.scene import SceneCfg
from mjlab.sensor import ContactMatch, ContactSensor, ContactSensorCfg
from mjlab.sim import MujocoCfg, SimulationCfg
from mjlab.tasks.velocity.mdp import illegal_contact
from mjlab.terrains import TerrainEntityCfg
from mjlab.utils.noise import UniformNoiseCfg as Unoise
from mjlab.viewer import ViewerConfig

if TYPE_CHECKING:
  from mjlab.envs import ManagerBasedRlEnv

_XML = Path(__file__).resolve().parents[2] / "robot_description" / "mjcf_2024" / "2024" / "2024.xml"

# ---- 执行器参数: 实测辨识 all_identified_params.json (2026-12-22) ----
# 步骤响应 ARX 闭环辨识 → 等效二阶: fn≈1.35Hz, ζ≈0.63, ωn≈8.5rad/s
# KP = ωn²·J_eff(mujoco) ≈ 0.84 N·m/rad (中位数, 4 舵机范围 0.75~1.21)
# 总闭环阻尼 ≈ 0.125 N·m·s/rad = xml_damping(0.02) + SERVO_KD(0.10)
SERVO_KP = 0.84  # N·m/rad, 闭环等效位置刚度(ARX step 中位数)
SERVO_KD = 0.10  # N·m·s/rad, 闭环等效阻尼(总CL阻尼0.125 - xml_damping 0.02)
SIM_DT = 0.005  # 物理步长; 控制 decimation=2 => 100Hz
# 指令延迟(物理步数, 每步 5ms): 舵机 ARX 纯延迟 60~80ms, 轮 15~35ms; 每约 1 个回合重采样一次
SERVO_DELAY_STEPS = (10, 18)   # 50~90ms, 覆盖 ARX 延迟 60~80ms ± 裕量
WHEEL_DELAY_STEPS = (3, 7)     # 15~35ms, 覆盖两轮 onset/ARX 延迟包络
DELAY_RESAMPLE_STEPS = 4000
# 高度指令: 机体离地高度(底盘原点, 轮底触地)。几何(|舵机 q|, 实测闭环解): 0→0.145, 0.2→0.138, 0.4→0.126(站姿), 0.6→0.109, 0.8→0.088, 1.0→0.061
HEIGHT_RANGE = (0.09, 0.14)
# 扭矩上限(forcerange)、armature 写在 2024.xml; damping=0.02(被动粘滞), frictionloss=0.08(库仑摩擦, 辨识中位数)
WHEEL_KD = 1.9e-3  # N·m·s/rad, 轮速纯 P 增益(辨识 fit2_fn 中位数 0.00184, 现值在范围内)
# 固件 MIT 位置增益 kp=0.074 N·m/rad 在速度模式下不用, 故不进 PD; 扭矩上限 ±0.025 N·m 在 XML 的 <motor>
WHEEL_FW_MAX_SPEED = 122.4  # rad/s, 3V 限压下固件最大转速(实测有效最大 ~18.4 rad/s)
WHEEL_MAX_SPEED = 20.0  # rad/s, 动作 ±1 对应的轮速目标(约 0.56 m/s)

# 站姿: 舵机 |q|=π/6 (内角 120°), 从动关节由闭环解出(|q|=0.951 rad); 离地高度约 0.116 m。
# 右侧舵机(joint3/4)正向弯曲, 左侧(joint7/8)轴向镜像, 取负; 范围 [0, 1.047]。
# 动作 a∈[-1,1] -> 五边形内角 θ∈[π/2, 5π/6] (90°~150°), θ = 2π/3 + a·π/6;
# 舵机关节角 |q| = θ - π/2 (右侧 +, 左侧镜像 -), 即 |q| = (π/6)(1+a), 恰好铺满关节范围 [0, π/3=1.047]。
# a=0 -> θ=120° -> |q|=π/6, 站姿高度约 0.116 m
HOME_SERVO_Q = math.pi / 6
HOME_FOLLOW_Q = 0.9514  # |q|=π/6 时闭环解出的从动关节角
LEG_Q_RANGE = math.pi / 3
LEG_ACT = "joint[3478]_servo(rf|rb|lb|lf)"
WHEEL_ACT = "joint[12]_wheel[rl]"

_ROBOT = SceneEntityCfg("robot", joint_names=(LEG_ACT,))
_WHEEL = SceneEntityCfg("robot", joint_names=(WHEEL_ACT,))


def _spec() -> mujoco.MjSpec:
  return mujoco.MjSpec.from_file(str(_XML))


def _robot_cfg() -> EntityCfg:
  return EntityCfg(
    spec_fn=_spec,
    articulation=EntityArticulationInfoCfg(
      # 执行器全部在 2024.xml 里定义为 <motor>(力矩), 顺序: 轮(0,1) -> 腿(2~5), 与动作顺序一致。
      # PD 在下面的 PdPositionAction/PdVelocityAction 里算; delay 作用在输出力矩上。
      actuators=(
        XmlActuatorCfg(
          target_names_expr=(WHEEL_ACT,),
          delay_min_lag=WHEEL_DELAY_STEPS[0],
          delay_max_lag=WHEEL_DELAY_STEPS[1],
          delay_update_period=DELAY_RESAMPLE_STEPS,
        ),
        XmlActuatorCfg(
          target_names_expr=(LEG_ACT,),
          delay_min_lag=SERVO_DELAY_STEPS[0],
          delay_max_lag=SERVO_DELAY_STEPS[1],
          delay_update_period=DELAY_RESAMPLE_STEPS,
        ),
      ),
    ),
    init_state=EntityCfg.InitialStateCfg(
      pos=(0.0, 0.0, 0.118),
      # 注意: mjlab 用 re.match(前缀匹配)且先匹配者生效, 所以 passive 必须写在前面,
      # 否则 LEG_ACT 会把 *_passive 也匹配走
      joint_pos={
        "joint(5|6)_follow.*": -HOME_FOLLOW_Q,  # 右侧从动(轴 -y/+y 与舵机同向耦合, 符号由闭环解得)
        "joint(9|10)_follow.*": HOME_FOLLOW_Q,
        "joint[34]_servo.*": HOME_SERVO_Q,
        "joint[78]_servo.*": -HOME_SERVO_Q,
        WHEEL_ACT: 0.0,
      },
      joint_vel={".*": 0.0},
    ),
  )


# ---- PD 动作项: 目标 -> 力矩 -> <motor> 的 ctrl ----
@dataclass(kw_only=True)
class PdPositionActionCfg(JointPositionActionCfg):
  kp: float
  kd: float

  def build(self, env: ManagerBasedRlEnv) -> "PdPositionAction":
    return PdPositionAction(self, env)


class PdPositionAction(JointPositionAction):
  """tau = kp*(目标角 - q) - kd*qdot, 扭矩限幅由 XML 的 forcerange 完成。"""

  def __init__(self, cfg: PdPositionActionCfg, env: ManagerBasedRlEnv):
    super().__init__(cfg, env)
    shape = (self.num_envs, self.action_dim)
    self.kp = torch.full(shape, cfg.kp, device=self.device)
    self.kd = torch.full(shape, cfg.kd, device=self.device)
    self.default_kp, self.default_kd = self.kp.clone(), self.kd.clone()

  def apply_actions(self) -> None:
    d, ids = self._entity.data, self._target_ids
    target = self._processed_actions - d.encoder_bias[:, ids]
    tau = self.kp * (target - d.joint_pos[:, ids]) - self.kd * d.joint_vel[:, ids]
    self._entity.set_joint_effort_target(tau, joint_ids=ids)


@dataclass(kw_only=True)
class PdVelocityActionCfg(JointVelocityActionCfg):
  kd: float

  def build(self, env: ManagerBasedRlEnv) -> "PdVelocityAction":
    return PdVelocityAction(self, env)


class PdVelocityAction(JointVelocityAction):
  """tau = kd*(目标转速 - qdot)。"""

  def __init__(self, cfg: PdVelocityActionCfg, env: ManagerBasedRlEnv):
    super().__init__(cfg, env)
    self.kd = torch.full((self.num_envs, self.action_dim), cfg.kd, device=self.device)
    self.default_kd = self.kd.clone()

  def apply_actions(self) -> None:
    d, ids = self._entity.data, self._target_ids
    tau = self.kd * (self._processed_actions - d.joint_vel[:, ids])
    self._entity.set_joint_effort_target(tau, joint_ids=ids)


def randomize_pd_gains(env, env_ids, term_name: str, kp_range=(1.0, 1.0), kd_range=(1.0, 1.0)) -> None:
  """按默认增益的倍数随机化指定动作项的 kp/kd(替代 dr.pd_gains)。"""
  term = env.action_manager.get_term(term_name)
  if env_ids is None:
    env_ids = torch.arange(env.num_envs, device=env.device)
  n = len(env_ids)
  u = lambda r: torch.empty(n, 1, device=env.device).uniform_(*r)
  if hasattr(term, "kp"):
    term.kp[env_ids] = term.default_kp[env_ids] * u(kp_range)
  term.kd[env_ids] = term.default_kd[env_ids] * u(kd_range)


# ---- 指令: [vx, wz, height] ----
@dataclass(kw_only=True)
class WLRCommandCfg(CommandTermCfg):
  entity_name: str = "robot"
  rel_standing_envs: float = 0.5  # 半数 env 纯站立(vx=wz=0), 优先学平衡
  vx: tuple[float, float] = (-0.4, 0.4)
  wz: tuple[float, float] = (-1.0, 1.0)
  height: tuple[float, float] = HEIGHT_RANGE

  def build(self, env: ManagerBasedRlEnv) -> "WLRCommand":
    return WLRCommand(self, env)


class WLRCommand(CommandTerm):
  cfg: WLRCommandCfg

  def __init__(self, cfg: WLRCommandCfg, env: ManagerBasedRlEnv):
    super().__init__(cfg, env)
    self.robot: Entity = env.scene[cfg.entity_name]
    self._cmd = torch.zeros(self.num_envs, 3, device=self.device)
    self.metrics["error_vx"] = torch.zeros(self.num_envs, device=self.device)
    self.metrics["error_wz"] = torch.zeros(self.num_envs, device=self.device)
    self.metrics["error_height"] = torch.zeros(self.num_envs, device=self.device)

  @property
  def command(self) -> torch.Tensor:
    return self._cmd

  def _update_metrics(self) -> None:
    n = self.cfg.resampling_time_range[1] / self._env.step_dt
    d = self.robot.data
    self.metrics["error_vx"] += torch.abs(self._cmd[:, 0] - d.root_link_lin_vel_b[:, 0]) / n
    self.metrics["error_wz"] += torch.abs(self._cmd[:, 1] - d.root_link_ang_vel_b[:, 2]) / n
    self.metrics["error_height"] += torch.abs(self._cmd[:, 2] - d.root_link_pos_w[:, 2]) / n

  def _resample_command(self, env_ids: torch.Tensor) -> None:
    r = torch.empty(len(env_ids), device=self.device)
    self._cmd[env_ids, 0] = r.uniform_(*self.cfg.vx)
    self._cmd[env_ids, 1] = r.uniform_(*self.cfg.wz)
    self._cmd[env_ids, 2] = r.uniform_(*self.cfg.height)
    standing = r.uniform_(0.0, 1.0) <= self.cfg.rel_standing_envs
    self._cmd[env_ids[standing], :2] = 0.0

  def _update_command(self, env_ids: torch.Tensor | None) -> None:
    del env_ids


# ---- 观测 ----
def pitch_rate(env: ManagerBasedRlEnv) -> torch.Tensor:
  """陀螺仪俯仰角速度(机体系 y 轴), 1 维。"""
  return env.scene["robot"].data.root_link_ang_vel_b[:, 1:2]


def wheel_vel_forward(env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  """轮速, 符号统一为"向前滚为正"(左轮关节轴反向, 取负)。"""
  asset: Entity = env.scene[asset_cfg.name]
  ids = asset_cfg.joint_ids
  sign = torch.tensor(
    [-1.0 if "wheell" in asset.joint_names[i] else 1.0 for i in ids], device=env.device
  )
  return asset.data.joint_vel[:, ids] * sign


def base_height(env: ManagerBasedRlEnv) -> torch.Tensor:
  """机体离地高度(仅 critic 使用)。"""
  return env.scene["robot"].data.root_link_pos_w[:, 2:3]


# ---- 奖励(参考 Meta-WL-Gym / wheel_legged_gym) ----
def _cmd(env: ManagerBasedRlEnv) -> torch.Tensor:
  return env.command_manager.get_command("cmd")


def track_lin_vel(env: ManagerBasedRlEnv, sigma: float, enhance: bool = False) -> torch.Tensor:
  err = torch.square(_cmd(env)[:, 0] - env.scene["robot"].data.root_link_lin_vel_b[:, 0])
  return torch.exp(-err / (sigma * 10.0)) - 1.0 if enhance else torch.exp(-err / sigma)


def track_ang_vel(env: ManagerBasedRlEnv, sigma: float) -> torch.Tensor:
  err = torch.square(_cmd(env)[:, 1] - env.scene["robot"].data.root_link_ang_vel_b[:, 2])
  return torch.exp(-err / sigma)


def base_height_track(env: ManagerBasedRlEnv, sigma: float) -> torch.Tensor:
  err = torch.square(env.scene["robot"].data.root_link_pos_w[:, 2] - _cmd(env)[:, 2])
  return torch.exp(-err / sigma)


def lin_vel_z_l2(env: ManagerBasedRlEnv) -> torch.Tensor:
  return torch.square(env.scene["robot"].data.root_link_lin_vel_b[:, 2])


def ang_vel_xy_l2(env: ManagerBasedRlEnv) -> torch.Tensor:
  return torch.sum(torch.square(env.scene["robot"].data.root_link_ang_vel_b[:, :2]), dim=1)


def leg_asymmetry(env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  """左右腿主动关节差异(对应参考项目 nominal_state)。"""
  asset: Entity = env.scene[asset_cfg.name]
  q = asset.data.joint_pos[:, asset_cfg.joint_ids]
  names = [asset.joint_names[i] for i in asset_cfg.joint_ids]
  idx = {n: i for i, n in enumerate(names)}
  d = 0.0
  # 左右舵机轴向镜像: 对称姿态下 q_l = -q_r, 所以用和
  for l, r in (("joint8_servolf", "joint3_servorf"), ("joint7_servolb", "joint4_servorb")):
    d = d + torch.square(q[:, idx[l]] + q[:, idx[r]])
  return d


def leg_action_smooth(env: ManagerBasedRlEnv) -> torch.Tensor:
  """腿动作二阶差分(参考项目 action_smooth, 只含腿, 不含轮)。"""
  am = env.action_manager
  acc = am.action[:, 2:] - 2 * am.prev_action[:, 2:] + am.prev_prev_action[:, 2:]
  return torch.sum(torch.square(acc), dim=1)


def leg_action_rate(env: ManagerBasedRlEnv) -> torch.Tensor:
  am = env.action_manager
  return torch.sum(torch.square(am.action[:, 2:] - am.prev_action[:, 2:]), dim=1)


def wheel_action_rate(env: ManagerBasedRlEnv) -> torch.Tensor:
  am = env.action_manager
  return torch.sum(torch.square(am.action[:, :2] - am.prev_action[:, :2]), dim=1)


def base_collision(env: ManagerBasedRlEnv, sensor_name: str) -> torch.Tensor:
  sensor: ContactSensor = env.scene[sensor_name]
  assert sensor.data.found is not None
  return torch.any(sensor.data.found > 0, dim=-1).float()


def balance_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
  # actor 17 维: 重力投影3 + 俯仰角速度1 + 腿角4 + 腿角速度4 + 轮速2 + 指令(vx,wz,height)3
  # (上一步动作观测已去掉: 会在 obs 里形成正反馈, 导致动作震荡)
  actor_terms = {
    "projected_gravity": ObservationTermCfg(
      func=envs_mdp.projected_gravity, noise=Unoise(n_min=-0.03, n_max=0.03)
    ),
    "pitch_rate": ObservationTermCfg(func=pitch_rate, noise=Unoise(n_min=-0.1, n_max=0.1)),
    "leg_pos": ObservationTermCfg(
      func=envs_mdp.joint_pos_rel,
      params={"asset_cfg": _ROBOT, "biased": True},  # 含零位漂移(encoder_bias)
      noise=Unoise(n_min=-0.01, n_max=0.01),
    ),
    "leg_vel": ObservationTermCfg(  # 真机由位置差分得到, 噪声较大
      func=envs_mdp.joint_vel_rel,
      params={"asset_cfg": _ROBOT},
      noise=Unoise(n_min=-0.5, n_max=0.5),
    ),
    "wheel_vel": ObservationTermCfg(
      func=wheel_vel_forward,
      params={"asset_cfg": _WHEEL},
      noise=Unoise(n_min=-0.4, n_max=0.4),  # G431 速度反馈量化半 LSB≈0.383 rad/s
      scale=0.1,
    ),
    "command": ObservationTermCfg(
      func=envs_mdp.generated_commands, params={"command_name": "cmd"}
    ),
  }
  critic_terms = {
    **{k: ObservationTermCfg(func=v.func, params=v.params, scale=v.scale) for k, v in actor_terms.items()},
    "base_lin_vel": ObservationTermCfg(func=envs_mdp.base_lin_vel),
    "base_height": ObservationTermCfg(func=base_height),
  }
  observations = {
    "actor": ObservationGroupCfg(actor_terms, enable_corruption=not play),
    "critic": ObservationGroupCfg(critic_terms),
  }

  actions: dict[str, ActionTermCfg] = {
    # 动作向量顺序: [轮 0:2, 腿 2:6], 与执行器顺序一致
    "wheel_vel": PdVelocityActionCfg(
      entity_name="robot", actuator_names=(WHEEL_ACT,), use_default_offset=False,
      # 左轮关节轴(0 -1 0)与右轮(0 1 0)相反, 取负使 a>0 对两个轮子都是"向前滚"
      scale={"joint1_wheelr": WHEEL_MAX_SPEED, "joint2_wheell": -WHEEL_MAX_SPEED},
      clip={"joint[12]_wheel.*": (-WHEEL_FW_MAX_SPEED, WHEEL_FW_MAX_SPEED)},
      kd=WHEEL_KD,
    ),
    "leg_pos": PdPositionActionCfg(
      entity_name="robot", actuator_names=(LEG_ACT,), use_default_offset=False,
      scale={"joint[34]_servo.*": math.pi / 6, "joint[78]_servo.*": -math.pi / 6},
      offset={"joint[34]_servo.*": math.pi / 6, "joint[78]_servo.*": -math.pi / 6},
      clip={"joint[34]_servo.*": (0.0, LEG_Q_RANGE), "joint[78]_servo.*": (-LEG_Q_RANGE, 0.0)},
      kp=SERVO_KP, kd=SERVO_KD,
    ),
  }

  commands: dict[str, CommandTermCfg] = {
    "cmd": WLRCommandCfg(resampling_time_range=(3.0, 8.0), debug_vis=False)
  }

  events = {
    "reset_base": EventTermCfg(
      func=envs_mdp.reset_root_state_uniform,
      mode="reset",
      params={
        "pose_range": {
          # 欠阻尼动力学下收窄初始倾角(过大会导致大量即死 episode, 梯度信号差)
          "x": (-0.2, 0.2), "y": (-0.2, 0.2), "z": (0.0, 0.01),
          "roll": (-0.08, 0.08), "pitch": (-0.2, 0.2), "yaw": (-3.14, 3.14),
        },
        "velocity_range": {},
      },
    ),
    # 复位关节到站姿(不加这项关节会停在 MJCF 零位 q=0, 即腿完全伸直)
    "reset_robot_joints": EventTermCfg(
      func=envs_mdp.reset_joints_by_offset,
      mode="reset",
      params={
        "position_range": (0.0, 0.0),
        "velocity_range": (0.0, 0.0),
        "asset_cfg": SceneEntityCfg("robot", joint_names=(".*",)),
      },
    ),
    "push_robot": EventTermCfg(
      func=envs_mdp.push_by_setting_velocity,
      mode="interval",
      # 欠阻尼下降低扰动强度 + 降频, 避免训练初期大量倒地; 后期可酌情加大
      interval_range_s=(2.0, 5.0),
      params={"velocity_range": {
        "x": (-0.4, 0.4), "y": (-0.3, 0.3), "yaw": (-0.8, 0.8),
        "pitch": (-0.8, 0.8), "roll": (-0.4, 0.4),
      }},
    ),
    # 地面摩擦压到很小, 这样接触摩擦(取两个 geom 的最大值)由轮子的随机摩擦决定
    "ground_friction": EventTermCfg(
      mode="startup", func=dr.geom_friction,
      params={"asset_cfg": SceneEntityCfg("terrain", geom_names=("terrain",)),
              "operation": "abs", "ranges": (0.05, 0.05)},
    ),
    "wheel_friction": EventTermCfg(
      mode="startup", func=dr.geom_friction,
      params={"asset_cfg": SceneEntityCfg("robot", geom_names=("wheell_col", "wheelr_col")),
              "operation": "abs", "ranges": (0.3, 1.5)},
    ),
    # 机体质量/惯量 ±~20%(alpha=±0.1 => 质量 ×e^{2α})
    "base_mass": EventTermCfg(
      mode="startup", func=dr.pseudo_inertia,
      params={"asset_cfg": SceneEntityCfg("robot", body_names=("base_body",)),
              "alpha_range": (-0.1, 0.1)},
    ),
    "base_com": EventTermCfg(
      mode="startup", func=dr.body_com_offset,
      params={"asset_cfg": SceneEntityCfg("robot", body_names=("base_body",)),
              "operation": "add", "ranges": {0: (-0.015, 0.015), 1: (-0.015, 0.015), 2: (-0.015, 0.015)}},
    ),
    "servo_gains": EventTermCfg(
      mode="startup", func=randomize_pd_gains,
      # 辨识 4 舵机 KP 范围 0.75~1.21(相对中位数 0.90~1.44), 加裕量
      params={"term_name": "leg_pos", "kp_range": (0.7, 1.5), "kd_range": (0.7, 1.5)},
    ),
    # 舵机零位漂移(小量, ±0.03rad≈±1.7°)
    "servo_zero_drift": EventTermCfg(
      mode="startup", func=dr.encoder_bias,
      params={"asset_cfg": _ROBOT, "bias_range": (-0.03, 0.03)},
    ),
  }
  if play:
    events.pop("push_robot")

  # ---- 奖励: 稳定+抗抖优先, 指令跟踪放松 ----
  # 欠阻尼(ζ≈0.6) + 长延迟 → 动作高频抖动被放大成机体持续振荡;
  # 核心策略: 重罚动作变化率/加速度 + 重罚机体角速度, 迫使策略输出平滑
  rewards = {
    # 指令跟踪 — 权重低、sigma 宽
    "track_lin_vel": RewardTermCfg(func=track_lin_vel, weight=0.3, params={"sigma": 0.1}),
    "track_lin_vel_enhance": RewardTermCfg(
      func=track_lin_vel, weight=0.15, params={"sigma": 0.1, "enhance": True}
    ),
    "track_ang_vel": RewardTermCfg(func=track_ang_vel, weight=0.3, params={"sigma": 0.2}),
    # 平衡
    "base_height": RewardTermCfg(func=base_height_track, weight=2.5, params={"sigma": 0.0005}),
    "nominal_state": RewardTermCfg(
      func=leg_asymmetry, weight=-0.15, params={"asset_cfg": _ROBOT}
    ),
    "lin_vel_z": RewardTermCfg(func=lin_vel_z_l2, weight=-4.0),
    "ang_vel_xy": RewardTermCfg(func=ang_vel_xy_l2, weight=-3.0),    # ×2: 重罚俯仰/横滚振荡
    "orientation": RewardTermCfg(func=envs_mdp.flat_orientation_l2, weight=-15.0),
    # 关节速度/加速度 — 加重, 直接抑制关节高频抖动
    "dof_vel": RewardTermCfg(func=envs_mdp.joint_vel_l2, weight=-0.02, params={"asset_cfg": _ROBOT}),
    "dof_acc": RewardTermCfg(func=envs_mdp.joint_acc_l2, weight=-5e-7, params={"asset_cfg": _ROBOT}),
    "torques": RewardTermCfg(func=envs_mdp.joint_torques_l2, weight=-2e-4),
    # 腿动作平滑 — 大幅加重: 欠阻尼下动作抖动是机体振荡的根源
    "leg_action_rate": RewardTermCfg(func=leg_action_rate, weight=-1.0),   # -0.3→-1.0
    "action_smooth": RewardTermCfg(func=leg_action_smooth, weight=-1.0),   # -0.3→-1.0
    # 轮子动作也加重
    "wheel_action_rate": RewardTermCfg(func=wheel_action_rate, weight=-0.15),  # -0.05→-0.15
    "wheel_vel_l2": RewardTermCfg(func=envs_mdp.joint_vel_l2, weight=-0.01, params={"asset_cfg": _WHEEL}),
    # 生存
    "collision": RewardTermCfg(func=base_collision, weight=-2.0, params={"sensor_name": "base_ground"}),
    "dof_pos_limits": RewardTermCfg(
      func=envs_mdp.joint_pos_limits, weight=-1.0, params={"asset_cfg": _ROBOT}
    ),
    "terminated": RewardTermCfg(func=envs_mdp.is_terminated, weight=-10.0),
  }

  terminations = {
    "time_out": TerminationTermCfg(func=envs_mdp.time_out, time_out=True),
    # 机体碰地即终止(轮子触地不算)
    "base_hit_ground": TerminationTermCfg(
      func=illegal_contact, params={"sensor_name": "base_ground", "force_threshold": 1.0}
    ),
  }

  base_ground = ContactSensorCfg(
    name="base_ground",
    primary=ContactMatch(mode="body", pattern="base_body", entity="robot"),
    secondary=ContactMatch(mode="body", pattern="terrain"),
    fields=("found", "force"),
    reduce="none",
    num_slots=1,
    history_length=2,
  )

  return ManagerBasedRlEnvCfg(
    scene=SceneCfg(
      terrain=TerrainEntityCfg(terrain_type="plane"),
      entities={"robot": _robot_cfg()},
      sensors=(base_ground,),
      num_envs=4096,
      env_spacing=1.0,
    ),
    observations=observations,
    actions=actions,
    commands=commands,
    events=events,
    rewards=rewards,
    terminations=terminations,
    viewer=ViewerConfig(
      origin_type=ViewerConfig.OriginType.ASSET_BODY,
      entity_name="robot", body_name="base_body",
      distance=0.8, elevation=-10.0, azimuth=90.0,
    ),
    sim=SimulationCfg(
      nconmax=16, njmax=200,
      mujoco=MujocoCfg(timestep=SIM_DT, iterations=20, ls_iterations=20),
    ),
    decimation=2,  # 100 Hz 控制
    episode_length_s=1e10 if play else 20.0,
  )


def balance_ppo_cfg() -> RslRlOnPolicyRunnerCfg:
  return RslRlOnPolicyRunnerCfg(
    actor=RslRlModelCfg(
      hidden_dims=(128, 128), activation="elu", obs_normalization=True,
      distribution_cfg={"class_name": "GaussianDistribution", "init_std": 0.5, "std_type": "scalar"},
    ),
    critic=RslRlModelCfg(hidden_dims=(256, 128), activation="elu", obs_normalization=True),
    algorithm=RslRlPpoAlgorithmCfg(
      value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2,
      entropy_coef=0.005, num_learning_epochs=5, num_mini_batches=4,
      learning_rate=1.0e-3, schedule="adaptive", gamma=0.99, lam=0.95,
      desired_kl=0.01, max_grad_norm=1.0,
    ),
    experiment_name="mini_wlr_balance",
    save_interval=100,
    num_steps_per_env=24,
    max_iterations=5000,
  )
