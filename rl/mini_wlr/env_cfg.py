"""Mini 轮腿小车: 平地平衡 + 速度跟踪 (前进 vx、偏航 wz)。

所有物理参数(舵机/轮电机)均为假设值, 见 ACT_* 常量; 后续用实测辨识结果替换。
关节角定义: 腿主动关节 q = 五边形内角 - 120°(MJCF 零位内角为 120°), 范围 [-30°, 30°] 对应内角 90°~150°。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import mujoco
import torch

from mjlab.actuator import BuiltinPositionActuatorCfg, BuiltinVelocityActuatorCfg
from mjlab.entity import Entity, EntityArticulationInfoCfg, EntityCfg
from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs import mdp as envs_mdp
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionActionCfg, JointVelocityActionCfg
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

_XML = Path(__file__).resolve().parents[2] / "robot_description" / "mjcf" / "robot.xml"

# ---- 假设的执行器参数(待辨识) ----
SERVO_KP = 12.0  # N·m/rad
SERVO_KD = 0.4  # N·m·s/rad
SERVO_TORQUE = 2.0  # N·m (约 20kg·cm 级总线舵机)
SERVO_ARMATURE = 0.002
SIM_DT = 0.005  # 物理步长; 控制 decimation=2 => 100Hz
# 指令延迟(物理步数, 每步 5ms): 舵机 0~30ms, 轮电机(CAN) 0~10ms; 每约 1 个回合重采样一次
SERVO_DELAY_STEPS = (0, 6)
WHEEL_DELAY_STEPS = (0, 2)
DELAY_RESAMPLE_STEPS = 4000
# 高度指令: 机体离地高度(底盘原点, 轮底触地)。几何(内角=120°+q): q=-28°→0.144, -10°(内角110°站姿)→0.129, 0°→0.116, 20°→0.078, 28°→0.059; q>~35° 奇异
HEIGHT_RANGE = (0.09, 0.14)
WHEEL_KD = 0.05  # N·m·s/rad, 速度环
WHEEL_TORQUE = 0.4  # N·m
WHEEL_ARMATURE = 0.0005
WHEEL_MAX_SPEED = 20.0  # rad/s, 动作 ±1 对应的轮速目标(约 0.56 m/s)

# 站姿: 内角 110° (q=-10°), 对应被动关节由闭环解出
HOME_LEG_Q = math.radians(-10.0)
HOME_PASSIVE_Q = 0.3230
LEG_ACT = "leg_[lr]_(front|back)"
WHEEL_ACT = "wheel_[lr]"

_ROBOT = SceneEntityCfg("robot", joint_names=(LEG_ACT,))
_WHEEL = SceneEntityCfg("robot", joint_names=(WHEEL_ACT,))


def _spec() -> mujoco.MjSpec:
  return mujoco.MjSpec.from_file(str(_XML))


def _robot_cfg() -> EntityCfg:
  return EntityCfg(
    spec_fn=_spec,
    articulation=EntityArticulationInfoCfg(
      actuators=(
        BuiltinPositionActuatorCfg(
          target_names_expr=(LEG_ACT,),
          stiffness=SERVO_KP,
          damping=SERVO_KD,
          effort_limit=SERVO_TORQUE,
          armature=SERVO_ARMATURE,
          delay_min_lag=SERVO_DELAY_STEPS[0],
          delay_max_lag=SERVO_DELAY_STEPS[1],
          delay_update_period=DELAY_RESAMPLE_STEPS,
        ),
        BuiltinVelocityActuatorCfg(
          target_names_expr=(WHEEL_ACT,),
          damping=WHEEL_KD,
          effort_limit=WHEEL_TORQUE,
          armature=WHEEL_ARMATURE,
          delay_min_lag=WHEEL_DELAY_STEPS[0],
          delay_max_lag=WHEEL_DELAY_STEPS[1],
          delay_update_period=DELAY_RESAMPLE_STEPS,
        ),
      ),
    ),
    init_state=EntityCfg.InitialStateCfg(
      pos=(0.0, 0.0, 0.133),
      # 注意: mjlab 用 re.match(前缀匹配)且先匹配者生效, 所以 passive 必须写在前面,
      # 否则 LEG_ACT 会把 *_passive 也匹配走
      joint_pos={
        "leg_[lr]_(front|back)_passive": HOME_PASSIVE_Q,
        LEG_ACT: HOME_LEG_Q,
        WHEEL_ACT: 0.0,
      },
      joint_vel={".*": 0.0},
    ),
  )


# ---- 指令: [vx, wz, height] ----
@dataclass(kw_only=True)
class WLRCommandCfg(CommandTermCfg):
  entity_name: str = "robot"
  rel_standing_envs: float = 0.3  # 这部分 env 的 vx=wz=0(高度仍随机)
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
  for k in ("front", "back"):
    d = d + torch.square(q[:, idx[f"leg_l_{k}"]] - q[:, idx[f"leg_r_{k}"]])
  return d


def leg_action_smooth(env: ManagerBasedRlEnv) -> torch.Tensor:
  """腿动作二阶差分(参考项目 action_smooth, 只含腿, 不含轮)。"""
  am = env.action_manager
  acc = am.action[:, :4] - 2 * am.prev_action[:, :4] + am.prev_prev_action[:, :4]
  return torch.sum(torch.square(acc), dim=1)


def leg_action_rate(env: ManagerBasedRlEnv) -> torch.Tensor:
  am = env.action_manager
  return torch.sum(torch.square(am.action[:, :4] - am.prev_action[:, :4]), dim=1)


def wheel_action_rate(env: ManagerBasedRlEnv) -> torch.Tensor:
  am = env.action_manager
  return torch.sum(torch.square(am.action[:, 4:] - am.prev_action[:, 4:]), dim=1)


def base_collision(env: ManagerBasedRlEnv, sensor_name: str) -> torch.Tensor:
  sensor: ContactSensor = env.scene[sensor_name]
  assert sensor.data.found is not None
  return torch.any(sensor.data.found > 0, dim=-1).float()


def balance_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
  # actor 23 维: 重力投影3 + 俯仰角速度1 + 腿角4 + 腿角速度4 + 轮速2 + 上一步动作6 + 指令(vx,wz,height)3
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
      func=envs_mdp.joint_vel_rel,
      params={"asset_cfg": _WHEEL},
      noise=Unoise(n_min=-0.3, n_max=0.3),
      scale=0.1,
    ),
    "actions": ObservationTermCfg(func=envs_mdp.last_action),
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
    "leg_pos": JointPositionActionCfg(
      entity_name="robot", actuator_names=(LEG_ACT,), scale=0.45, use_default_offset=True
    ),
    "wheel_vel": JointVelocityActionCfg(
      entity_name="robot", actuator_names=(WHEEL_ACT,), scale=WHEEL_MAX_SPEED, use_default_offset=True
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
          "x": (-0.2, 0.2), "y": (-0.2, 0.2), "z": (0.0, 0.01),
          "roll": (-0.05, 0.05), "pitch": (-0.1, 0.1), "yaw": (-3.14, 3.14),
        },
        "velocity_range": {},
      },
    ),
    # 复位关节到站姿(不加这项关节会停在 MJCF 零位 q=0, 即内角 120°)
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
      interval_range_s=(2.0, 5.0),
      params={"velocity_range": {"x": (-0.3, 0.3), "y": (-0.2, 0.2), "yaw": (-0.5, 0.5)}},
    ),
    # 地面摩擦压到很小, 这样接触摩擦(取两个 geom 的最大值)由轮子的随机摩擦决定
    "ground_friction": EventTermCfg(
      mode="startup", func=dr.geom_friction,
      params={"asset_cfg": SceneEntityCfg("terrain", geom_names=("terrain",)),
              "operation": "abs", "ranges": (0.05, 0.05)},
    ),
    "wheel_friction": EventTermCfg(
      mode="startup", func=dr.geom_friction,
      params={"asset_cfg": SceneEntityCfg("robot", geom_names=("l_wheel_col", "r_wheel_col")),
              "operation": "abs", "ranges": (0.3, 1.5)},
    ),
    # 机体质量/惯量 ±~20%(alpha=±0.1 => 质量 ×e^{2α})
    "base_mass": EventTermCfg(
      mode="startup", func=dr.pseudo_inertia,
      params={"asset_cfg": SceneEntityCfg("robot", body_names=("base",)),
              "alpha_range": (-0.1, 0.1)},
    ),
    "base_com": EventTermCfg(
      mode="startup", func=dr.body_com_offset,
      params={"asset_cfg": SceneEntityCfg("robot", body_names=("base",)),
              "operation": "add", "ranges": {0: (-0.015, 0.015), 1: (-0.015, 0.015), 2: (-0.015, 0.015)}},
    ),
    "servo_gains": EventTermCfg(
      mode="startup", func=dr.pd_gains,
      # actuators 列表里第 0 个是腿(位置环); 轮子是速度环, pd_gains 不支持
      params={"asset_cfg": SceneEntityCfg("robot", actuator_ids=[0]),
              "kp_range": (0.9, 1.1), "kd_range": (0.9, 1.1)},
    ),
    "effort_limits": EventTermCfg(
      mode="startup", func=dr.effort_limits,
      params={"asset_cfg": SceneEntityCfg("robot", actuator_ids=[0]), "effort_limit_range": (0.9, 1.1)},
    ),
    # 舵机零位漂移(小量, ±0.03rad≈±1.7°)
    "servo_zero_drift": EventTermCfg(
      mode="startup", func=dr.encoder_bias,
      params={"asset_cfg": _ROBOT, "bias_range": (-0.03, 0.03)},
    ),
  }
  if play:
    events.pop("push_robot")

  # 腿选择只含 4 个主动关节, 轮子的 dof_vel 不罚(与参考项目一致)
  rewards = {
    "track_lin_vel": RewardTermCfg(func=track_lin_vel, weight=1.0, params={"sigma": 0.05}),
    "track_lin_vel_enhance": RewardTermCfg(
      func=track_lin_vel, weight=1.0, params={"sigma": 0.05, "enhance": True}
    ),
    "track_ang_vel": RewardTermCfg(func=track_ang_vel, weight=1.0, params={"sigma": 0.1}),
    "base_height": RewardTermCfg(func=base_height_track, weight=1.0, params={"sigma": 0.0005}),
    "nominal_state": RewardTermCfg(
      func=leg_asymmetry, weight=-0.1, params={"asset_cfg": _ROBOT}
    ),
    "lin_vel_z": RewardTermCfg(func=lin_vel_z_l2, weight=-2.0),
    "ang_vel_xy": RewardTermCfg(func=ang_vel_xy_l2, weight=-0.05),
    "orientation": RewardTermCfg(func=envs_mdp.flat_orientation_l2, weight=-10.0),
    "dof_vel": RewardTermCfg(func=envs_mdp.joint_vel_l2, weight=-0.01, params={"asset_cfg": _ROBOT}),
    "dof_acc": RewardTermCfg(func=envs_mdp.joint_acc_l2, weight=-2.5e-7, params={"asset_cfg": _ROBOT}),
    "torques": RewardTermCfg(func=envs_mdp.joint_torques_l2, weight=-1e-4),
    # 腿的速度/动作变化重罚, 抑制 2~6Hz 腿部摆动(上一版权重照搬参考项目, 实际量级 1e-3~1e-5 形同虚设)
    "leg_action_rate": RewardTermCfg(func=leg_action_rate, weight=-0.1),
    "wheel_action_rate": RewardTermCfg(func=wheel_action_rate, weight=-0.01),
    "action_smooth": RewardTermCfg(func=leg_action_smooth, weight=-0.1),
    "collision": RewardTermCfg(func=base_collision, weight=-1.0, params={"sensor_name": "base_ground"}),
    "dof_pos_limits": RewardTermCfg(
      func=envs_mdp.joint_pos_limits, weight=-1.0, params={"asset_cfg": _ROBOT}
    ),
    "terminated": RewardTermCfg(func=envs_mdp.is_terminated, weight=-5.0),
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
    primary=ContactMatch(mode="body", pattern="base", entity="robot"),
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
      entity_name="robot", body_name="base",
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
    max_iterations=3000,
  )
