/**
 ******************************************************************************
 * @file    mini_wheel_legged.cpp
 * @brief   Mini 轮腿小车控制逻辑(角速度/角度/速度/腿高四环级联 + 跳跃状态机)
 ******************************************************************************
 */

#include "app/mini_wheel_legged.h"

#include "app/motor_monitor.h"
#include "app/st3215.h"
#include "base/common/math.h"
bool debugmode=false;
namespace {
// 初始站立姿态(五边形内角, deg), 与RL分支/仿真reset一致
constexpr float kLegHomeDeg = 120.f;
// ST3215五边形内角工作范围(deg)
constexpr float kLegMinDeg = 90.f;
constexpr float kLegMaxDeg = 150.f;
// 轮半径(m)与轮速换算: kfSpeed为轮轴dps(3508直驱, ratio符号由motor_monitor标定)
constexpr float kWheelRadius = 0.028f;
constexpr float kWheelDpsToMps = kWheelRadius * 0.0174532925f;
}  // namespace

MiniWheelLegged::MiniWheelLegged(Motor* wheel_l, Motor* wheel_r,
                                 servo* leg_l_front, servo* leg_l_back,
                                 servo* leg_r_front, servo* leg_r_back,
                                 IMU* imu)
    : wheel_l_(wheel_l),
      wheel_r_(wheel_r),
      leg_l_front_(leg_l_front),
      leg_l_back_(leg_l_back),
      leg_r_front_(leg_r_front),
      leg_r_back_(leg_r_back),
      imu_(imu) {}

void MiniWheelLegged::Init() {
  InitServoOffsets();

  // 4个ST3215舵机: 运行模式=0(位置伺服), 扭矩开(addr 40=1)
  servo* all[4] = {leg_l_front_, leg_l_back_, leg_r_front_, leg_r_back_};
  for (uint8_t i = 0; i < 4; i++) {
    WriteServoRegister(all[i]->id_, 33, 0, 1);  // 运行模式: 位置伺服
    WriteServoRegister(all[i]->id_, 40, 1, 1);  // 扭矩开关: 开
    all[i]->target_angle_deg_ = kLegHomeDeg;    // 初始姿态
  }
  allMotorsOn();
}

void MiniWheelLegged::Handle(uint32_t tick_ms) {
  // 双轮均连接且仍处于POWEROFF时自动使能: Init()可能先于电机首个反馈帧执行,
  // 此时allMotorsOn()会因mode==INIT被跳过, 此处兜底重试(含断连重连后重新使能)
  if (wheel_l_->mode_ == Motor::POWEROFF &&
      wheel_r_->mode_ == Motor::POWEROFF && wheel_l_->connect_.check() &&
      wheel_r_->connect_.check()) {
    allMotorsOn();
  }

  // 跳跃暂关闭, 只做平衡控制
  // UpdateJump(tick_ms);
  UpdateLegFeedback();

  if (tick_ms % 5 == 0) {
    UpdateAngleLoop();
    UpdateLegHeightLoop();
  }
  if (tick_ms % 20 == 0) {
    UpdateSpeedLoop();
  }
  // 1ms周期环, 每次Handle调用都跑
  UpdateAngularVelocityLoop();

  ApplyLegTargets();
}

void MiniWheelLegged::JumpStart() {
  // 跳跃暂关闭, 只做平衡控制; 恢复时取消下面注释
  // if (jump_phase_ == JumpPhase::kNone) {
  //   jump_phase_ = JumpPhase::kBurst;
  //   jump_phase_start_ms_ = HAL_GetTick();
  //   pid_pitch_kp_backup_ = pid_pitch.kp_;
  //   pid_speed_kp_backup_ = pid_speed.kp_;
  //   pid_pitch.kp_ *= 0.5f;
  //   pid_speed.kp_ *= 0.5f;
  // }
}

void MiniWheelLegged::UpdateAngularVelocityLoop() {
  // 负反馈: target=0(含角度环扰动) vs 实际俯仰角速度
  wy_fdb_ = imu_->wyWorld();
  torque_output_ = pid_wz.calc(wz_disturbance_, wy_fdb_);
  if (debugmode) {
    wheel_l_->targetTorque() = torque_output_;
    wheel_r_->targetTorque() = torque_output_;
  }
}

void MiniWheelLegged::UpdateAngleLoop() {
  // 负反馈: target=机械零点(0deg) vs 实际俯仰角, 输出作为角速度环的目标扰动
  pitch_fdb_ = imu_->pitch();
  wz_disturbance_ = pid_pitch.calc(0.f, pitch_fdb_);
}

void MiniWheelLegged::UpdateSpeedLoop() {
  // 补偿型(正反馈): target=期望车速(m/s) vs 前进方向轮速反馈(m/s),
  // 输出直接叠加到腿摆角phi0(解耦, 不进角度环)
  wheel_l_speed_fdb_ = wheel_l_->kfSpeed();
  wheel_r_speed_fdb_ = wheel_r_->kfSpeed();
  const float fwd_dps = 0.5f * (wheel_l_speed_fdb_ + wheel_r_speed_fdb_);
  speed_fdb_ = fwd_dps * kWheelDpsToMps;
  float out = pid_speed.calc(target_velocity, speed_fdb_);
  phi0_offset_ = math::limitAbs(out, math::deg2rad(phi0_limit_deg));
}

void MiniWheelLegged::UpdateLegHeightLoop() {
  // 增量式PD: target=机械零点(0deg) vs 实际横滚角, 输出为左右腿长差分
  roll_fdb_ = imu_->roll();
  L0_diff_ += pid_roll.calc(0.f, roll_fdb_);
  L0_diff_ = math::limitAbs(L0_diff_, L0_diff_limit);
}

void MiniWheelLegged::UpdateJump(uint32_t tick_ms) {
  if (jump_phase_ == JumpPhase::kNone) {
    return;
  }
  uint32_t elapsed = tick_ms - jump_phase_start_ms_;
  switch (jump_phase_) {
    case JumpPhase::kBurst:
      if (elapsed >= jump_burst_ms) {
        jump_phase_ = JumpPhase::kAirPrep;
        jump_phase_start_ms_ = tick_ms;
      }
      break;
    case JumpPhase::kAirPrep:
      if (elapsed >= jump_air_prep_ms) {
        jump_phase_ = JumpPhase::kLanding;
        jump_phase_start_ms_ = tick_ms;
      }
      break;
    case JumpPhase::kLanding:
      if (elapsed >= jump_landing_ms) {
        jump_phase_ = JumpPhase::kNone;
        pid_pitch.kp_ = pid_pitch_kp_backup_;
        pid_speed.kp_ = pid_speed_kp_backup_;
      }
      break;
    default:
      break;
  }
}

void MiniWheelLegged::ApplyLegTargets() {
  // 跳跃暂关闭, 固定站立腿长, 只由速度环/roll环给出phi0/L0差分
  LegVirtualState state_l{L0_nominal + 0.5f * L0_diff_, phi0_offset_};
  LegVirtualState state_r{L0_nominal - 0.5f * L0_diff_, phi0_offset_};
  LegJointAngle joint_l, joint_r;

  // 内角与运动学角换算(左右腿相同): 前=90+theta_front, 后=90-theta_back;
  // 限幅到ST3215工作范围[90,150]deg后下发; 逆解失败则保持原目标
  if (LegInverseKinematics(state_l, leg_geo, &joint_l)) {
    leg_l_front_->target_angle_deg_ =
        math::limit(kLegMinDeg + math::rad2deg(joint_l.theta_front),
                    kLegMinDeg, kLegMaxDeg);
    leg_l_back_->target_angle_deg_ =
        math::limit(kLegMinDeg - math::rad2deg(joint_l.theta_back),
                    kLegMinDeg, kLegMaxDeg);
  }
  if (LegInverseKinematics(state_r, leg_geo, &joint_r)) {
    leg_r_front_->target_angle_deg_ =
        math::limit(kLegMinDeg + math::rad2deg(joint_r.theta_front),
                    kLegMinDeg, kLegMaxDeg);
    leg_r_back_->target_angle_deg_ =
        math::limit(kLegMinDeg - math::rad2deg(joint_r.theta_back),
                    kLegMinDeg, kLegMaxDeg);
  }
}

void MiniWheelLegged::UpdateLegFeedback() {
  // status_.angle是已标定的五边形内角(deg), 换成运动学theta(rad):
  // theta_front = inner_front - 90, theta_back = -(inner_back - 90)
  LegJointAngle joint_l{math::deg2rad(leg_l_front_->status_.angle - kLegMinDeg),
                        -math::deg2rad(leg_l_back_->status_.angle - kLegMinDeg)};
  LegJointAngle joint_r{math::deg2rad(leg_r_front_->status_.angle - kLegMinDeg),
                        -math::deg2rad(leg_r_back_->status_.angle - kLegMinDeg)};
  LegForwardKinematics(joint_l, leg_geo, &leg_l_state_fdb_);
  LegForwardKinematics(joint_r, leg_geo, &leg_r_state_fdb_);
}
