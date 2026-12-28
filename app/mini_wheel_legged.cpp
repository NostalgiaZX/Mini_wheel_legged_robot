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

namespace {
// 初始站立姿态(五边形内角, deg), 与RL分支/仿真reset一致
constexpr float kLegHomeDeg = 120.f;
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

  UpdateJump(tick_ms);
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
  if (jump_phase_ == JumpPhase::kNone) {
    jump_phase_ = JumpPhase::kBurst;
    jump_phase_start_ms_ = HAL_GetTick();
    pid_pitch_kp_backup_ = pid_pitch.kp_;
    pid_speed_kp_backup_ = pid_speed.kp_;
    pid_pitch.kp_ *= 0.5f;
    pid_speed.kp_ *= 0.5f;
  }
}

void MiniWheelLegged::UpdateAngularVelocityLoop() {
  // 负反馈: target=0(含角度环扰动) vs 实际俯仰角速度
  wy_fdb_ = imu_->wyWorld();
  torque_output_ = pid_wz.calc(wz_disturbance_, wy_fdb_);
  wheel_l_->targetTorque() = torque_output_;
  wheel_r_->targetTorque() = torque_output_;
}

void MiniWheelLegged::UpdateAngleLoop() {
  // 负反馈: target=机械零点(0deg) vs 实际俯仰角, 输出作为角速度环的目标扰动
  pitch_fdb_ = imu_->pitch();
  wz_disturbance_ = pid_pitch.calc(0.f, pitch_fdb_);
}

void MiniWheelLegged::UpdateSpeedLoop() {
  // 补偿型(正反馈): target=期望车速 vs 轮速反馈, 输出直接叠加到腿摆角phi0(解耦, 不进角度环)
  wheel_l_speed_fdb_ = wheel_l_->kfSpeed();
  wheel_r_speed_fdb_ = wheel_r_->kfSpeed();
  speed_fdb_ = 0.5f * (wheel_l_speed_fdb_ + wheel_r_speed_fdb_);
  float out = pid_speed.calc(target_velocity, speed_fdb_);
  phi0_offset_ = math::limitAbs(out, math::deg2rad(phi0_limit_deg));
}

void MiniWheelLegged::UpdateLegHeightLoop() {
  // 增量式PD: target=机械零点(0deg) vs 实际横滚角, 输出为左右腿长差分
  roll_fdb_ = imu_->roll();
  L0_diff_ += pid_roll.calc(0.f, roll_fdb_);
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
  float L0_base = L0_nominal;
  float phi0_base = phi0_offset_;

  if (jump_phase_ == JumpPhase::kBurst) {
    L0_base = L0_jump_extend;
  } else if (jump_phase_ == JumpPhase::kAirPrep) {
    L0_base = L0_jump_prep;
  }
  // kLanding阶段沿用L0_nominal, 由位置伺服的有限响应速度实现"缓慢收腿"缓冲

  LegVirtualState state_l{L0_base + 0.5f * L0_diff_, phi0_base};
  LegVirtualState state_r{L0_base - 0.5f * L0_diff_, phi0_base};
  LegJointAngle joint_l, joint_r;

  if (LegInverseKinematics(state_l, leg_geo, &joint_l)) {
    //leg_l_front_->target_angle_deg_ = math::rad2deg(joint_l.theta_front);
    //leg_l_back_->target_angle_deg_ = math::rad2deg(joint_l.theta_back);
  }
  if (LegInverseKinematics(state_r, leg_geo, &joint_r)) {
    //leg_r_front_->target_angle_deg_ = math::rad2deg(joint_r.theta_front);
    //leg_r_back_->target_angle_deg_ = math::rad2deg(joint_r.theta_back);
  }
}

void MiniWheelLegged::UpdateLegFeedback() {
  // 正解输入必须是五边形内角的真实角度(标定偏置后), 而非舵机自身原始反馈角度
  LegJointAngle joint_l{math::deg2rad(leg_l_front_->status_.angle),
                        math::deg2rad(leg_l_back_->status_.angle)};
  LegJointAngle joint_r{math::deg2rad(leg_r_front_->status_.angle),
                        math::deg2rad(leg_r_back_->status_.angle)};
  LegForwardKinematics(joint_l, leg_geo, &leg_l_state_fdb_);
  LegForwardKinematics(joint_r, leg_geo, &leg_r_state_fdb_);
}
