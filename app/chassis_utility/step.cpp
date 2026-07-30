/**
******************************************************************************
* @file    step.cpp/h
* @brief   Step climb control for balance chassis. 平衡底盘磕台阶控制
* @author  Airman
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#include "step.h"

#include "app/motor_monitor.h"
#include "app/wheel_legged_chassis.h"
#include "base/common/math.h"

Step::Step()
    : left_state_(StepState::OFF),
      right_state_(StepState::OFF) {}

void Step::init() { reset(); }

void Step::reset() {
  left_state_ = StepState::OFF;
  right_state_ = StepState::OFF;
  left_ready_start_tick_ = 0;
  right_ready_start_tick_ = 0;
  left_angle_start_tick_ = 0;
  right_angle_start_tick_ = 0;
  left_length_start_tick_ = 0;
  right_length_start_tick_ = 0;
  left_recover_start_tick_ = 0;
  right_recover_start_tick_ = 0;
  left_length_ok_ = false;
  right_length_ok_ = false;
  left_recover_ok_ = false;
  right_recover_ok_ = false;
}

void Step::start() {
  left_state_ = StepState::TURN_FRONT;
  right_state_ = StepState::TURN_FRONT;
  left_ready_start_tick_ = HAL_GetTick();
  right_ready_start_tick_ = HAL_GetTick();
  left_length_ok_ = false;
  right_length_ok_ = false;
  left_recover_ok_ = false;
  right_recover_ok_ = false;
}

void Step::stop() { reset(); }

StepState Step::get_state() const {
  // 聚合状态：任一腿在步行动作中则返回对应状态（优先级：ANGLE > LENGTH > RECOVER > DETECTING > OFF）
  if (left_state_ == StepState::TURN_FRONT || right_state_ == StepState::TURN_FRONT)
    return StepState::TURN_FRONT;
  if (left_state_ == StepState::ANGLE || right_state_ == StepState::ANGLE)
    return StepState::ANGLE;
  if (left_state_ == StepState::LENGTH || right_state_ == StepState::LENGTH)
    return StepState::LENGTH;
  if (left_state_ == StepState::RECOVER || right_state_ == StepState::RECOVER)
    return StepState::RECOVER;
  if (left_state_ == StepState::DETECTING || right_state_ == StepState::DETECTING)
    return StepState::DETECTING;
  return StepState::OFF;
}

bool Step::is_leg_in_step_action(const bool is_left) const {
  const StepState s = is_left ? left_state_ : right_state_;
  return s == StepState::ANGLE || s == StepState::LENGTH;
}

bool Step::detect_step_left(const WheelLeggedChassis& chassis) const {
  // 单车腿角度超出阈值
  bool leg_angle_over = fabs(chassis.x_.theta_ll) > math::deg2rad(param_.leg_angle_threshold);
  // 或车身俯仰角全局触发（同时触发双腿）
  bool body_pitch_over = false; //fabs(chassis.x_.theta_b) > math::deg2rad(param_.body_pitch_threshold);
  return leg_angle_over || body_pitch_over;
}

bool Step::detect_step_right(const WheelLeggedChassis& chassis) const {
  bool leg_angle_over = fabs(chassis.x_.theta_lr) > math::deg2rad(param_.leg_angle_threshold);
  bool body_pitch_over = false; //fabs(chassis.x_.theta_b) > math::deg2rad(param_.body_pitch_threshold);
  return leg_angle_over || body_pitch_over;
}

// ============================================================================
// 状态机：左右腿独立检测与状态迁移
// ============================================================================

void Step::fsm(WheelLeggedChassis& chassis) {
  // 仅在 STEP 模式下运行
  if (left_state_ == StepState::OFF && right_state_ == StepState::OFF) return;

  auto mode = chassis.GetChassisState();
  if (mode != WheelLeggedChassis::ChassisMode::STEP) {
    stop();
    return;
  }

  const uint32_t now = HAL_GetTick();

  // ---- 左腿 FSM ----------------------------------------------------------
  if (left_state_ == StepState::TURN_FRONT) {
    if (fabs(math::degNormalize180(GMY.motor_data_.angle)) < 30.f) {
      left_state_ = StepState::DETECTING;
      left_ready_start_tick_ = now;
    }
  } else if (left_state_ == StepState::DETECTING) {
    if (detect_step_left(chassis)) {
      if (now - left_ready_start_tick_ >= param_.ready_time) {
        left_state_ = StepState::ANGLE;
        left_angle_start_tick_ = now;
      }
    }
  } else if (left_state_ == StepState::ANGLE) {
    if (now - left_angle_start_tick_ > param_.angle_time) {
      left_state_ = StepState::LENGTH;
      left_length_start_tick_ = now;
    }
  } else if (left_state_ == StepState::LENGTH) {
    if (now - left_length_start_tick_ > param_.length_time) {
      left_state_ = StepState::RECOVER;
      left_recover_start_tick_ = now;
    }
  } else if (left_state_ == StepState::RECOVER) {
    if (fabs(chassis.x_.theta_ll - math::deg2rad(param_.recover_target)) <
        math::deg2rad(param_.recover_angle_tolerance)) {
      left_recover_ok_ = true;
    } else if (now - left_recover_start_tick_ > param_.recover_timeout) {
      stop();
      chassis.SetChassisState(WheelLeggedChassis::ChassisMode::NORMAL);
    }
  }

  // ---- 右腿 FSM ----------------------------------------------------------
  if (right_state_ == StepState::TURN_FRONT) {
    if (fabs(math::degNormalize180(GMY.motor_data_.angle)) < 30.f) {
      right_state_ = StepState::DETECTING;
      right_ready_start_tick_ = now;
    }
  } else if (right_state_ == StepState::DETECTING) {
    if (detect_step_right(chassis)) {
      if (now - right_ready_start_tick_ >= param_.ready_time) {
        right_state_ = StepState::ANGLE;
        right_angle_start_tick_ = now;
      }
    }
  } else if (right_state_ == StepState::ANGLE) {
    if (now - right_angle_start_tick_ > param_.angle_time) {
      right_state_ = StepState::LENGTH;
      right_length_start_tick_ = now;
    }
  } else if (right_state_ == StepState::LENGTH) {
    if (now - right_length_start_tick_ > param_.length_time) {
      right_state_ = StepState::RECOVER;
      right_recover_start_tick_ = now;
    }
  } else if (right_state_ == StepState::RECOVER) {
    if (fabs(chassis.x_.theta_lr - math::deg2rad(param_.recover_target)) <
        math::deg2rad(param_.recover_angle_tolerance)) {
      right_recover_ok_ = true;
    } else if (now - right_recover_start_tick_ > param_.recover_timeout) {
      stop();
      chassis.SetChassisState(WheelLeggedChassis::ChassisMode::NORMAL);
    }
  }

  // 双腿均完成 RECOVER → 台阶序列结束，退回 NORMAL
  if (left_recover_ok_ && right_recover_ok_) {
    stop();
    chassis.SetChassisState(WheelLeggedChassis::ChassisMode::NORMAL);
  }
}

// ============================================================================
// 参考状态生成：按腿独立写 x_d_ 腿角字段
// ============================================================================

void Step::reference(WheelLeggedChassis& chassis) const {
  chassis.ReferenceLocomotion();  // 基线（平移+平衡）

  // 左腿角度目标
  if (left_state_ == StepState::ANGLE || left_state_ == StepState::LENGTH) {
    chassis.x_d_.theta_ll = math::deg2rad(param_.angle_target);
  } else if (left_state_ == StepState::RECOVER) {
    chassis.x_d_.theta_ll = math::deg2rad(param_.recover_target);
  }
  // DETECTING / OFF 沿用 ReferenceLocomotion 的 x_d_.theta_ll

  // 右腿角度目标（独立于左腿）
  if (right_state_ == StepState::ANGLE || right_state_ == StepState::LENGTH) {
    chassis.x_d_.theta_lr = math::deg2rad(param_.angle_target);
  } else if (right_state_ == StepState::RECOVER) {
    chassis.x_d_.theta_lr = math::deg2rad(param_.recover_target);
  }
}

// ============================================================================
// 腿长参考：按腿独立返回目标腿长
// ============================================================================

float Step::reference_leg_length(const WheelLeggedChassis& chassis, const bool is_left, const float base_length) const {
  const StepState s = is_left ? left_state_ : right_state_;
  switch (s) {
    case StepState::OFF:
      return base_length;
    case StepState::TURN_FRONT:
      return 0.13f;
    case StepState::DETECTING:
    case StepState::ANGLE:
      return param_.ready_leg_length;  // 0.338m 伸长预备
    case StepState::LENGTH:
    case StepState::RECOVER:
      return param_.lift_leg_length;  // 0.05m 提腿
    default:
      return base_length;
  }
}

// ============================================================================
// 控制器：委托标准 LocomotionController + SupportForce
// ============================================================================

void Step::controller(WheelLeggedChassis& chassis) {
  // LocomotionController 内部会查询 step_.is_leg_in_step_action() 构造分腿 LQR 蒙版
  chassis.LocomotionController();
  // SupportForce 内部会查询 step_.left_state()/right_state() 分腿计算支撑力
  chassis.SupportForce(WheelLeggedChassis::SupportForceMode::NORMAL);
}
