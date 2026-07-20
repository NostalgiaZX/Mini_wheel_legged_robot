/**
******************************************************************************
* @file    edge.cpp/h
* @brief   Edge detect and handle for balance chassis. 平衡底盘挡边检测与处理
* @author  Airman
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#include "edge.h"
#include "main.h"

#include "app/wheel_legged_chassis.h"
#include "base/common/math.h"

Edge::Edge()
    : left_state_(EdgeState::OFF),
     right_state_(EdgeState::OFF){
  left_wheel_speed_.fill(0.f);
  right_wheel_speed_.fill(0.f);
}

void Edge::init() { reset(); }

void Edge::reset() {
  left_state_ = EdgeState::OFF;
  right_state_ = EdgeState::OFF;
  left_wheel_speed_.fill(0.f);
  right_wheel_speed_.fill(0.f);
  wheel_speed_index_ = 0;
  detect_enabled_ = false;
  left_handling_start_tick_ = 0;
  right_handling_start_tick_ = 0;
}

void Edge::detect_on() {
  left_wheel_speed_.fill(0.f);
  right_wheel_speed_.fill(0.f);
  wheel_speed_index_ = 0;
  detect_enabled_ = true;
  left_state_ = EdgeState::DETECTING;
  right_state_ = EdgeState::DETECTING;
}

void Edge::detect_off() { reset(); }

EdgeState Edge::get_state() const {
  if (left_state_ == EdgeState::HANDLING ||
      right_state_ == EdgeState::HANDLING) {
    return EdgeState::HANDLING;
  }
  if (left_state_ == EdgeState::COOLDOWN ||
      right_state_ == EdgeState::COOLDOWN) {
    return EdgeState::COOLDOWN;
  } if (left_state_ == EdgeState::DETECTING ||
        right_state_ == EdgeState::DETECTING) {
    return EdgeState::DETECTING;
  }
  return EdgeState::OFF;
}

bool Edge::left_hit_edge(WheelLeggedChassis& chassis) {
  uint16_t last = (wheel_speed_index_ + 20 - param_.detect_time) % 20;
  float current = left_wheel_speed_[wheel_speed_index_];
  float previous = left_wheel_speed_[last];
  float drop = current - previous;
  bool impact_z = fabs(chassis.body_imu_->azWorld()) > 4.f;          // 正对
  bool impact_x = fabs(chassis.body_imu_->wxWorld()) > 25.f;         // 斜对
  return (drop > param_.speed_decrease_threshold) &&
         (current < param_.speed_min_threshold) && (impact_z || impact_x);
}

bool Edge::right_hit_edge(WheelLeggedChassis& chassis) {
  uint16_t last = (wheel_speed_index_ + 20 - param_.detect_time) % 20;
  float current = right_wheel_speed_[wheel_speed_index_];
  float previous = right_wheel_speed_[last];
  float drop = current - previous;
  bool impact_z = fabs(chassis.body_imu_->azWorld()) > 4.f;          // 正对
  bool impact_x = fabs(chassis.body_imu_->wxWorld()) > 25.f;         // 斜对
  return (drop > param_.speed_decrease_threshold) &&
         (current < param_.speed_min_threshold) && (impact_z || impact_x);
}

void Edge::fsm(WheelLeggedChassis& chassis) {
  if (!detect_enabled_) return;

  auto mode = chassis.GetChassisState();
  if (mode != WheelLeggedChassis::ChassisMode::STEP_50) {
    detect_off();
    return;
  }

  // 读取轮速，写入环形缓冲区
  left_wheel_speed_[wheel_speed_index_] =
      chassis.wheel_l_->control_data_.fdb_speed;
  right_wheel_speed_[wheel_speed_index_] =
      chassis.wheel_r_->control_data_.fdb_speed;

  // 检测挡边撞击
  bool l_hit = left_hit_edge(chassis);
  bool r_hit = right_hit_edge(chassis);

  wheel_speed_index_ = (wheel_speed_index_ + 1) % 20;

  // 每腿状态转换，使用 HAL_GetTick 计时
  uint32_t now = HAL_GetTick();
  if (l_hit && left_state_ == EdgeState::DETECTING) {
    left_state_ = EdgeState::HANDLING;
    left_handling_start_tick_ = now;
  }
  if (r_hit && right_state_ == EdgeState::DETECTING) {
    right_state_ = EdgeState::HANDLING;
    right_handling_start_tick_ = now;
  }

  if (left_state_ == EdgeState::HANDLING &&
    now - left_handling_start_tick_ > param_.leg_compensate_time) {
    left_state_ = EdgeState::COOLDOWN;
    left_cooldown_start_tick_ = HAL_GetTick();
  }
  if (right_state_ == EdgeState::HANDLING &&
      now - right_handling_start_tick_ > param_.leg_compensate_time) {
    right_state_ = EdgeState::COOLDOWN;
    right_cooldown_start_tick_ = HAL_GetTick();
  }

  // COOLDOWN 超时 → 回到 DETECTING 继续监控
  if (left_state_ == EdgeState::COOLDOWN &&
      now - left_cooldown_start_tick_ > param_.cooldown_time) {
    left_state_ = EdgeState::DOWNCOOL;
    left_downcool_start_tick_ = HAL_GetTick();
  }
  if (right_state_ == EdgeState::COOLDOWN &&
      now - right_cooldown_start_tick_ > param_.cooldown_time) {
    right_state_ = EdgeState::DOWNCOOL;
    right_downcool_start_tick_ = HAL_GetTick();
  }

  // DOWNCOOL 超时 → 回到 DETECTING 继续监控
  if (left_state_ == EdgeState::DOWNCOOL &&
    now - left_downcool_start_tick_ > param_.downcool_time) {
    left_state_ = EdgeState::DETECTING;
  }
  if (right_state_ == EdgeState::DOWNCOOL &&
      now - right_downcool_start_tick_ > param_.downcool_time) {
    right_state_ = EdgeState::DETECTING;
  }
}

void Edge::reference(WheelLeggedChassis& chassis) {
  chassis.ReferenceLocomotion();  // 基线

  // 挡边模式下车身前倾 5°，减少磕前导轮可能
  chassis.x_d_.theta_b = math::deg2rad(5.f);
  if (left_state_ == EdgeState::COOLDOWN || right_state_ == EdgeState::COOLDOWN) {
    chassis.x_d_.s_dot = 0.f;
  }
}

float Edge::reference_leg_length(float base_length) const {
  float l = base_length;
  if (detect_enabled_) {
    l = 0.20f;
  }
  return l;
}

// ============================================================================
// 挡边控制器
// ============================================================================

void Edge::controller(WheelLeggedChassis& chassis) {
  chassis.LocomotionController();
  chassis.SupportForce(WheelLeggedChassis::SupportForceMode::NORMAL);

  compensate_leg_force(chassis);
}

// ============================================================================
// 挡边收腿力补偿
// ============================================================================

void Edge::compensate_leg_force(WheelLeggedChassis& chassis) {
  // HANDLING 状态下叠加收腿力（-200N，50ms 窗口）
  if (left_state_ == EdgeState::HANDLING) {
    chassis.F_v_l_ -= param_.leg_force_compensate;
  }
  if (right_state_ == EdgeState::HANDLING) {
    chassis.F_v_r_ -= param_.leg_force_compensate;
  }
}
