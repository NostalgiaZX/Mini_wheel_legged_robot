/**
******************************************************************************
* @file    incline.cpp/h
* @brief   Inclined Balanced chassis. 倾斜平衡底盘
* @author  Yuchen Jiang
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#include "incline.h"
#include "incline_math.h"
#include "app/wheel_legged_chassis.h"
#include "base/common/math.h"

#include <cmath>

void Incline::init() {
   reset();
   barrel_chassis_error_ = 0.f;
}

void Incline::reset() {
  target_incline_angle_ = 0.f;
  barrel_chassis_error_ = 0.f;
}

// ============================================================================
// 倾斜参数设置
// ============================================================================

void Incline::SetInclineAngle(float target_incline_angle) {
  target_incline_angle_ = math::limitAbs(target_incline_angle, kMaxInclineAngle);
}

void Incline::AddInclineAngle(float delta_incline_angle) {
  SetInclineAngle(target_incline_angle_ + delta_incline_angle);
}

float Incline::GetTargetInclineAngle() {
  return target_incline_angle_;
}

void Incline::SetBarrelChassisError(float barrel_chassis_error){
  barrel_chassis_error_ = barrel_chassis_error;
}

void Incline::AddBarrelChassisError(float delta_barrel_chassis_error) {
  barrel_chassis_error_ += delta_barrel_chassis_error;
}

// ============================================================================
// 状态机
// ============================================================================

void Incline::fsm(WheelLeggedChassis& chassis) {
  if (chassis.chassis_mode_ != WheelLeggedChassis::ChassisMode::INCLINE) {
    reset();
    return;
  }
}

// ============================================================================
// 参考状态生成
// ============================================================================

void Incline::reference(WheelLeggedChassis& chassis){
  chassis.ReferenceLocomotion();  // 基线

  auto att = incline_math::CalcInclineAttitude(target_incline_angle_, barrel_chassis_error_);

  chassis.x_d_.theta_b += att.pitch_rad;
  chassis.l_d_.psi += att.roll_rad;

  chassis.x_d_.theta_ll = incline_math::MapLegAngle(
      chassis.x_d_.theta_ll, chassis.l_.l_l, att.pitch_rad, kZCom);
  chassis.x_d_.theta_lr = incline_math::MapLegAngle(
      chassis.x_d_.theta_lr, chassis.l_.l_r, att.pitch_rad, kZCom);
}

// ============================================================================
// 腿长参考
// ============================================================================

float Incline::reference_leg_length(float base_length) const {
  return base_length;
}

// ============================================================================
// 控制器
// ============================================================================

void Incline::controller(WheelLeggedChassis& chassis) {
  chassis.LocomotionController();
  chassis.SupportForce(WheelLeggedChassis::SupportForceMode::NORMAL);
}
