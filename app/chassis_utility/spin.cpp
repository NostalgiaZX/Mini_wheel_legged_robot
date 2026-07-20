/**
******************************************************************************
* @file    spin.cpp/h
* @brief   Balanced chassis. 平衡底盘
* @author  Tianzhe Yang
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#include "spin.h"

#include <cmath>

#include "app/wheel_legged_chassis.h"
#include "base/common/math.h"

Spin::Spin() : mode_(SpinMode::OFF), param_{0.f, 0.f, 0.f, 0.f} {}

void Spin::init() { reset(); }

void Spin::reset() {
  mode_ = SpinMode::OFF;
  param_ = {0.f, 0.f, 0.f, 0.f};
  // fort_ = FortressDetector{};
}

void Spin::set_mode(SpinMode mode) {
  // ON_FORTRESS 锁定：堡垒模式下不允许切换到其他非 OFF 模式
  if (mode_ == SpinMode::ON_FORTRESS && mode != SpinMode::OFF) {
    return;
  }
  mode_ = mode;
}

void Spin::set_param(const SpinParam& param) { param_ = param; }

void Spin::set_param(float w, float v, float v_angle, float delta_angle) {
  param_ = {w, v, v_angle, delta_angle};
}

// ============================================================================
// 堡垒地形检测（从 WheelLeggedChassis::IsOnFortress 迁移）
// ============================================================================

bool Spin::detect_fortress(float l_l, float l_r) {
  // 10ms 降采样：每 SUBSAMPLE_INTERVAL 次调用才执行一次滑窗更新与判断
  fort_.subsample_counter++;
  if (fort_.subsample_counter < FortressDetector::SUBSAMPLE_INTERVAL) {
    return fort_.consecutive_count >= FortressDetector::CONSECUTIVE_THRESHOLD;
  }
  fort_.subsample_counter = 0;

  const float x[2] = {l_l, l_r};

  // 环形缓冲：写入当前样本
  fort_.buffer[0][fort_.index] = x[0];
  fort_.buffer[1][fort_.index] = x[1];
  fort_.index = (fort_.index + 1) % FortressDetector::WINDOW_SIZE;

  const bool filled = fort_.count >= FortressDetector::WINDOW_SIZE;
  if (!filled) {
    fort_.count++;
    return false;  // 窗口未填满，数据不足
  }

  // 窗口已满，逐通道两趟计算方差（N=50 数值稳定，无累积误差）
  bool triggered = true;
  for (int i = 0; i < 2; i++) {
    float mean = 0.f;
    for (int j = 0; j < FortressDetector::WINDOW_SIZE; j++) {
      mean += fort_.buffer[i][j];
    }
    mean /= FortressDetector::WINDOW_SIZE;

    float var = 0.f;
    for (int j = 0; j < FortressDetector::WINDOW_SIZE; j++) {
      const float d = fort_.buffer[i][j] - mean;
      var += d * d;
    }
    var /= FortressDetector::WINDOW_SIZE;
    fort_.var[i] = var;
    triggered = triggered && (var > fort_.threshold);
  }

  if (triggered) {
    fort_.consecutive_count++;
  } else {
    fort_.consecutive_count = 0;
  }

  fort_.result = fort_.consecutive_count >= FortressDetector::CONSECUTIVE_THRESHOLD;
  return fort_.result;
}

void Spin::reset_fortress_detection() {
  fort_.count = 0;
  fort_.consecutive_count = 0;
  fort_.result = false;
}

// ============================================================================
// 小陀螺子模式状态机
// ============================================================================

void Spin::fsm(WheelLeggedChassis& chassis) {
  // 只在小陀螺模式内做子模式转移
  if (chassis.chassis_mode_ != WheelLeggedChassis::ChassisMode::SPIN) {
    chassis.model_adapt_.k = 0.3f;  // 恢复默认值
    reset_fortress_detection();
    return;
  } else {
    chassis.model_adapt_.k = 0.f;
  }

  // 站上堡垒地形 -> 锁定 ON_FORTRESS 并保持
  //if (mode_ != SpinMode::ON_FORTRESS &&
  //    detect_fortress(chassis.l_.l_l, chassis.l_.l_r)) {
  //  mode_ = SpinMode::ON_FORTRESS;
  //}
}

// ============================================================================
// 小陀螺参考状态生成
// ============================================================================

void Spin::reference(WheelLeggedChassis& chassis) {
  chassis.ReferenceLocomotion();  // 基线

  // state space reference for spin
  chassis.x_d_.phi = chassis.x_.phi;

  float w_d = 0.f;  // rad/s
  float max_top_speed_use;
  float cap_voltage = chassis.cap_comm_->cap_voltage_;
  if (cap_voltage < 18.f) {
    max_top_speed_use = 15.f * 0.7f;
  } else if (chassis.referee_comm_->robot_status_.chassis_power_limit < 80) {
    max_top_speed_use = 15.f * 0.9f;
  } else {
    max_top_speed_use = 15.f;
  }

  switch (mode_) {
    case SpinMode::NORMAL:
      w_d = math::limitMax(max_top_speed_use * 0.7, chassis.x_.phi_dot + 5.f);
      break;
    case SpinMode::ON_FORTRESS:
      w_d = 0.5f * max_top_speed_use;
      break;
    case SpinMode::MANUAL:
      w_d = param_.w;
      break;
    case SpinMode::VARIABLE: {
      static bool accel_flag;
      if (fabsf(chassis.x_.phi_dot) < max_top_speed_use * 0.5f) {
        accel_flag = true;
      } else if (fabsf(chassis.x_.phi_dot) > max_top_speed_use * 0.9f) {
        accel_flag = false;
      }
      w_d = (accel_flag) ? max_top_speed_use * 1.0f : 0.f;
      break;
    }
    case SpinMode::INCLINE: {
      w_d = max_top_speed_use;
      float alpha = math::deg2rad(param_.delta_angle + 0.f);
      chassis.x_d_.theta_b = 5.f / 22.5f * sinf(alpha);
      break;
    }
    default:
      break;
  }

  if (mode_ == SpinMode::NORMAL) {
    float compensate = -110.f * 0.9;

    if (param_.v > 0.05f) {
      auto v = param_.v;
      chassis.x_d_.s_dot =
          math::limit(v * 0.7f *
                          cosf(math::deg2rad(param_.delta_angle + compensate)),
                      -1.2f, 1.2f);
      w_d = 0.9f * max_top_speed_use * 0.55f;
    }
  } else {
    float compensate = -110.f * w_d / max_top_speed_use;

    if (param_.v > 0.05f) {
      auto v = param_.v;
      if (mode_ == SpinMode::ON_FORTRESS) {
        v = math::limit(v, 0.f, 1.3f);
      }
      chassis.x_d_.s_dot =
          math::limit(v * 0.7f *
                          cosf(math::deg2rad(param_.delta_angle + compensate)),
                      -1.2f, 1.2f);
      w_d = w_d * 0.55f;
    }
  }

  chassis.x_d_.phi_dot =
      math::limit(w_d, chassis.x_.phi_dot - 3.f, chassis.x_.phi_dot + 3.f);
}

// ============================================================================
// 小陀螺控制器
// ============================================================================

void Spin::controller(WheelLeggedChassis& chassis) {
  // 小陀螺目前复用整车 LQR，集中于此便于后续挂载陀螺专属增益 / 力矩补偿
  chassis.LocomotionController();
  chassis.SupportForce(WheelLeggedChassis::SupportForceMode::NORMAL);
}

// ============================================================================
// 腿长参考
// ============================================================================

float Spin::reference_leg_length(float base_length) const {
  float l = base_length;
  if (mode_ == SpinMode::ON_FORTRESS) {
    l = 0.24f;
  }
  return l;
}
