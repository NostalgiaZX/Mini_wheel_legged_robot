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
#include "incline_math.h"

#include "app/motor_monitor.h"
#include "app/wheel_legged_chassis.h"
#include "base/common/math.h"

Spin::Spin()
    : param_{0.f, 0.f, 0.f, 0.f},
      incline_protector_(kInclineWThreshold, kStopWThreshold)
    {}

void Spin::init() {
  reset();
}

void Spin::reset() {
  mode_ = SpinMode::OFF;
  target_mode_ = SpinMode::OFF;
  param_ = {0.f, 0.f, 0.f, 0.f};
  switch_start_tick_ = 0;
  oscillate_start_tick_ = HAL_GetTick();
  incline_protector_.SetState(false);
  target_incline_angle_ = 0.f;
  current_incline_angle_ = 0.f;
}

void Spin::start(SpinMode target_mode) {
  // // ON_FORTRESS 锁定：堡垒模式下不允许切换到其他非 OFF 模式
  // if (mode_ == SpinMode::ON_FORTRESS && mode != SpinMode::OFF) {
  //   return;
  // }
  if (target_mode != SpinMode::OFF && mode_ == SpinMode::OFF) {
    // 先切入 SWITCH_IN 模式，减速后再切入目标模式
    target_mode_ = target_mode;
    mode_ = SpinMode::SWITCH_IN;
    switch_start_tick_ = HAL_GetTick();
  } else if (target_mode == SpinMode::OFF) {
    // 先切入 SWITCH_OUT 模式，底盘回正后再切入 OFF 模式
    mode_ = SpinMode::SWITCH_OUT;
    switch_start_tick_ = HAL_GetTick();
  } else if (mode_ == SpinMode::SWITCH_IN) {
    // 已经在 SWITCH_IN 模式则直接返回
    return;
  } else {
    // 已经开始陀螺则直接切入目标模式
    mode_ = target_mode;
  }
}

void Spin::stop() {
  if (mode_ == SpinMode::OFF) {
    reset();
    return;
  }
  if (mode_ == SpinMode::SWITCH_OUT) return;
  if (mode_ == SpinMode::SWITCH_IN) {
    mode_ = SpinMode::OFF;
    return;
  }
  mode_ = SpinMode::SWITCH_OUT;
  switch_start_tick_ = HAL_GetTick();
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
  // 不在 SPIN 模式则清理（从外部被切走，如 JumpFSM 自动切 CRAWL）
  if (chassis.chassis_mode_ != WheelLeggedChassis::ChassisMode::SPIN) {
    chassis.model_adapt_.k = 0.3f;  // 恢复默认值
    reset();
    reset_fortress_detection();
    // reset_fortress_detection();
    // chassis.leg_length_controller_.kp_ = 1.2e3;
    // chassis.leg_length_controller_.kd_ = 1.5e5;
    // chassis.roll_position_controller_.kp_ = 40.f;
    return;
  } else {
    chassis.model_adapt_.k = 0.f;
  }

  // === SWITCH_IN 缓冲：减速后再切入目标模式 ===
  if (mode_ == SpinMode::SWITCH_IN) {
    if (HAL_GetTick() - switch_start_tick_ > kSwitchInTimeout || fabs(chassis.x_.s_dot) < 1.f) {
      mode_ = target_mode_;
      if (target_mode_ == SpinMode::OSCILLATE) {
        oscillate_start_tick_ = HAL_GetTick();
      }
    }
    return;  // 缓冲期间不做子模式转移
  }

  // === SWITCH_OUT 缓冲：回正底盘后切出 SPIN ===
  if (mode_ == SpinMode::SWITCH_OUT) {
    float chassis_gimbal_angle = math::degNormalize180(GMY.motor_data_.angle);
    if (chassis_gimbal_angle > - 90.f && chassis_gimbal_angle < 20.f && fabs(chassis.x_.phi_dot) < math::deg2rad(100.f) ||
        HAL_GetTick() - switch_start_tick_ > kSwitchOutTimeout) {
      // 回正完成（或超时），切出 SPIN
      mode_ = SpinMode::OFF;
      reset();
      chassis.SetChassisState(WheelLeggedChassis::ChassisMode::NORMAL);
    }
    return;  // 缓冲期间不做子模式转移
  }

  // === 自动倾斜陀螺：云台压低→NORMAL 自动切入 AUTO_INCLINE ===
  if (mode_ == SpinMode::NORMAL) {
    float gimbal_pitch = GMP.control_data_.target_angle;
    if (gimbal_pitch > kAutoInclineTriggerPitch) {
      mode_ = SpinMode::AUTO_INCLINE;
    }
  } else if (mode_ == SpinMode::AUTO_INCLINE) {
    float gimbal_pitch = GMP.control_data_.target_angle;
    if (gimbal_pitch < kAutoInclineReleasePitch) {
      mode_ = SpinMode::NORMAL;  // 切回 NORMAL，倾角由统一缓变自动归零
    }
  }

  // 离开倾斜子模式时复位保护器（target 由各模式 reference 自行清零）
  if (mode_ != SpinMode::INCLINE && mode_ != SpinMode::OSCILLATE
      && mode_ != SpinMode::AUTO_INCLINE) {
    incline_protector_.SetState(false);
  }

  // 倾斜/震荡陀螺子模式跳过堡垒检测（倾斜时检测无意义）
  if (mode_ == SpinMode::INCLINE || mode_ == SpinMode::OSCILLATE
      || mode_ == SpinMode::AUTO_INCLINE) {
    return;
  }

  // 站上堡垒地形 -> 锁定 ON_FORTRESS 并保持
  // if (mode_ != SpinMode::ON_FORTRESS &&
  //     detect_fortress(chassis.l_.l_l, chassis.l_.l_r)) {
  //   mode_ = SpinMode::ON_FORTRESS;
  //   // 特调腿部控制 pid
  //   chassis.leg_length_controller_.kp_ = 0.8e3;
  //   chassis.leg_length_controller_.kd_ = 1.3e4;
  // }
}

// ============================================================================
// 小陀螺参考状态生成
// ============================================================================

void Spin::reference(WheelLeggedChassis& chassis) {
  chassis.ReferenceLocomotion();  // 基线
  // state space reference for spin
  if (mode_ == SpinMode::SWITCH_IN) {
    chassis.x_d_.s_dot = 0.f;
  } else if (mode_ == SpinMode::SWITCH_OUT) {
    float chassis_gimbal_angle_rad = math::deg2rad(math::degNormalize180(GMY.motor_data_.angle));
    chassis.x_d_.phi = chassis.x_.phi + math::limit(chassis_gimbal_angle_rad, - 1.5f, 1.5f);
    chassis.x_d_.phi_dot = 0.f;
    target_incline_angle_ = 0.f;
  } else {
    // phi
    chassis.x_d_.phi = chassis.x_.phi;

    // phi_dot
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
        w_d = 0.9f * max_top_speed_use;
        target_incline_angle_ = 0.f;
        break;
      case SpinMode::ON_FORTRESS:
        w_d = 0.5f * max_top_speed_use;
        target_incline_angle_ = 0.f;
        break;
      case SpinMode::MANUAL:
        w_d = param_.w;
        target_incline_angle_ = 0.f;
        break;
      case SpinMode::VARIABLE: {
        static bool accel_flag;
        if (fabsf(chassis.x_.phi_dot) < max_top_speed_use * 0.55f) {
          accel_flag = true;
        } else if (fabsf(chassis.x_.phi_dot) > max_top_speed_use * 0.8f) {
          accel_flag = false;
        }
        w_d = (accel_flag) ? max_top_speed_use * 1.0f : 0.f;
        break;
      }
      case SpinMode::INCLINE: {
        w_d = max_top_speed_use * kInclineOmegaGain;
        if (incline_protector_.isTriggered(chassis.x_.phi_dot)) {
          target_incline_angle_ = kInclineAngle;
        } else {
          target_incline_angle_ = 0.f;
        }
        break;
      }
      case SpinMode::AUTO_INCLINE: {
        w_d = max_top_speed_use * (1 - (1 - kInclineOmegaGain) * target_incline_angle_ / kInclineAngle);
        if (incline_protector_.isTriggered(chassis.x_.phi_dot)) {
          float gimbal_pitch = GMP.control_data_.target_angle;
          target_incline_angle_ = math::limit(
            gimbal_pitch - kAutoInclineTriggerPitch - 3.f,
              0.f, kInclineAngle);
        } else {
          target_incline_angle_ = 0.f;
        }
        break;
      }
      case SpinMode::OSCILLATE: {
        w_d = max_top_speed_use * (1 - (1 - kInclineOmegaGain) * fabs(target_incline_angle_) / kInclineAngle);
        if (incline_protector_.isTriggered(chassis.x_.phi_dot)) {
          const float t = static_cast<float>(HAL_GetTick() - oscillate_start_tick_) * 1e-3f;
          const float omega = 2.f * PI / kOscillatePeriod;
          target_incline_angle_ = sinf(omega * t) * kOscillateAmplitude;
          current_incline_angle_ = target_incline_angle_;  // 直接写入，不缓变
        } else {
          target_incline_angle_ = 0.f;
          current_incline_angle_ = 0.f;
        }
        break;
      }
      default:
        target_incline_angle_ = 0.f;
        break;
    }

    // s_dot
    float compensate = 0.f;
    compensate = -110.f * w_d / max_top_speed_use;

    if (param_.v > 0.05f) {
      auto v = param_.v;
      if (mode_ == SpinMode::ON_FORTRESS) {
        v = math::limit(v, 0.f, 1.3f);
      }
      chassis.x_d_.s_dot =
          math::limit(v * 0.7f *
                          cosf(math::deg2rad(param_.delta_angle + compensate + param_.v_angle)),
                      -1.2f, 1.2f);
      if (mode_ == SpinMode::AUTO_INCLINE || mode_ == SpinMode::INCLINE) {
        w_d = w_d * 1.0f;
      } else {
        w_d = w_d * 0.55f;
      }
    }

    chassis.x_d_.phi_dot =
        math::limit(w_d, chassis.x_.phi_dot - 2.f, chassis.x_.phi_dot + 2.f);
  }

  // 统一倾角缓变 + 应用（所有路径都运行）
  if (mode_ != SpinMode::SWITCH_IN) {
    static constexpr float DT = 1e-3f;
    if (current_incline_angle_ < target_incline_angle_) {
      current_incline_angle_ = math::limitMax(
          current_incline_angle_ + kInclineRampRate * DT, target_incline_angle_);
    } else if (current_incline_angle_ > target_incline_angle_) {
      current_incline_angle_ = math::limitMin(
          current_incline_angle_ - kInclineRampRate * DT, target_incline_angle_);
    }
    if (fabs(current_incline_angle_) > 0.5f) {
      auto att = incline_math::CalcInclineAttitude(current_incline_angle_, param_.delta_angle);
      chassis.x_d_.theta_b += att.pitch_rad;
      chassis.l_d_.psi += att.roll_rad;
      chassis.x_d_.theta_ll = incline_math::MapLegAngle(
          chassis.x_d_.theta_ll, chassis.l_.l_l, att.pitch_rad, incline_math::kDefaultZCom);
      chassis.x_d_.theta_lr = incline_math::MapLegAngle(
          chassis.x_d_.theta_lr, chassis.l_.l_r, att.pitch_rad, incline_math::kDefaultZCom);
      if (mode_ == SpinMode::INCLINE) {
        float compensate = 20.f;
        float comp_value = 0.20f * kInclineOmegaGain * current_incline_angle_;
        chassis.x_d_.s_dot = math::limit(comp_value * cosf(math::deg2rad(param_.delta_angle + compensate)),
              -1.5f, 1.5f);
      } else if (mode_ == SpinMode::AUTO_INCLINE) {
        float compensate = 20.f * (target_incline_angle_/kInclineAngle);
        float comp_value = 0.35f * (1 - (1 - kInclineOmegaGain) * target_incline_angle_ / kInclineAngle) * (target_incline_angle_/kInclineAngle) * current_incline_angle_;
        chassis.x_d_.s_dot = math::limit(comp_value * cosf(math::deg2rad(param_.delta_angle + compensate)),
              -1.5f, 1.5f);
      } else if (mode_ == SpinMode::OSCILLATE) {
        float compensate = 20.f * (fabs(target_incline_angle_)/kInclineAngle);
        float comp_value = 0.35f * (1 - (1 - kInclineOmegaGain) * fabs(target_incline_angle_) / kInclineAngle) * (fabs(target_incline_angle_)/kInclineAngle) * current_incline_angle_;
        chassis.x_d_.s_dot = math::limit(comp_value * cosf(math::deg2rad(param_.delta_angle + compensate)),
              -1.5f, 1.5f);

      }
    }
  }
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
  switch (mode_) {
    case SpinMode::AUTO_INCLINE:
      l = 0.15f + 0.05f * target_incline_angle_ / kInclineAngle;
      break;
    case SpinMode::INCLINE:
      l = 0.20f;
      break;
    case SpinMode::OSCILLATE:
      l = 0.15f + 0.05f * fabs(target_incline_angle_) / kInclineAngle;
      break;
    case SpinMode::ON_FORTRESS:
        l = 0.24f;
      break;
    default:
      break;
  }
  return l;
}
