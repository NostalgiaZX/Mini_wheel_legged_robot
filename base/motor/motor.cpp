/**
 ******************************************************************************
 * @file    motor.cpp/h
 * @brief   Motor control. 电机控制
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "base/motor/motor.h"
#include "base/common/math.h"

namespace motor {

// max time to wait for connect(ms)
const uint32_t connect_timeout = 50;

// Kalman filter parameters
// 注意: handle()由motorTask以10ms周期调用(robot.cpp osDelay(10)),
// 模型离散步长必须取10ms, 否则kfSpeed()会按错误步长放大(1ms步长时约为真实dps的10倍)
const float kf_F[4] = {1, 1e-2f, 0, 1};
const float kf_B[2] = {0, 1};
const float kf_H[2] = {1, 0};
const float kf_x0[2] = {0, 0};

}  // namespace motor

// Motor构造函数:
Motor::Motor(const Type_e& type, const float& ratio,
             const ControlMethod_e& method, const PID& ppid, const PID& spid,
             const bool use_kf, const KFParam_t& kf_param,
             float (*model)(const Motor&, const float&, const float&))
    : connect_(motor::connect_timeout),
      ratio_(ratio),
      method_(method),
      ppid_(ppid),
      spid_(spid),
      model_(model),
      use_kf_(use_kf),
      kf_(2, 1, 1, motor::kf_F, motor::kf_B, motor::kf_H, kf_param.Q,
          kf_param.R, motor::kf_x0) {
  info_.type = type;
  info_.can_channel = 0;
  info_.id = 0;
  // 设定控制信号最大范围
  if (info_.type == Motor::M3508) {
    info_.max_intensity = 16384;
  } else if (info_.type == Motor::M2006) {
    info_.max_intensity = 10000;
  } else if (info_.type == Motor::GM6020_VOLTAGE) {
    info_.max_intensity = 25000;
  } else if (info_.type == Motor::GM6020_CURRENT) {
    info_.max_intensity = 16384;
  } else if (info_.type == Motor::MIT) {
    info_.max_intensity = 40;
  } else if (info_.type == Motor::DM8009) {
    info_.max_intensity = 10000;
  } else if (info_.type == Motor::LK_MG4005) {
    info_.max_intensity = 2000;
  } else if (info_.type == Motor::G431_FOC) {
    info_.max_intensity = 3000;  // 目标转速限幅(RPM), 与电机板CAN_SPEED_MAX_RPM一致
  }
  mode_ = INIT;
  setFdbSrc(nullptr, nullptr);
  reset();
  memcpy(kf_K_, kf_param.K, sizeof(kf_K_));
}

// Reset motor
// 初始化/重置电机
void Motor::reset(void) {
  motor_data_.angle = 0;
  motor_data_.rotate_speed = 0;

  control_data_.target_angle = 0;
  control_data_.fdb_angle = 0;
  control_data_.target_speed = 0;
  control_data_.fdb_speed = 0;
  control_data_.feedforward_speed = 0;
  control_data_.target_torque = 0;
  control_data_.feedforward_intensity = 0;

  ppid_.reset();
  spid_.reset();
  kf_.setXhat(motor::kf_x0);
}

// Receive data callback, refresh connect status
// 反馈信息接受回调，刷新连接状态
void Motor::rxCallback(void) {
  if (connect_.refresh() == CONNECT) {
    // Receive data when in unconnected state -> reset motor
    // 断连状态下收到反馈重置电机
    mode_ = INIT;
    reset();
  }
}

// Control handle (10ms, called in motorTask)
// 电机控制处理(10ms, motorTask周期)
void Motor::handle(void) {
  // Check connection. 检查电机连接状态
  if (!connect_.check()) {
    motor_data_.rotate_speed = 0;
    intensity_ = 0;
    intensity_float_ = 0;  // 断连时清零, 防止最后一帧控制量被持续下发
    return;
  }

  // Initialization 初始化编码器角度记录
  if (mode_ == INIT) {
    motor_data_.last_ecd_angle = 0;
    control_data_.last_fdb_angle = *control_data_.fdb_angle_src;
    mode_ = POWEROFF;
    return;
  }

  // Kalman filter update
  // 卡尔曼滤波器更新
  if (use_kf_) {
    kf_data_.u[0] = 0;  // torq/Im
    kf_data_.z[0] = motor_data_.angle;
    // kf_.update(kf_data_.x, kf_data_.u, kf_data_.z, 2, 1, 1);
    kf_.updateOffline(kf_data_.x, kf_data_.u, kf_data_.z, kf_K_, 2, 1, 1);
  }

  // Update control feedback (fdb_src->fdb)
  // 更新控制反馈 (fdb_src->fdb)
  // 提取fdb_angle(两次指针取值间fdb_angle_src的值可能被改变)
  float fdb_angle_src = *control_data_.fdb_angle_src;
  control_data_.fdb_angle +=
      math::degNormalize180(fdb_angle_src - control_data_.last_fdb_angle);
  control_data_.fdb_speed = *control_data_.fdb_speed_src;
  control_data_.last_fdb_angle = fdb_angle_src;

  // Calculate intensity(control value)
  // 计算控制量
  if (mode_ == WORKING) {
    if (method_ == Motor::POSITION_SPEED) {  // 位置速度双环
      control_data_.target_speed =
          ppid_.calc(control_data_.target_angle, control_data_.fdb_angle) +
          control_data_.feedforward_speed;
      intensity_float_ =
          spid_.calc(control_data_.target_speed, control_data_.fdb_speed) +
          control_data_.feedforward_intensity;
    } else if (method_ == Motor::POSITION) {  // 单位置环
      intensity_float_ =
          ppid_.calc(control_data_.target_angle, control_data_.fdb_angle) +
          control_data_.feedforward_intensity;
    } else if (method_ == Motor::SPEED) {  // 单速度环
      control_data_.target_angle = control_data_.fdb_angle;
      intensity_float_ =
          spid_.calc(control_data_.target_speed, control_data_.fdb_speed) +
          control_data_.feedforward_intensity;
    } else if (method_ == Motor::TORQUE) {
      if (model_ != nullptr) {
        // 有电机输出模型-力矩控制
        intensity_float_ =
            model_(*this, control_data_.target_torque, control_data_.fdb_speed);
      } else {
        // 无电机输出模型-直接设置控制量
        intensity_float_ = control_data_.target_torque;
      }
    } else if (method_ == Motor::SPEED_PASSTHROUGH) {
      // 速度直通: 目标转速(dps)换算为RPM直接下发, 电机板内部完成速度闭环
      // 1 RPM = 6 dps, 减速比1:1
      intensity_float_ = math::dps2rpm(control_data_.target_speed) +
                         control_data_.feedforward_intensity;
    }
  } else if (mode_ == STOP) {
    if (method_ == Motor::POSITION_SPEED || method_ == Motor::SPEED) {
      control_data_.target_speed = 0;
      control_data_.feedforward_speed = 0;
      control_data_.feedforward_intensity = 0;
      intensity_float_ =
          spid_.calc(control_data_.target_speed, control_data_.fdb_speed);
    } else if (method_ == Motor::POSITION || method_ == Motor::TORQUE ||
               method_ == Motor::SPEED_PASSTHROUGH) {
      intensity_float_ = 0;
    }
  } else if (mode_ == POWEROFF || mode_ == INIT) {
    intensity_float_ = 0;
  }
  // 根据减速比确定输出方向
  // 输出限幅
  intensity_float_ = math::limit(intensity_float_ * math::sign(ratio_),
                                 -info_.max_intensity, info_.max_intensity);
  intensity_ = intensity_float_;
}

// Configure CAN id
// 配置CAN通道和id
void Motor::CANIdConfig(const uint8_t& can_channel, const uint8_t& id) {
  info_.can_channel = can_channel;
  info_.id = id;
}

// Set target angle, feedforward speed/intensity
// 设置目标角度，角速度/输出前馈
void Motor::setAngleSpeed(const float& target_angle, const float& ff_speed,
                          const float& ff_intensity) {
  control_data_.target_angle = target_angle;
  control_data_.feedforward_speed = ff_speed;
  if (model_ != nullptr) {
    control_data_.feedforward_intensity =
        model_(*this, ff_intensity, control_data_.fdb_speed);
  } else {
    control_data_.feedforward_intensity = ff_intensity;
  }
}

// Set target angle, feedforward intensity
// 设置目标角度，输出前馈
void Motor::setAngle(const float& target_angle, const float& ff_intensity) {
  control_data_.target_angle = target_angle;
  if (model_ != nullptr) {
    control_data_.feedforward_intensity =
        model_(*this, ff_intensity, control_data_.fdb_speed);
  } else {
    control_data_.feedforward_intensity = ff_intensity;
  }
}

// Set target speed, feedforward intensity
// 设置目标角速度，输出前馈
void Motor::setSpeed(const float& target_speed, const float& ff_intensity) {
  control_data_.target_speed = target_speed;
  if (model_ != nullptr) {
    control_data_.feedforward_intensity =
        model_(*this, ff_intensity, control_data_.fdb_speed);
  } else {
    control_data_.feedforward_intensity = ff_intensity;
  }
}

// Set control feedback data source (important! unit: deg, dps)
// 设置控制反馈数据源 (重要! 单位: deg, dps)
// nullptr: use motor_data_ as feedback source
// 空指针: 使用motor_data_作为反馈数据源
// 可选: imu, encoder, encoder after kalman filter
void Motor::setFdbSrc(float* fdb_angle_src, float* fdb_speed_src) {
  if (fdb_angle_src != nullptr) {
    if (control_data_.fdb_angle_src != fdb_angle_src) {
      control_data_.fdb_angle_src = fdb_angle_src;
      control_data_.last_fdb_angle = *fdb_angle_src;
    }
  } else {
    // fdb_angle_src == nullptr
    if (control_data_.fdb_angle_src != &motor_data_.angle) {
      control_data_.fdb_angle_src = &motor_data_.angle;
      control_data_.last_fdb_angle = motor_data_.angle;
    }
  }
  if (fdb_speed_src != nullptr) {
    control_data_.fdb_speed_src = fdb_speed_src;
  } else {
    control_data_.fdb_speed_src = &motor_data_.rotate_speed;
  }
}

// Reset control feedback angle to specific value
// 将控制反馈角度(control_data_.angle)重置为特定角度
void Motor::resetFeedbackAngle(const float& angle) {
  control_data_.fdb_angle = angle;
}

// Reset control feedback speed to specific value
// 将控制反馈速度(control_data_.fdb_speed)重置为特定速度(dps)
void Motor::resetFeedbackSpeed(const float& speed) {
  control_data_.fdb_speed = speed;
}

// Adding/reducing 360 degree to both the feedback angle and reference angle
void Motor::regulateAngleTo360() {
  /// 该函数仅对 fdb_angle_src == &output_motor_data_.angle 启作用
  if (motor_data_.angle >= 180.f && control_data_.target_angle >= 180.f) {
    motor_data_.angle -= 360.f;
    control_data_.target_angle -= 360.f;
    control_data_.fdb_angle -= 360.f;
    control_data_.last_fdb_angle -= 360.f;
  } else if (motor_data_.angle < -180.f &&
             control_data_.target_angle < -180.f) {
    motor_data_.angle += 360.f;
    control_data_.target_angle += 360.f;
    control_data_.fdb_angle += 360.f;
    control_data_.last_fdb_angle += 360.f;
  }
}
