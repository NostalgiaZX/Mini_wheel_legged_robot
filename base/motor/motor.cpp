/**
 ******************************************************************************
 * @file    motor.cpp/h
 * @brief   Motor control. 电机控制(G431 FOC速度直通)
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "base/motor/motor.h"
#include "base/common/math.h"

namespace {

// max time to wait for connect(ms)
const uint32_t kConnectTimeoutMs = 50;
// 目标转速限幅(RPM), 与电机板CAN_SPEED_MAX_RPM一致
const float kMaxSpeedRpm = 3000.f;

}  // namespace

Motor::Motor()
    : connect_(kConnectTimeoutMs),
      mode_(INIT),
      motor_data_{0.f},
      target_speed_(0.f),
      target_rpm_(0.f) {}

// Reset motor
// 初始化/重置电机
void Motor::reset(void) {
  motor_data_.rotate_speed = 0.f;
  target_speed_ = 0.f;
  target_rpm_ = 0.f;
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

// Control (5ms, called in motorTask)
// 电机控制处理(5ms, motorTask周期)
void Motor::handle(void) {
  // Check connection. 检查电机连接状态
  if (!connect_.check()) {
    motor_data_.rotate_speed = 0.f;
    target_rpm_ = 0.f;
    return;
  }

  // Initialization 初始化
  if (mode_ == INIT) {
    mode_ = POWEROFF;
  }

  // 速度直通: 目标转速(dps)换算为RPM直接下发, 电机板内部完成速度闭环
  // 1 RPM = 6 dps
  if (mode_ == WORKING) {
    target_rpm_ = math::limit(math::dps2rpm(target_speed_), -kMaxSpeedRpm,
                              kMaxSpeedRpm);
  } else {
    target_rpm_ = 0.f;
  }
}
