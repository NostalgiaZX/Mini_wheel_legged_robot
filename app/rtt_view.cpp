/**
 ******************************************************************************
 * @file    rtt_view.cpp
 * @brief   SEGGER Real-Time Transfer Viewer. RTT实时传输查看器
 * @author  Yuchen Shi
 ******************************************************************************
 * Copyright (c) 2025 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "rtt_view.h"
#include "lib/RTT/SEGGER_RTT.h"

#include "app/gimbal.h"
#include "app/imu_monitor.h"
#include "app/motor_monitor.h"
#include "app/wheel_legged_chassis.h"
#include "base/cap_comm/cap_comm.h"

extern CapComm ultra_cap;
extern WheelLeggedChassis chassis;
extern Gimbal gimbal;

namespace rtt {
// RTT 发送缓冲区大小
#if USE_RTT
constexpr uint32_t kRttTxBufferSize = 1024;
#else
constexpr uint32_t kRttTxBufferSize = 16;
#endif
// RTT 发送通道名称
const char* txChName1 = "ANY";
const char* txChName2 = "NAME";
const char* txChName3 = "YOU LIKE";
// RTT 发送缓冲区
uint8_t tx_buffer1[kRttTxBufferSize];
uint8_t tx_buffer2[kRttTxBufferSize];
uint8_t tx_buffer3[kRttTxBufferSize];

// RTT 接收缓冲区大小
constexpr uint32_t kRttRxBufferSize = 16;
// RTT 接收通道名称
const char* rxChName1 = "RECEIVE";
// RTT 接收缓冲区
uint8_t rx_buffer1[kRttRxBufferSize];
}  // namespace rtt

#if USE_RTT
SeggerRtt::SeggerRtt(const bool enable) : enable_(enable) {}

void SeggerRtt::Init() {
  SEGGER_RTT_ConfigUpBuffer(
      static_cast<unsigned>(TxChannel::Ch1), rtt::txChName1, rtt::tx_buffer1,
      rtt::kRttTxBufferSize, SEGGER_RTT_MODE_BLOCK_IF_FIFO_FULL);
  SEGGER_RTT_ConfigUpBuffer(
      static_cast<unsigned>(TxChannel::Ch2), rtt::txChName2, rtt::tx_buffer2,
      rtt::kRttTxBufferSize, SEGGER_RTT_MODE_BLOCK_IF_FIFO_FULL);
  SEGGER_RTT_ConfigUpBuffer(
      static_cast<unsigned>(TxChannel::Ch3), rtt::txChName3, rtt::tx_buffer3,
      rtt::kRttTxBufferSize, SEGGER_RTT_MODE_BLOCK_IF_FIFO_FULL);
  SEGGER_RTT_ConfigDownBuffer(
      static_cast<unsigned>(RxChannel::Ch1), rtt::rxChName1, rtt::rx_buffer1,
      rtt::kRttRxBufferSize, SEGGER_RTT_MODE_BLOCK_IF_FIFO_FULL);
}

// SEGGER_RTT_printf 不支持浮点数
void SeggerRtt::Handle() {
  if (!enable_) {
    return;
  }

  // TxPmPower();
  TxTorqueLimit();
  // TxTimeStamp();
  TxSeparator();
}

void SeggerRtt::TxData() {}

void SeggerRtt::RxData() {}

void SeggerRtt::TxTimeStamp() {
  const uint32_t timestamp = HAL_GetTick();
  SEGGER_RTT_printf(Channel(TxChannel::Ch1), "%d ", timestamp);
}

void SeggerRtt::TxPitchGravity() {
  int32_t current = GMP.motor_data_.current;
  int32_t angle = GMP.control_data_.fdb_angle * 1000;
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d ", current, angle);
}

void SeggerRtt::TxYawFriction() {
  int32_t current = GMY.motor_data_.current;
  int32_t speed = GMY.control_data_.fdb_speed * 1000;
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d ", current, speed);
}

void SeggerRtt::TxBodyPose() {
  int32_t yaw = body_imu.yaw() * 100;
  int32_t pitch = body_imu.pitch() * 100;
  int32_t roll = body_imu.roll() * 100;
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d %d ", roll, pitch, yaw);
}

void SeggerRtt::TxAngularSpeed() {
  int32_t omega = chassis.x_.phi_dot * 100;  // 100rad/s
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d ", omega);
}

void SeggerRtt::TxPower() {
  int32_t wheel_l_power = chassis.power_control_.power_estimation.wheel_l *
                          100;  // 左轮电机估计功率
  int32_t wheel_r_power = chassis.power_control_.power_estimation.wheel_r *
                          100;  // 右轮电机估计功率
  int32_t chassis_power =
      chassis.power_control_.power_estimation.chassis * 100;  // 底盘估计功率
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d %d ", wheel_l_power,
                    wheel_r_power, chassis_power);
}

void SeggerRtt::TxPmPower() {
  int32_t pm_power = ultra_cap.rx_msg_.chassis_power * 1000;  // 电管功率
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d ", pm_power);
}

void SeggerRtt::TxMotorModel() {
  int32_t torque_l = chassis.power_control_.C620Intensity2Torque(
                         chassis.wheel_l_->motor_data_.current) *
                     1000,
          torque_r = chassis.power_control_.C620Intensity2Torque(
                         chassis.wheel_r_->motor_data_.current) *
                     1000,
          omega_l = math::dps2radps(chassis.wheel_l_->control_data_.fdb_speed *
                                    chassis.wheel_l_->ratio_) *
                    1000,
          omega_r = math::dps2radps(chassis.wheel_r_->control_data_.fdb_speed *
                                    chassis.wheel_r_->ratio_) *
                    1000;
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d %d %d ", torque_l, torque_r,
                    omega_l, omega_r);
}

void SeggerRtt::TxTorqueLimit() {
  int32_t torque_l = chassis.motor_torque_.wheel_left * 1000,
          torque_r = chassis.motor_torque_.wheel_right * 1000;
  int32_t r_torque_l = chassis.power_control_.restricted_torque_l * 1000,
          r_torque_r = chassis.power_control_.restricted_torque_r * 1000;
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d ", torque_l, torque_r);
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d ", r_torque_l, r_torque_r);
}

void SeggerRtt::TxSeparator() {
  SEGGER_RTT_WriteString(Channel(RxChannel::Ch1), ",\n");
}

#else
SeggerRtt::SeggerRtt() {}

void SeggerRtt::Init() {}

void SeggerRtt::Handle() {}

void SeggerRtt::TxData() {}

void SeggerRtt::RxData() {}
#endif
