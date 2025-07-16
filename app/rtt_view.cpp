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
#include "app/_robot_switch.h"
#include "app/autoaim.h"
#include "app/board_comm.h"
#include "app/control.h"
#include "app/gimbal.h"
#include "app/imu_monitor.h"
#include "app/key_mapping.h"
#include "app/motor_monitor.h"
#include "app/shoot.h"
#include "app/wheel_legged_chassis.h"
#include "base/bsp/bsp_buzzer.h"
#include "base/bsp/bsp_led.h"
#include "base/cap_comm/cap_comm.h"
#include "base/common/math.h"
#include "base/cv_comm/cv_comm.h"
#include "base/imu/imu_comm.h"
#include "base/referee_comm/referee_comm.h"
#include "base/referee_comm/referee_ui.h"
#include "base/remote/remote.h"
#include "base/remote/wfly.h"
#include "base/servo/servo.h"
#include "base/tof_comm/tof_comm.h"
#include "lib/RTT/SEGGER_RTT.h"

extern CapComm ultra_cap;
extern WheelLeggedChassis chassis;
extern Gimbal gimbal;
extern CVComm cv_comm;
extern RC rc;
extern RefereeComm referee;
extern UI ui;
extern BoardComm board_comm;
extern ImuComm imu_comm;
extern TOFComm tof_comm;
extern Shoot shoot;
extern BoardLed led;
extern Autoaim autoaim;
extern BoardBuzzer buzzer;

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
  // TxTimeStamp();

  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d",
                    (uint32_t)(1000.f / cv_comm.aim_shoot_connect_.freq()));

  TxSeparator();
}

void SeggerRtt::TxData() {}

void SeggerRtt::RxData() {}

void SeggerRtt::TxTimeStamp() {
  const uint32_t timestamp = HAL_GetTick();
  SEGGER_RTT_printf(Channel(TxChannel::Ch1), "%d ", timestamp);
}

// void SeggerRtt::TxPitchGravity() {
//   int32_t current = GMP.motor_data_.current;
//   int32_t angle = GMP.control_data_.fdb_angle * 1000;
//   SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d ", current, angle);
// }
//
// void SeggerRtt::TxYawFriction() {
//   int32_t current = GMY.motor_data_.current;
//   int32_t speed = GMY.control_data_.fdb_speed * 1000;
//   SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d ", current, speed);
// }
//
// void SeggerRtt::TxBodyPose() {
//   int32_t yaw = body_imu.yaw() * 100;
//   int32_t pitch = body_imu.pitch() * 100;
//   int32_t roll = body_imu.roll() * 100;
//   SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d %d ", roll, pitch, yaw);
// }
//
// void SeggerRtt::TxAngularSpeed() {
//   int32_t omega = chassis.x_.phi_dot * 100;  // 100rad/s
//   SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d ", omega);
// }
//
// void SeggerRtt::TxPower() {
//   int32_t wheel_l_power =
//       chassis.power_limit_.motor_power_fdb_l * 100;  // 左轮电机估计功率
//   int32_t wheel_r_power =
//       chassis.power_limit_.motor_power_fdb_r * 100;  // 右轮电机估计功率
//   int32_t chassis_power =
//       chassis.power_limit_.chassis_power_fdb * 100;  // 底盘估计功率
//   SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d %d ", wheel_l_power,
//                     wheel_r_power, chassis_power);
// }

void SeggerRtt::TxPmPower() {
  int32_t pm_power = ultra_cap.rx_msg_.chassis_power * 100;  // 电管功率
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d ", pm_power);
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
