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
// uint8_t tx_buffer2[kRttTxBufferSize];
// uint8_t tx_buffer3[kRttTxBufferSize];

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
  SEGGER_RTT_ConfigUpBuffer(0, rtt::txChName1, rtt::tx_buffer1,
                            rtt::kRttTxBufferSize,
                            SEGGER_RTT_MODE_BLOCK_IF_FIFO_FULL);
  // SEGGER_RTT_ConfigUpBuffer(0, rtt::txChName2, rtt::tx_buffer2,
  //                           rtt::kRttTxBufferSize,
  //                           SEGGER_RTT_MODE_BLOCK_IF_FIFO_FULL);
  // SEGGER_RTT_ConfigUpBuffer(0, rtt::txChName3, rtt::tx_buffer3,
  //                           rtt::kRttTxBufferSize,
  //                           SEGGER_RTT_MODE_BLOCK_IF_FIFO_FULL);
  SEGGER_RTT_ConfigDownBuffer(0, rtt::rxChName1, rtt::rx_buffer1,
                              rtt::kRttRxBufferSize,
                              SEGGER_RTT_MODE_BLOCK_IF_FIFO_FULL);
}

// SEGGER_RTT_printf 不支持浮点数
void SeggerRtt::Handle() {
  if (!enable_) {
    return;
  }
  TxTimeStamp();

  do {
    // break;
    TxInt(tof_comm.rx_msg_.tof_distance_left);   // mm
    TxInt(tof_comm.rx_msg_.tof_distance_right);  // mm
    TxKiloFloat(chassis.l_.height);              // mm
    TxKiloFloat(body_imu.pitch());               // deg
  } while (false);

  do {
    break;
    TxInt(motor_connection.raw);
    TxInt(chassis.zero_calibrated);

    TxInt(hip_l.connect_.connect_tick_ % 10000);
    TxInt(knee_l.connect_.connect_tick_ % 10000);
    TxInt(hip_r.connect_.connect_tick_ % 10000);
    TxInt(knee_r.connect_.connect_tick_ % 10000);
    TxInt(wheel_l.connect_.connect_tick_ % 10000);
    TxInt(wheel_r.connect_.connect_tick_ % 10000);
    TxInt(GMY.connect_.connect_tick_ % 10000);
    TxInt(GMP.connect_.connect_tick_ % 10000);
    TxInt(FRICL.connect_.connect_tick_ % 10000);
    TxInt(FRICR.connect_.connect_tick_ % 10000);
  } while (false);

  TxSeparator();
}

void SeggerRtt::TxTimeStamp() {
  const uint32_t timestamp = HAL_GetTick();
  SEGGER_RTT_printf(0, "%d ", timestamp);
}

void SeggerRtt::TxSeparator() {
  SEGGER_RTT_WriteString(0, ",\n");
}

void SeggerRtt::TxInt(int data) {
  SEGGER_RTT_printf(0, "%d ", data);
}

void SeggerRtt::TxKiloFloat(float data) {
  int32_t val = static_cast<int32_t>(data * 1000);
  SEGGER_RTT_printf(0, "%d ", val);
}

void SeggerRtt::TxHundredFloat(float data) {
  int32_t val = static_cast<int32_t>(data * 100);
  SEGGER_RTT_printf(0, "%d ", val);
}

void SeggerRtt::TxTenFloat(float data) {
  int32_t val = static_cast<int32_t>(data * 10);
  SEGGER_RTT_printf(0, "%d ", val);
}

void SeggerRtt::TxFloat(float data) {
  int32_t val = static_cast<int32_t>(data * 1);
  SEGGER_RTT_printf(0, "%d ", val);
}

#else
SeggerRtt::SeggerRtt(const bool enable) : enable_(false) {}

void SeggerRtt::Init() {}

void SeggerRtt::Handle() {}

#endif
