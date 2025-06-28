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

#include "imu_monitor.h"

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

  TxBodyPose();

  TxSeparator();
}

void SeggerRtt::TxData() {}

void SeggerRtt::RxData() {}

void SeggerRtt::TxTimeStamp() {
  const uint32_t timestamp = HAL_GetTick();
  SEGGER_RTT_printf(Channel(TxChannel::Ch1), "%d ", timestamp);
}

void SeggerRtt::TxBodyPose() {
  int32_t yaw = body_imu.yaw() * 100;
  int32_t pitch = body_imu.pitch() * 100;
  int32_t roll = body_imu.roll() * 100;
  SEGGER_RTT_printf(Channel(RxChannel::Ch1), "%d %d %d ", roll, pitch, yaw);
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
