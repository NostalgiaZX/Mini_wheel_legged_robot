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
#include <cmath>
#include "main.h"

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
  // 需要观测时在此添加 Txprint/TxInt 输出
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


void SeggerRtt::Txprint(float data,uint8_t exp) {
  int32_t val= static_cast<int32_t>(data * pow(10,exp));
  SEGGER_RTT_printf(0, "%d ", val);
}

#else
SeggerRtt::SeggerRtt(const bool enable) : enable_(false) {}

void SeggerRtt::Init() {}

void SeggerRtt::Handle() {}

#endif
