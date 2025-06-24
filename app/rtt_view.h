/**
 ******************************************************************************
 * @file    rtt_view.h
 * @brief   SEGGER Real-Time Transfer Viewer. RTT实时传输查看器
 * @author  Yuchen Shi
 ******************************************************************************
 * Copyright (c) 2025 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef RTT_VIEW_H
#define RTT_VIEW_H

#include <cstdint>

// 需要分配缓冲区大小
namespace segger_rtt {
// RTT 发送缓冲区大小
const uint32_t kRttTxBufferSize = 1024;
// RTT 发送通道
const uint8_t txChannel1 = 0;
const uint8_t txChannel2 = 1;
const uint8_t txChannel3 = 2;
// RTT 发送缓冲区
extern uint8_t tx_buffer1[kRttTxBufferSize];
extern uint8_t tx_buffer2[kRttTxBufferSize];
extern uint8_t tx_buffer3[kRttTxBufferSize];

// RTT 接收缓冲区大小
const uint32_t kRttRxBufferSize = 16;
// RTT 接收通道
const uint8_t rxChannel1 = 0;
// RTT 接收缓冲区
extern uint8_t rx_buffer1[kRttRxBufferSize];
}  // namespace segger_rtt

class SeggerRtt {
 public:
  SeggerRtt();

  void Init();

  void Handle();

 private:
  void TxData();

  void RxData();
};

#endif  // RTT_VIEW_H
