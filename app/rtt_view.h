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
#include "debug_config.h"

class SeggerRtt {
 public:
  // RTT 发送通道
  enum class TxChannel { Ch1 = 0, Ch2, Ch3 };
  // RTT 接收通道
  enum class RxChannel { Ch1 = 0 };

  SeggerRtt();

  void Init();

  void Handle();

 private:
  void TxData();

  void RxData();
};

#endif  // RTT_VIEW_H
