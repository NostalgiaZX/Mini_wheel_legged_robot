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

// 不支持浮点数
// 波形显示格式：
// tick1: data1[空格]data2,
// tick2: data1[空格]data2,

class SeggerRtt {
 public:
  SeggerRtt(bool enable);

  void Init();
  void Handle();

  void TxInt(int data);             // 整数数据
  void TxKiloFloat(float data);     // 1000倍浮点数数据
  void TxHundredFloat(float data);  // 100倍浮点数数据
  void TxTenFloat(float data);      // 10倍浮点数数据
  void TxFloat(float data);         // 1倍浮点数数据

  void TxTimeStamp();
  void TxSeparator();

  bool enable_;
};

#endif  // RTT_VIEW_H
