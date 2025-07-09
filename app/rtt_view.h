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
  // RTT 发送通道
  enum class TxChannel { Ch1 = 0, Ch2, Ch3 };
  // RTT 接收通道
  enum class RxChannel { Ch1 = 0 };

  SeggerRtt(bool enable);

  void Init();

  void Handle();

 private:
  void TxData();

  void RxData();

  void TxTimeStamp();
  void TxSeparator();
  void TxInt(int data);             // 整数数据
  void TxKiloFloat(float data);     // 1000倍浮点数数据
  void TxHundredFloat(float data);  // 100倍浮点数数据
  void TxTenFloat(float data);      // 10倍浮点数数据

  void TxPower();
  void TxPmPower();
  void TxMotorModel();
  void TxTorqueLimit();
  void TxMaxSpeed();
  void TxMaxRotate();

  uint32_t Channel(RxChannel channel) { return static_cast<uint32_t>(channel); }
  uint32_t Channel(TxChannel channel) { return static_cast<uint32_t>(channel); }

 private:
  bool enable_;
};

#endif  // RTT_VIEW_H
