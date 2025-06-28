/**
 ******************************************************************************
 * @file    cmsis_view.h
 * @brief   CMSIS-View: Event Recorder, Fault Record and Fault Storage.
 * @author  Yuchen Shi
 ******************************************************************************
 * Copyright (c) 2025 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef CMSIS_VIEW_H
#define CMSIS_VIEW_H

#include <cstdint>
#include "debug_config.h"

// 暂时只实现 Event Recorder
// 配合Keil MDK使用
// 在 EventRecorderConf.h 中配置时钟和缓冲区大小
class CmsisView {
 public:
  enum class Channel { A, B, C, D };
  enum class Slot {
    S0 = 0,
    S1,
    S2,
    S3,
    S4,
    S5,
    S6,
    S7,
    S8,
    S9,
    S10,
    S11,
    S12,
    S13,
    S14,
    S15
  };

  CmsisView();

  void Init();

  void Handle();

  void Stop();

  // 计时用
  void EventStart(Channel channel, Slot slot);
  void EventStop(Channel channel, Slot slot);
  // data: 指向数据的指针
  // len: 数据长度(字节)
  void RecordData(uint32_t id, const void* data, uint32_t len);

 private:
  void TxData();
};

#endif  // CMSIS_VIEW_H
