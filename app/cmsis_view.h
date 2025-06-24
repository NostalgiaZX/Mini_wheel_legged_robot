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

// 暂时只实现 Event Recorder
// 配合Keil MDK使用
// 在 EventRecorderConf.h 中配置时钟和缓冲区大小
class CmsisView {
 public:
  CmsisView();

  void Init();

  void Handle();

 private:
  void TxData();
};

#endif  // CMSIS_VIEW_H
