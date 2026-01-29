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
#include "base/common/math.h"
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
  // void TxKiloFloat(float data);     // 1000倍浮点数数据
  // void TxHundredFloat(float data);  // 100倍浮点数数据
  // void TxTenFloat(float data);      // 10倍浮点数数据
  // void TxFloat(float data);         // 1倍浮点数数据
void Txprint(float data,uint8_t exp);
  void TxTimeStamp();
  void TxSeparator();

  bool enable_;
};
#ifndef MY_LOG_H
#define MY_LOG_H

#include "lib/RTT/SEGGER_RTT.h"

// 定义日志级别
#define LOG_LEVEL_DEBUG   0
#define LOG_LEVEL_INFO    1
#define LOG_LEVEL_WARNING 2
#define LOG_LEVEL_ERROR   3

// 设置当前系统的日志过滤级别（例如设置为 INFO，则 DEBUG 信息不会打印）
//#define CURRENT_LOG_LEVEL LOG_LEVEL_DEBUG


//#define BATTLE_MODE

#ifdef BATTLE_MODE
// 比赛模式：逻辑上完全删除 Log 代码
#define LOG_I(...) ((void)0)
#define LOG_W(...) ((void)0)
#define LOG_E(...) ((void)0)
#define LOG_D(...) ((void)0)

#else
// #define LOG_FORMAT(level_name, color, fmt, ...) \
// SEGGER_RTT_printf(0, "%s[%u][%s]: " fmt "%s\n", \
// color, HAL_GetTick(), level_name, ##__VA_ARGS__, RTT_CTRL_RESET)
#define LOG_FORMAT(level_name, color, fmt, ...) \
SEGGER_RTT_printf(0, color "[%u][%s]: " fmt RTT_CTRL_RESET "\n", \
HAL_GetTick(), level_name, ##__VA_ARGS__)

// 用户调用的接口
#if CURRENT_LOG_LEVEL <= LOG_LEVEL_DEBUG
#define LOG_D(fmt, ...) LOG_FORMAT("DEBUG", RTT_CTRL_TEXT_BRIGHT_GREEN, fmt, ##__VA_ARGS__)
#else
#define LOG_D(fmt, ...)
#endif

#if CURRENT_LOG_LEVEL <= LOG_LEVEL_INFO
#define LOG_I(fmt, ...) LOG_FORMAT("INFO ", RTT_CTRL_TEXT_BRIGHT_CYAN, fmt, ##__VA_ARGS__)
#else
#define LOG_I(fmt, ...)
#endif

#if CURRENT_LOG_LEVEL <= LOG_LEVEL_WARNING
#define LOG_W(fmt, ...) LOG_FORMAT("WARN ", RTT_CTRL_TEXT_BRIGHT_YELLOW, fmt, ##__VA_ARGS__)
#else
#define LOG_W(fmt, ...)
#endif

#if CURRENT_LOG_LEVEL <= LOG_LEVEL_ERROR
#define LOG_E(fmt, ...) LOG_FORMAT("ERROR", RTT_CTRL_TEXT_BRIGHT_RED, fmt, ##__VA_ARGS__)
#else
#define LOG_E(fmt, ...)
#endif

#endif


#endif
#endif  // RTT_VIEW_H
