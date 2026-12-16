/**
******************************************************************************
 * @file    debug_config.h
 * @brief   Debug configuration. 调试配置
 * @author  Yuchen Shi
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef DEBUG_CONFIG_H
#define DEBUG_CONFIG_H

// SEGGER RTT
#define USE_RTT 1

// CMSIS-View Event Recorder
#define USE_CMSIS_VIEW 1

// ST3215 系统辨识模式: 1=只创建servo_ident任务, 不启动Mini/电机/CAN/IMU任务
// 辨识时通过OpenOCD+GDB抓取RAM中的servo_id_log, 正常使用保持0
#define SERVO_ID_MODE 0

// G431 单轮速度系统辨识模式: 1=只创建wheel_ident任务(G431 motor1/CAN1),
// 不启动Mini/舵机/IMU任务; 通过OpenOCD+GDB抓取RAM中的wheel_id_log, 正常使用保持0
#define WHEEL_ID_MODE 0

#if SERVO_ID_MODE && WHEEL_ID_MODE
#error "SERVO_ID_MODE and WHEEL_ID_MODE cannot both be 1"
#endif

#endif //DEBUG_CONFIG_H
