/**
 ******************************************************************************
 * @file    robot.cpp
 * @brief   Main program. 主程序
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "interface/robot.h"

#include "cmsis_os.h"
#include "hardware_config.h"
#include "app/can_monitor.h"
#include "app/cmsis_view.h"
#include "app/cpu_monitor.h"
#include "app/imu_monitor.h"
#include "app/motor_monitor.h"
#include "app/rtt_view.h"
#include "base/remote/remote.h"
#include "app/st3215.h"
#include "app/servo.h"
#include "app/mini_wheel_legged.h"
#include "debug_config.h"
#if SERVO_ID_MODE
#include "app/servo_ident.h"
#elif WHEEL_ID_MODE
#include "app/wheel_ident.h"
#endif

// 调试 上场建议关掉
CmsisView cmsis_view;
SeggerRtt rtt_view(false);

// 遥控器
RC rc(RC_UART);

// Mini轮腿控制逻辑
// servos[0..3] = id1(fl)/id2(bl)/id3(fr)/id4(br), 对应左腿前/后、右腿前/后舵机
MiniWheelLegged mini_chassis(&g431_motor1, &g431_motor2, servos[0], servos[1],
                             servos[2], servos[3], &body_imu);

/* FreeRTOS tasks-----------------------------------------------------------*/
void controlTask(void const* argument) {
  mini_chassis.Init();
  uint32_t last_wake = osKernelSysTick();
  for (;;) {
    mini_chassis.Handle(HAL_GetTick());
    osDelayUntil(&last_wake, 5);
  }
}

void motorTask(void const* argument) {
  HAL_UART_Receive_IT(&huart6, &ptrread, 1);
  allMotorsInit();
  uint32_t last_wake = osKernelSysTick();
  for (;;) {
    applyintensity();
    addchecksum();
    servos_writing();
    servos_reading();

    allMotorsHandle();
    osDelayUntil(&last_wake, 5);
  }
}

void canTask(void const* argument) {
  canFilterInit();
  for (;;) {
    canTxMonitor();
  }
}

void imuTask(void const* argument) {
  imu::initAll();
  for (;;) {
    imu::handleAll();
    osDelay(1);
  }
}

void debugTask(void const* argument) {
  rtt_view.Init();
  cmsis_view.Init();
  cpu_monitor.Init();
  for (;;) {
    rtt_view.Handle();
    cmsis_view.Handle();
    cpu_monitor.Update();
    osDelay(50);
  }
}

// Create and config tasks
void rtosTaskInit(void) {
#if SERVO_ID_MODE
  // 系统辨识模式: 只跑舵机测试任务, 不启动控制/电机/CAN/IMU
  osThreadDef(servo_id_task, servoIdentifyTask, osPriorityAboveNormal, 0, 1024);
  osThreadCreate(osThread(servo_id_task), NULL);
#elif WHEEL_ID_MODE
  // 单轮速度系统辨识模式: 只跑轮电机测试任务, 不启动控制/舵机/IMU
  osThreadDef(wheel_id_task, wheelIdentifyTask, osPriorityAboveNormal, 0, 1024);
  osThreadCreate(osThread(wheel_id_task), NULL);
#else
  osThreadDef(control_task, controlTask, osPriorityAboveNormal, 0, 1024);
  osThreadCreate(osThread(control_task), NULL);

  osThreadDef(motor_task, motorTask, osPriorityHigh, 0, 128);
  osThreadCreate(osThread(motor_task), NULL);

  osThreadDef(can_task, canTask, osPriorityHigh, 0, 128);
  osThreadCreate(osThread(can_task), NULL);

  osThreadDef(imu_task, imuTask, osPriorityRealtime, 0, 128);
  osThreadCreate(osThread(imu_task), NULL);

  osThreadDef(debugTask, debugTask, osPriorityLow, 0, 512);
  osThreadCreate(osThread(debugTask), NULL);
#endif
}
