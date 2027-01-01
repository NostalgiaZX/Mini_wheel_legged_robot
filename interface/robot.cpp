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
#endif

// 调试 上场建议关掉
CmsisView cmsis_view;
SeggerRtt rtt_view(false);

// 遥控器对象保留给 UART 回调使用
RC rc(RC_UART);

// Mini轮腿控制逻辑
// servos[0..3] = fl(ID1)/bl(ID2)/fr(ID4)/br(ID3), 对应左腿前/后、右腿前/后舵机
MiniWheelLegged mini_chassis(&wheel_l, &wheel_r, servos[0], servos[1],
                             servos[2], servos[3], &body_imu);

// 重载new/delete
void* operator new(size_t size) {
  return pvPortMalloc(size);
}
void* operator new[](size_t size) {
  return pvPortMalloc(size);
}
void operator delete(void* ptr) {
  vPortFree(ptr);
}
void operator delete[](void* ptr) {
  vPortFree(ptr);
}

/* FreeRTOS tasks-----------------------------------------------------------*/
osThreadId controlTaskHandle;
void controlTask(void const* argument) {
  mini_chassis.Init();
  uint32_t wake = osKernelSysTick();
  for (;;) {
    mini_chassis.Handle(HAL_GetTick());
    osDelayUntil(&wake, 5);
  }
}

osThreadId motorTaskHandle;
void motorTask(void const* argument) {
  HAL_UART_Receive_IT(&huart6, &ptrread, 1);
  allMotorsInit();
  uint32_t last_wake = osKernelSysTick();
  uint8_t servo_tick = 0;
  for (;;) {
    // Motor::handle按1ms周期(默认卡尔曼滤波与1ms控制周期均按1ms设计),
    // 舵机同步读写仍保持5ms一次, 避免1Mbps单总线被1ms轮询占满。
    allMotorsHandle();

    if (++servo_tick >= 5) {
      servo_tick = 0;
      applyintensity();
      addchecksum();
      servos_writing();
      servos_reading();
    }
    osDelayUntil(&last_wake, 1);
  }
}

osThreadId canTaskHandle;
void canTask(void const* argument) {
  canFilterInit();
  for (;;) {
    canTxMonitor();
  }
}

osThreadId imuTaskHandle;
void imuTask(void const* argument) {
  imu::initAll();
  for (;;) {
    imu::handleAll();
    osDelay(1);
  }
}

osThreadId debugTaskHandle;
void debugTask(void const* argument) {
  rtt_view.Init();
  cmsis_view.Init();
  cpu_monitor.Init();
  for (;;) {
    rtt_view.Handle();
    cmsis_view.Handle();
    cpu_monitor.Update();
    osDelay(10);
  }
}

// Create and config tasks
void rtosTaskInit(void) {
#if SERVO_ID_MODE
  // 系统辨识模式: 只跑舵机测试任务, 不启动控制/电机/CAN/IMU
  osThreadDef(servo_id_task, servoIdentifyTask, osPriorityAboveNormal, 0, 1024);
  osThreadCreate(osThread(servo_id_task), NULL);
#else
  osThreadDef(control_task, controlTask, osPriorityAboveNormal, 0, 1536);
  controlTaskHandle = osThreadCreate(osThread(control_task), NULL);

  osThreadDef(motor_task, motorTask, osPriorityHigh, 0, 128);
  motorTaskHandle = osThreadCreate(osThread(motor_task), NULL);

  osThreadDef(can_task, canTask, osPriorityHigh, 0, 128);
  canTaskHandle = osThreadCreate(osThread(can_task), NULL);

  osThreadDef(imu_task, imuTask, osPriorityRealtime, 0, 128);
  imuTaskHandle = osThreadCreate(osThread(imu_task), NULL);

  osThreadDef(debugTask, debugTask, osPriorityLow, 0, 512);
  debugTaskHandle = osThreadCreate(osThread(debugTask), NULL);
#endif
}
