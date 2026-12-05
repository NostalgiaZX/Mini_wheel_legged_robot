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
#include "base/radar_comm/radar_comm.h"
#include "app/can_monitor.h"
#include "app/client_ui.h"
#include "app/cmsis_view.h"
#include "app/control.h"
#include "app/cpu_monitor.h"
#include "app/imu_monitor.h"
#include "app/motor_monitor.h"
#include "app/rtt_view.h"
#include "base/cap_comm/cap_comm.h"
#include "base/cv_comm/cv_comm.h"
#include "base/imu/imu_comm.h"
#include "base/referee_comm/referee_comm.h"
#include "base/referee_comm/referee_ui.h"
#include "base/remote/remote.h"
#include "base/remote/wfly.h"
#include "base/servo/servo.h"
#include "base/tof_comm/tof_comm.h"
#include "base/custom_comm/custom_comm.h"
#include "app/st3215.h"
#include "app/servo.h"
#include "app/mini_wheel_legged.h"
// 调试 上场建议关掉
CmsisView cmsis_view;
SeggerRtt rtt_view(false);

// 串口通信设置
// -----------------------------------------------------------
// 遥控器
#ifdef RC_UART
#ifdef RF206S
WFLY rc(RC_UART);
#endif
#ifdef DR16
RC rc(RC_UART);
#endif
#else
RC rc;
#endif  // RC_UART
// 视觉通信
#ifdef CV_UART
CVComm cv_comm(CV_UART);
#else
CVComm cv_comm;
#endif  // CV_UART
// 裁判系统通信
#ifdef REFEREE_UART
RefereeComm referee(REFEREE_UART);
UI ui(REFEREE_UART, &referee, ui_func, ui_func_num);
RadarComm radar_comm;
#else
RefereeComm referee;
#endif  // REFEREE_UART
// 舵机通信
#ifdef SERVO_UART
ServoZX361D gate_servo(SERVO_UART);
#else
ServoZX361D gate_servo;
#endif  // SERVO_UART

// CAN通信设置
// ------------------------------------------------------------
CapComm ultra_cap(&hcan1);
ImuComm imu_comm(&hcan1);
TOFComm tof_comm(&hcan2);
CustomComm custom_comm(&hcan1);

// Mini轮腿控制逻辑(新增, 不改动app/control.cpp原有逻辑)
// servos[0..3] = id1(fl)/id2(bl)/id3(fr)/id4(br), 对应左腿前/后、右腿前/后舵机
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
  //rc.init();
  //controlInit();
  mini_chassis.Init();
  for (;;) {
    //rc.handle();
    //controlLoop();
    mini_chassis.Handle(HAL_GetTick());
    osDelay(1);
  }
}

osThreadId motorTaskHandle;
void motorTask(void const* argument) {
  HAL_UART_Receive_IT(&huart1,&ptrread,1);
  allMotorsInit();
  for (;;) {

    applyintensity();
    addchecksum();
    servos_writing();
    //servos_reading();

    uint32_t wait_start = HAL_GetTick();
    /*
    while (!servos_all_idle())
    {
      if (HAL_GetTick() - wait_start > SERVO_READ_TIMEOUT_MS)
      {
        servos_read_timeout();
        break;
      }
      osDelay(1);
    }*/
    allMotorsHandle();
    osDelay(1);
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

osThreadId minipcCommTaskHandle;
void minipcCommTask(void const* argument) {
  uint32_t tick = osKernelSysTick();
  //cv_comm.init();
  for (;;) {
    //cv_comm.txMonitor(&tick);
  }
}

osThreadId refereeCommTaskHandle;
void refereeCommTask(void const* argument) {
  //referee.init();
  //ui.init();
  for (;;) {
    //referee.handle();
    //ui.handle();
    //custom_comm.SyncUIData();
    osDelay(10);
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
  osThreadDef(control_task, controlTask, osPriorityAboveNormal, 0, 1024);
  controlTaskHandle = osThreadCreate(osThread(control_task), NULL);

  osThreadDef(motor_task, motorTask, osPriorityHigh, 0, 128);
  motorTaskHandle = osThreadCreate(osThread(motor_task), NULL);

  osThreadDef(can_task, canTask, osPriorityHigh, 0, 128);
  canTaskHandle = osThreadCreate(osThread(can_task), NULL);

  osThreadDef(imu_task, imuTask, osPriorityRealtime, 0, 128);
  imuTaskHandle = osThreadCreate(osThread(imu_task), NULL);

  osThreadDef(minipc_comm_task, minipcCommTask, osPriorityNormal, 0, 512);
  minipcCommTaskHandle = osThreadCreate(osThread(minipc_comm_task), NULL);

  osThreadDef(referee_comm_task, refereeCommTask, osPriorityNormal, 0, 512);
  refereeCommTaskHandle = osThreadCreate(osThread(referee_comm_task), NULL);

  osThreadDef(debugTask, debugTask, osPriorityLow, 0, 512);
  debugTaskHandle = osThreadCreate(osThread(debugTask), NULL);
}
