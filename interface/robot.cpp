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

// 遥控器对象保留给 UART 回调使用, 控制路径暂时停用
RC rc(RC_UART);

// 调试变量: 调试器 Watch 中写 1 开始平衡, 写 0 取消平衡(急停)
uint8_t debug_balance_enable = 0;

// Mini轮腿控制逻辑
// servos[0..3] = id1(fl)/id2(bl)/id3(fr)/id4(br), 对应左腿前/后、右腿前/后舵机
MiniWheelLegged mini_chassis(&g431_motor1, &g431_motor2, servos[0], servos[1],
                             servos[2], servos[3], &body_imu);

namespace {

/*
// 遥控器 -> RL指令。右拨杆UP=策略使能, 其余挡位/掉线=失能(急停)。
// 摇杆量程±660, 映射到训练时的指令范围: vx±0.4m/s, wz±1.0rad/s, height 0.09~0.14m
void UpdateCommandFromRc(void) {
  constexpr float kChMax = 660.f;
  if (!rc.connect_.check() || rc.switch_.r != RC::UP) {
    mini_chassis.enable_ = false;
    mini_chassis.cmd_.vx = 0.f;
    mini_chassis.cmd_.wz = 0.f;
    return;
  }
  mini_chassis.enable_ = true;
  //mini_chassis.cmd_.vx = 0.4f * (float)rc.channel_.r_col / kChMax;
  // 摇杆右推(r_row>0)期望右转, 而 wz 以左转(逆时针)为正, 故取负
  //mini_chassis.cmd_.wz = -1.0f * (float)rc.channel_.r_row / kChMax;
  // 左摇杆上下调高度: 中位0.115m, 上下各±0.025m(即0.09~0.14m)
  //mini_chassis.cmd_.height =0.115f + 0.025f * (float)rc.channel_.l_col / kChMax;
  mini_chassis.cmd_.vx = 0.f;
  // 摇杆右推(r_row>0)期望右转, 而 wz 以左转(逆时针)为正, 故取负
  mini_chassis.cmd_.wz = 0.f;
  // 左摇杆上下调高度: 中位0.115m, 上下各±0.025m(即0.09~0.14m)
  mini_chassis.cmd_.height =0.115f;
}
*/

}  // namespace

/* FreeRTOS tasks-----------------------------------------------------------*/
void controlTask(void const* argument) {
  //rc.init();
  mini_chassis.Init();
  // 无遥控器调试: 固定零速度指令, 高度0.115m
  mini_chassis.cmd_.vx = 0.f;
  mini_chassis.cmd_.wz = 0.f;
  mini_chassis.cmd_.height = 0.05f;
  uint32_t last_wake = osKernelSysTick();
  for (;;) {
    // 遥控器控制暂时停用
    // rc.handle();
    // UpdateCommandFromRc();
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

  osThreadDef(motor_task, motorTask, osPriorityHigh, 0, 256);
  osThreadCreate(osThread(motor_task), NULL);

  osThreadDef(can_task, canTask, osPriorityHigh, 0, 256);
  osThreadCreate(osThread(can_task), NULL);

  osThreadDef(imu_task, imuTask, osPriorityRealtime, 0, 512);
  osThreadCreate(osThread(imu_task), NULL);

  osThreadDef(debugTask, debugTask, osPriorityLow, 0, 512);
  osThreadCreate(osThread(debugTask), NULL);
#endif
}
