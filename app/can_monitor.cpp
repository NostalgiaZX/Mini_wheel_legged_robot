/**
 ******************************************************************************
 * @file    can_monitor.cpp/h
 * @brief   CAN communication transmit manage. CAN通信发送管理
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/can_monitor.h"
#include "can.h"
#include "cmsis_os.h"
#include "app/_robot_switch.h"
#include "app/motor_monitor.h"
#include "base/cap_comm/cap_comm.h"
#include "base/tof_comm/tof_comm.h"
extern TOFComm tof_comm;

extern DJIMotorDriver dji_motor_driver;
extern MITMotorDriver mit_motor_driver[];
extern LKMotorDriver lk_motor_driver[];
extern DMMotorDriver dm_motor_driver;
extern G431MotorDriver g431_motor_driver;

// CAN filter初始化
void canFilterInit(void) {
  CAN_FilterTypeDef filter;
  filter.FilterActivation = ENABLE;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh = 0x0000;
  filter.FilterIdLow = 0x0000;
  filter.FilterMaskIdHigh = 0x0000;
  filter.FilterMaskIdLow = 0x0000;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.SlaveStartFilterBank = 14;

  filter.FilterBank = 0;
  HAL_CAN_ConfigFilter(&hcan1, &filter);
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  filter.FilterBank = 14;
  HAL_CAN_ConfigFilter(&hcan2, &filter);
  HAL_CAN_Start(&hcan2);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}

// CAN通信发送管理
void canTxMonitor(void) {
  if (HAL_GetTick() % 2 == 0) {
    dji_motor_driver.canTxMsg(1, djimotor::ID_1_4);
    dji_motor_driver.canTxMsg(2, djimotor::ID_5_8);
  } else {
    dji_motor_driver.canTxMsg(1, djimotor::ID_5_8);
    dji_motor_driver.canTxMsg(1, djimotor::ID_9_11);
  }
  if (HAL_GetTick() % 10 == 0) {
  tof_comm.canTxMsg();
  }
  // note: 每个通道一次只能发送3个包
#if ROBOT_LEAGUE_HERO
  if (HAL_GetTick() % 2 == 0) {
    mit_motor_driver[0].canTxMsg();  // can2, id: 0x001
    mit_motor_driver[1].canTxMsg();  // can2, id: 0x002
    lk_motor_driver[0].canTxMsg();   // can1, id: 0x146
  } else {
    mit_motor_driver[2].canTxMsg();  // can2, id: 0x003
    mit_motor_driver[3].canTxMsg();  // can2, id: 0x004
    ultra_cap.canTxMsg();            // can1, id: 0x302
  }
#else
  if (HAL_GetTick() % 2 == 0) {
    lk_motor_driver[0].canTxMsg();    // can1, id: 0x146
  } else {
    dm_motor_driver.canTxMsg(2, dmmotor::ID_1_4);
    g431_motor_driver.canTxMsg(1);    // can1, id: 0x101
  }
#endif

  osDelay(1);
}
