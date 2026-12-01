/**
 ******************************************************************************
 * @file    motor_monitor.cpp/h
 * @brief   Motor parameter, id config and management. 电机参数id配置和统一管理
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef MOTOR_MONITOR_H
#define MOTOR_MONITOR_H

#include "base/motor/driver/dji_motor_driver.h"
#include "base/motor/driver/dm1v4_motor_driver.h"
#include "base/motor/driver/g431_motor_driver.h"
#include "base/motor/driver/lk_motor_driver.h"
#include "base/motor/driver/mit_motor_driver.h"
#include "base/motor/motor.h"

// Manage all motors' mode. Called in controlTask.
// 统一操作电机模式，在controlTask中调用
void allMotorsStopShutoff(void);
void allMotorsOn(void);

// Reset all motors.
// 电机统一初始化
void allMotorsInit(void);

// Handle all motors. Called in motorTask
// 电机统一处理，在motorTask中调用
void allMotorsHandle(void);

// Check CAN channel and id of received CAN message
// 校验接收信息的CAN通道和ID，调用对应回调函数
void motorsCanRxMsgHandle(CAN_HandleTypeDef* hcan,
                          CAN_RxHeaderTypeDef rx_header, uint8_t* rx_data);

void allMotorsConnection();

union MotorConnection {
  uint16_t raw;
  struct {
    uint16_t wheel_l : 1;
    uint16_t wheel_r : 1;
    uint16_t hip_l : 1;
    uint16_t hip_r : 1;
    uint16_t knee_l : 1;
    uint16_t knee_r : 1;
    uint16_t fricl : 1;
    uint16_t fricr : 1;
    uint16_t gmy : 1;
    uint16_t gmp : 1;
    uint16_t stir : 1;
    uint16_t reserved : 5;
  } bits;
};

extern MotorConnection motor_connection;

extern Motor wheel_l, wheel_r, hip_l, hip_r, knee_l, knee_r;
extern Motor GMY, GMP, FRICL, FRICR, STIR;

extern Motor* can1_dji_motor[11];
extern Motor* can2_dji_motor[11];

extern Motor g431_motor1, g431_motor2;
extern Motor* can1_g431_motor[2];
extern Motor* can2_g431_motor[2];

#endif  // MOTOR_MONITOR_H
