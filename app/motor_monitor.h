/**
 ******************************************************************************
 * @file    motor_monitor.cpp/h
 * @brief   Motor management. 电机统一管理(DJI 3508轮电机)
 ******************************************************************************
 */

#ifndef MOTOR_MONITOR_H
#define MOTOR_MONITOR_H

#include "base/motor/driver/dji_motor_driver.h"
#include "base/motor/motor.h"

// Manage all motors' mode. 统一操作电机模式
void allMotorsStopShutoff(void);
void allMotorsOn(void);

// Reset all motors. 电机统一初始化
void allMotorsInit(void);

// Handle all motors. Called in motorTask. 电机统一处理
void allMotorsHandle(void);

// Check CAN channel and id of received CAN message. 校验接收报文并分发
void motorsCanRxMsgHandle(CAN_HandleTypeDef* hcan,
                          CAN_RxHeaderTypeDef rx_header, uint8_t* rx_data);

void allMotorsConnection();

union MotorConnection {
  uint16_t raw;
  struct {
    uint16_t wheel_l : 1;
    uint16_t wheel_r : 1;
    uint16_t reserved : 14;
  } bits;
};

extern MotorConnection motor_connection;

extern Motor wheel_l, wheel_r;
extern Motor* can1_dji_motor[11];
extern Motor* can2_dji_motor[11];

#endif  // MOTOR_MONITOR_H
