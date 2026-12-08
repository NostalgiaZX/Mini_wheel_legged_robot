/**
 ******************************************************************************
 * @file    motor_monitor.cpp/h
 * @brief   Motor management. 电机统一管理(仅G431 FOC轮电机)
 ******************************************************************************
 */

#ifndef MOTOR_MONITOR_H
#define MOTOR_MONITOR_H

#include "base/motor/driver/g431_motor_driver.h"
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

extern Motor g431_motor1, g431_motor2;
extern Motor* can1_g431_motor[2];
extern Motor* can2_g431_motor[2];

#endif  // MOTOR_MONITOR_H
