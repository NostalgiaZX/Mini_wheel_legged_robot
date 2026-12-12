/**
 ******************************************************************************
 * @file    motor_monitor.cpp/h
 * @brief   Motor management. 电机统一管理(仅G431 FOC轮电机)
 ******************************************************************************
 */

#include "app/motor_monitor.h"

#include <cmath>

// 电机停转速度上限(dps)
const float motor_stop_rotate_speed_thres = 1200;

// G431 FOC驱动板轮电机, 挂载在CAN1, 对应电机板CAN_MOTOR_ID=1/2
// 控制方式: SPEED_PASSTHROUGH(速度直通), targetSpeed(dps)换算为目标转速(RPM)经
// 0x101报文下发, 轮速闭环在电机板内完成(7.CloseLoop-Speed);
// max_intensity由G431_FOC类型限定为3000RPM, 与电机板CAN_SPEED_MAX_RPM一致。
// 启用卡尔曼滤波, 供Mini控制读取kfSpeed()作为轮速反馈。
Motor g431_motor1(Motor::G431_FOC, 1.0f, Motor::SPEED_PASSTHROUGH, PID(), PID(),
                  true);
Motor g431_motor2(Motor::G431_FOC, 1.0f, Motor::SPEED_PASSTHROUGH, PID(), PID(),
                  true);
Motor* can1_g431_motor[2] = {
    &g431_motor1,  // id:1 (CAN_MOTOR_ID=1)
    &g431_motor2,  // id:2 (CAN_MOTOR_ID=2)
};
Motor* can2_g431_motor[2] = {
    nullptr,  // id:1
    nullptr,  // id:2
};

G431MotorDriver g431_motor_driver(can1_g431_motor, can2_g431_motor);

MotorConnection motor_connection;

// Stop and shut off all motors
// 所有电机先停转再断电
void allMotorsStopShutoff(void) {
  for (int i = 0; i < 2; i++) {
    if (can1_g431_motor[i] != nullptr &&
        can1_g431_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can1_g431_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can1_g431_motor[i]->mode_ = Motor::STOP;
      } else {
        can1_g431_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
    if (can2_g431_motor[i] != nullptr &&
        can2_g431_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can2_g431_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can2_g431_motor[i]->mode_ = Motor::STOP;
      } else {
        can2_g431_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
  }
}

// Startup all motors
// 所有电机启动
void allMotorsOn(void) {
  for (int i = 0; i < 2; i++) {
    if (can1_g431_motor[i] != nullptr &&
        can1_g431_motor[i]->mode_ != Motor::INIT) {
      can1_g431_motor[i]->mode_ = Motor::WORKING;
    }
    if (can2_g431_motor[i] != nullptr &&
        can2_g431_motor[i]->mode_ != Motor::INIT) {
      can2_g431_motor[i]->mode_ = Motor::WORKING;
    }
  }
}

// Reset all motors.
// 电机统一初始化
void allMotorsInit(void) {
  g431_motor_driver.idConfig();
  for (int i = 0; i < 2; i++) {
    if (can1_g431_motor[i] != nullptr) {
      can1_g431_motor[i]->reset();
    }
    if (can2_g431_motor[i] != nullptr) {
      can2_g431_motor[i]->reset();
    }
  }
}

// Handle all motors. Called in motorTask
// 电机统一处理，在motorTask中调用
void allMotorsHandle(void) {
  for (int i = 0; i < 2; i++) {
    if (can1_g431_motor[i] != nullptr) {
      can1_g431_motor[i]->handle();
    }
    if (can2_g431_motor[i] != nullptr) {
      can2_g431_motor[i]->handle();
    }
  }
  allMotorsConnection();
}

// Check CAN channel and id of received CAN message
// 校验接收信息的CAN通道和ID，调用对应回调函数
void motorsCanRxMsgHandle(CAN_HandleTypeDef* hcan,
                          CAN_RxHeaderTypeDef rx_header, uint8_t* rx_data) {
  if (g431_motor_driver.canRxMsgCheck(hcan, rx_header)) {
    g431_motor_driver.canRxMsgCallback(hcan, rx_header, rx_data);
  }
}

void allMotorsConnection() {
  motor_connection.raw = 0;
  motor_connection.bits.wheel_l = g431_motor1.connect_.check();
  motor_connection.bits.wheel_r = g431_motor2.connect_.check();
}
