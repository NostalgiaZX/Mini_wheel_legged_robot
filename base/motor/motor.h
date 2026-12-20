/**
 ******************************************************************************
 * @file    motor.cpp/h
 * @brief   Motor control. 电机控制(G431 FOC速度直通)
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef MOTOR_H
#define MOTOR_H

#include "base/common/connect.h"

class Motor {
 public:
  typedef enum Mode {
    POWEROFF,  // 断电
    STOP,      // 停止
    INIT,      // 初始化
    WORKING,   // 工作
  } Mode_e;

  Motor();

  // Reset motor
  // 初始化/重置电机
  void reset(void);

  // Receive data callback, refresh connect status
  // 反馈信息接受回调，刷新连接状态
  void rxCallback(void);

  // Control(motorTask周期调用): 目标转速(dps)换算为下发转速(RPM)
  void handle(void);

  // 目标转速(dps), 速度直通下发
  float& targetSpeed(void) { return target_speed_; }
  // 轮速反馈(dps), 来自CAN反馈原始值
  float& realSpeed(void) { return motor_data_.rotate_speed; }
  // 下发给G431电机板的目标转速(RPM), 供0x101报文打包
  float targetRpm(void) const { return target_rpm_; }

 public:
  Connect connect_;
  Mode_e mode_=WORKING;

  struct MotorData {
    float rotate_speed;  // dps
  } motor_data_;

 private:
  float target_speed_;  // 目标转速(dps)
  float target_rpm_;    // 下发转速(RPM), 限幅±3000
};

#endif  // MOTOR_H
