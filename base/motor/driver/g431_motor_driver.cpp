/**
 ******************************************************************************
 * @file    g431_motor_driver.cpp/h
 * @brief   G431 FOC driver board motor driver. G431 FOC驱动板电机驱动
 ******************************************************************************
 */

#include "base/motor/driver/g431_motor_driver.h"
#include "base/common/math.h"

// Configure motor id(1/2). 配置电机id
void G431MotorDriver::idConfig(void) {
  for (int i = 0; i < 2; i++) {
    if (can1_motor_[i] != nullptr) {
      can1_motor_[i]->CANIdConfig(1, i + 1);
    }
    if (can2_motor_[i] != nullptr) {
      can2_motor_[i]->CANIdConfig(2, i + 1);
    }
  }
}

// Transmit control value package(StdId 0x101, 两电机目标转速(RPM)打包进同一帧).
// Called in canTask.
// 控制量打包发送，在CANTask中和其他CAN通信函数统一管理调用
void G431MotorDriver::canTxMsg(uint8_t can_channel) {
  Motor** can_motor;
  if (can_channel == 1) {
    hcan_ = &hcan1;
    can_motor = can1_motor_;
  } else if (can_channel == 2) {
    hcan_ = &hcan2;
    can_motor = can2_motor_;
  } else {
    return;
  }

  // Pack transmit message(little-endian float32, 电机板按小端解析无需转换).
  float target_speed_rpm[2] = {0, 0};
  for (int i = 0; i < 2; i++) {
    if (can_motor[i] != nullptr) {
      target_speed_rpm[i] = can_motor[i]->intensity_float_;
    }
  }
  memcpy(&can_tx_data_[0], &target_speed_rpm[0], sizeof(float));
  memcpy(&can_tx_data_[4], &target_speed_rpm[1], sizeof(float));

  can_tx_header_.IDE = CAN_ID_STD;
  can_tx_header_.RTR = CAN_RTR_DATA;
  can_tx_header_.DLC = 8;
  can_tx_header_.StdId = 0x101;
  HAL_CAN_AddTxMessage(hcan_, &can_tx_header_, can_tx_data_,
                       &can_tx_mail_box_);
}

// Check CAN channel and CAN message header id
// 校验CAN通道和ID
bool G431MotorDriver::canRxMsgCheck(CAN_HandleTypeDef* hcan,
                                    CAN_RxHeaderTypeDef rx_header) {
  return (hcan == &hcan1 || hcan == &hcan2) && rx_header.StdId >= 0x201 &&
         rx_header.StdId <= 0x202;
}

// Receive feedback data message callback. Called in
// HAL_CAN_RxFifo0MsgPendingCallback()
// 电机板反馈信息接收回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
void G431MotorDriver::canRxMsgCallback(CAN_HandleTypeDef* hcan,
                                       CAN_RxHeaderTypeDef rx_header,
                                       uint8_t rx_data[8]) {
  // Judge CAN message id
  // 判断CAN数据包id是否属于G431电机板id范围
  if (rx_header.StdId < 0x201 || rx_header.StdId > 0x202) {
    error_state_ = g431motor::ID_OUTRANGE;
    return;
  }

  // Select motor and raw data ptr according to pack id
  // 选择电机和原始数据结构体指针
  Motor** can_motor;
  uint8_t id = rx_header.StdId - 0x200;
  g431motor::RawData_t* raw_data;
  if (hcan == &hcan1) {
    can_motor = can1_motor_;
    raw_data = &can1_raw_data_[id - 1];
  } else if (hcan == &hcan2) {
    can_motor = can2_motor_;
    raw_data = &can2_raw_data_[id - 1];
  } else {
    return;
  }

  // Update raw data(little-endian float32, 与电机板一致无需转换)
  // 更新原始数据
  memcpy(&raw_data->position_rad, &rx_data[0], sizeof(float));
  memcpy(&raw_data->speed_radps, &rx_data[4], sizeof(float));

  // Get Motor entity's pointer(return if motor undefined)
  // 获取Motor对象指针
  if (can_motor[id - 1] == nullptr) {
    error_state_ = g431motor::MOTOR_UNDEFINED;
    return;
  }
  Motor* m = can_motor[id - 1];

  // Update motor feedback data (raw_data->motor_data)
  // 电机反馈数据更新 (raw_data->motor_data)
  // 电机板已完成多圈累加解算，位置连续无需增量解包装处理
  m->motor_data_.ecd_angle = math::rad2deg(raw_data->position_rad);
  m->motor_data_.angle = m->motor_data_.ecd_angle / m->ratio_;  // deg
  m->motor_data_.last_ecd_angle = m->motor_data_.ecd_angle;
  m->motor_data_.rotate_speed =
      math::radps2dps(raw_data->speed_radps) / m->ratio_;  // dps

  m->rxCallback();
  error_state_ = g431motor::NO_ERROR;
}
