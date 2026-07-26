/**
******************************************************************************
* @file    imu_comm.cpp/h
* @brief   Imu board communication(CAN). 板间通信(CAN)
******************************************************************************
* Copyright (c) 2023 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#include "base/imu/imu_comm.h"
#include "base/imu/driver/bmi088.h"
#include <string.h>
#include "app/imu_monitor.h"

 const uint32_t imu_comm_timeout = 165;

ImuComm::ImuComm(CAN_HandleTypeDef* hcan)
   : connect_(imu_comm_timeout), hcan_(hcan) {}

void ImuComm::handle(void) {
 connect_.check();
}

// Transmit data
// 发送数据
void ImuComm::canTxMsg(void) {
 can_tx_header_.IDE = CAN_ID_STD;
 can_tx_header_.RTR = CAN_RTR_DATA;
 can_tx_header_.DLC = 8;
 can_tx_header_.StdId = master_id_;
 memcpy(can_tx_data_, &tx_msg_, 8);
 // transmit
 HAL_CAN_AddTxMessage(hcan_, &can_tx_header_, can_tx_data_, &can_tx_mail_box_);
}

// Check CAN channel and id of received CAN message
// 校验接收信息的CAN通道和ID
bool ImuComm::canRxMsgCheck(CAN_HandleTypeDef* hcan,
                             CAN_RxHeaderTypeDef rx_header) {
 return hcan == hcan_ && (rx_header.StdId - imu_comm_id_base_) > 0 &&
                         (rx_header.StdId - imu_comm_id_base_) < 3 ;
}

// Receive feedback data message callback. Called in
// HAL_CAN_RxFifo0MsgPendingCallback()
// CAN接收回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
void ImuComm::canRxMsgCallback(CAN_HandleTypeDef* hcan,
                                CAN_RxHeaderTypeDef rx_header,
                                uint8_t rx_data[8]) {
  uint8_t id = rx_header.StdId - imu_comm_id_base_;
  connect_.refresh();
  // 加速度计数据
  if (id == 1) {
    memcpy(acc_raw_data, rx_data, 8);
    camera_imu.raw_data_.accel[0] = (int16_t)((acc_raw_data[1] << 8) | acc_raw_data[0]) * BMI088_ACCEL_3G_SEN;
    camera_imu.raw_data_.accel[1] = (int16_t)((acc_raw_data[3] << 8) | acc_raw_data[2]) * BMI088_ACCEL_3G_SEN;
    camera_imu.raw_data_.accel[2] = (int16_t)((acc_raw_data[5] << 8) | acc_raw_data[4]) * BMI088_ACCEL_3G_SEN;
  }
  // 陀螺仪数据
  else if (id == 2) {
    memcpy(gyro_raw_data, rx_data, 8);
    camera_imu.raw_data_.gyro[0] = (int16_t)((gyro_raw_data[1] << 8) | gyro_raw_data[0]) * BMI088_GYRO_2000_SEN;
    camera_imu.raw_data_.gyro[1] = (int16_t)((gyro_raw_data[3] << 8) | gyro_raw_data[2]) * BMI088_GYRO_2000_SEN;
    camera_imu.raw_data_.gyro[2] = (int16_t)((gyro_raw_data[5] << 8) | gyro_raw_data[4]) * BMI088_GYRO_2000_SEN;
  }
  camera_imu.data_ready_ = true;
}