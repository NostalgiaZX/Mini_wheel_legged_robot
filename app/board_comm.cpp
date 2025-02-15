/**
 ******************************************************************************
 * @file    board_comm.cpp/h
 * @brief   Board communication(CAN). 板间通信(CAN)
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/board_comm.h"
#include <string.h>
#include "app/imu_monitor.h"

const uint32_t board_comm_timeout = 50;

BoardComm::BoardComm(CAN_HandleTypeDef* hcan)
    : connect_(board_comm_timeout), hcan_(hcan) {}

void BoardComm::handle(void) {
  connect_.check();
}

// Transmit data
// 发送数据
void BoardComm::canTxMsg(void) {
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
bool BoardComm::canRxMsgCheck(CAN_HandleTypeDef* hcan,
                              CAN_RxHeaderTypeDef rx_header) {
  return hcan == hcan_ && (rx_header.StdId == board_comm_id_base_ + 1 ||
                           rx_header.StdId == board_comm_id_base_ + 2);
}

// Receive feedback data message callback. Called in
// HAL_CAN_RxFifo0MsgPendingCallback()
// CAN接收回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
void BoardComm::canRxMsgCallback(CAN_HandleTypeDef* hcan,
                                 CAN_RxHeaderTypeDef rx_header,
                                 uint8_t rx_data[8]) {
  uint8_t id = rx_header.StdId - board_comm_id_base_;

  memcpy(&imu_data_pack_[id - 1], rx_data, 8);
  connect_.refresh();

  // 陀螺仪数据
  gimbal_imu.yaw() = imu_data_pack_[0].angle;
  gimbal_imu.wzWorld() = imu_data_pack_[0].speed;
  gimbal_imu.pitch() = imu_data_pack_[1].angle;
  gimbal_imu.wySensor() = imu_data_pack_[1].speed;
}