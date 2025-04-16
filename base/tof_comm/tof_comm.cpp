/**
******************************************************************************
* @file    tof_comm.cpp/h
* @brief   TOF communication(CAN). TOF测距通信(CAN)
******************************************************************************
* Copyright (c) 2023 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#include "base/tof_comm/tof_comm.h"
#include <string.h>

const uint32_t tof_timeout = 500;

TOFComm::TOFComm(CAN_HandleTypeDef* hcan)
    : connect_(tof_timeout), hcan_(hcan) {}

// Transmit data to tof
// 向tof发送数据
void TOFComm::canTxMsg(void) {
  can_tx_header_.IDE = CAN_ID_STD;
  can_tx_header_.RTR = CAN_RTR_DATA;
  can_tx_header_.DLC = 8;
  can_tx_header_.StdId = board_id_;
  memcpy(can_tx_data_, &tx_msg_, 8);
  // transmit
  HAL_CAN_AddTxMessage(hcan_, &can_tx_header_, can_tx_data_, &can_tx_mail_box_);
}

// Check CAN channel and id of received CAN message
// 校验接收信息的CAN通道和ID
bool TOFComm::canRxMsgCheck(CAN_HandleTypeDef* hcan,
                            CAN_RxHeaderTypeDef rx_header) {
  return hcan == hcan_ && rx_header.StdId == tof_id_;
}

// Receive feedback data message callback. Called in
// HAL_CAN_RxFifo0MsgPendingCallback()
// tof信息接收回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
void TOFComm::canRxMsgCallback(CAN_HandleTypeDef* hcan,
                               CAN_RxHeaderTypeDef rx_header,
                               uint8_t rx_data[8]) {
  memcpy(&rx_msg_, rx_data, 8);

  // tof_distance_right_ = rx_msg_.tof_distance_right * 0.001;  // 单位m
  // tof_distance_left_ = rx_msg_.tof_distance_left * 0.001;    // 单位m

  float max_distance_change = max_distance_change_per_tick *
                              (HAL_GetTick() - connect_.lastTick()) * 0.001;

  tof_distance_right_ = math::limit(rx_msg_.tof_distance_right * 0.001,
                                    tof_distance_right_ - max_distance_change,
                                    tof_distance_right_ + max_distance_change);
  tof_distance_left_ = math::limit(rx_msg_.tof_distance_left * 0.001,
                                   tof_distance_left_ - max_distance_change,
                                   tof_distance_left_ + max_distance_change);

  if (tof_distance_left_ != 0 && tof_distance_right_ != 0) {
    angle_ = math::rad2deg(
        atanf((tof_distance_left_ - tof_distance_right_) / tof_spacing));
    center_distance_ =
        (tof_distance_left_ + tof_distance_right_) / 2 + tof_offset_;
    closest_distance_ =
        center_distance_ - wheel_base / 2 * fabs(tanf(math::deg2rad(angle_)));
  }

  connect_.refresh();
}
