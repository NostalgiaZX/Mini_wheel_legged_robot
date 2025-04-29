/**
******************************************************************************
* @file    tof_comm.cpp/h
* @brief   TOF communication(CAN). TOF测距通信(CAN)
******************************************************************************
* Copyright (c) 2023 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#ifndef TOF_COMM_H
#define TOF_COMM_H

#include "base/common/connect.h"
#include "can.h"

class TOFComm {
 public:
  TOFComm(CAN_HandleTypeDef* hcan);

  void canTxMsg(void);

  bool canRxMsgCheck(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header);

  void canRxMsgCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                        uint8_t rx_data[8]);

 public:
  // connect state TOF连接状态
  Connect connect_;

  // board to tof
  struct TxMsg {
    uint8_t reserve[8];
  } tx_msg_;

  // tof to board
  struct RxMsg {
    uint16_t tof_distance_right;
    uint16_t tof_distance_left;
    uint8_t reserve[4];
  } __packed rx_msg_;

 private:
  CAN_HandleTypeDef* hcan_;
  CAN_TxHeaderTypeDef can_tx_header_;
  uint8_t can_tx_data_[8];
  uint32_t can_tx_mail_box_;

  const uint16_t tof_id_ = 0x666;
  const uint16_t board_id_ = 0x667;
};

#endif  // TOF_COMM_H
