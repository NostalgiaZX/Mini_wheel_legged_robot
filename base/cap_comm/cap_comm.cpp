/**
 ******************************************************************************
 * @file    cap_comm.cpp/h
 * @brief   Capacity communication(CAN). 超级电容通信(CAN)
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "base/cap_comm/cap_comm.h"
#include <string.h>
#include "base/referee_comm/referee_comm.h"
const uint32_t capacity_timeout = 1000;
extern RefereeComm referee;
CapComm::CapComm(CAN_HandleTypeDef* hcan)
    : connect_(capacity_timeout), hcan_(hcan) {}

void CapComm::handle(void) {
  connect_.check();
}
void CapComm::canTxMsg(void) {
  can_tx_header_.IDE = CAN_ID_STD;
  can_tx_header_.RTR = CAN_RTR_DATA;
  can_tx_header_.DLC = 8;
  can_tx_header_.StdId = board_id_;
  wireless_type_=referee.connect_.check()?wireless_type_:WirelessType::OFF;
  tx_msg_.is_wireless = wireless_type_==WirelessType::ON?0x01:0x00;
  memcpy(can_tx_data_, &tx_msg_, 8);
  // transmit
  HAL_CAN_AddTxMessage(hcan_, &can_tx_header_, can_tx_data_, &can_tx_mail_box_);
}

// Check CAN channel and id of received CAN message
// 校验接收信息的CAN通道和ID
bool CapComm::canRxMsgCheck(CAN_HandleTypeDef* hcan,
                            CAN_RxHeaderTypeDef rx_header) {
  return hcan == hcan_ && rx_header.StdId == capacity_id_;
}

// Receive feedback data message callback. Called in
// HAL_CAN_RxFifo0MsgPendingCallback()
// 电容信息接收回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
void CapComm::canRxMsgCallback(CAN_HandleTypeDef* hcan,
                               CAN_RxHeaderTypeDef rx_header,
                               uint8_t rx_data[8]) {
  memcpy(&rx_msg_, rx_data, 8);
  if (rx_msg_.cap_voltage & (0x01<<15)) {
    // 电容板上报的电压类型为电容板电压
    cap_voltage_ = static_cast<float>(rx_msg_.cap_voltage & 0x7FFF) / 32767.f * 32.f;
  }
  else {
    // 电容板上报的电压类型为无线充电电压
    wpt_voltage_ = static_cast<float>(rx_msg_.cap_voltage & 0x7FFF) / 32767.f * 80.f;
  }

  connect_.refresh();
}
