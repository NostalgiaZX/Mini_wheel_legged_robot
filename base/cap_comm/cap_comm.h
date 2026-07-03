/**
 ******************************************************************************
 * @file    cap_comm.cpp/h
 * @brief   Capacity communication(CAN). 超级电容通信(CAN)
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef CAP_COMM_H
#define CAP_COMM_H

#include "app/_robot_switch.h"
#include "base/common/connect.h"
#include "can.h"

class CapComm {
 public:
  CapComm(CAN_HandleTypeDef* hcan);

  void handle(void);

  // Transmit data to capacity
  // 向电容控制板发送数据
  void canTxMsg(void);

  // Check CAN channel and id of received CAN message
  // 校验接收信息的CAN通道和ID
  bool canRxMsgCheck(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header);

  // Receive feedback data message callback. Called in
  // HAL_CAN_RxFifo0MsgPendingCallback()
  // 电容信息接收回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
  void canRxMsgCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                        uint8_t rx_data[8]);

 public:
  Connect connect_;

  // board to capacity
  struct TxMsg {
    uint8_t is_wireless;
    uint8_t reserve[7];
  } tx_msg_;
  enum class WirelessType {
    ON,
    OFF,
  };
  enum class VoltageType {
    CAP_VOLTAGE,
    WPT_VOLTAGE,
  };
  WirelessType wireless_type_=WirelessType::OFF;
  VoltageType voltage_type_=VoltageType::CAP_VOLTAGE;
  // capacity to board
  struct RxMsg {
    uint16_t input_voltage;  // 电管chassis通道电压(mV)
    uint16_t cap_voltage;    // 电容组电压(mV)
    float chassis_power;     // 电管chassis通道功率
  } rx_msg_;

 private:
  CAN_HandleTypeDef* hcan_;
  CAN_TxHeaderTypeDef can_tx_header_;
  uint8_t can_tx_data_[8];
  uint32_t can_tx_mail_box_;
#if ROBOT_NATIONAL_SILVER
  const uint16_t capacity_id_ = 0x103;
#elif ROBOT_NATIONAL_BLACK
  const uint16_t capacity_id_ = 0x103;
#elif ROBOT_NATIONAL_GOLD
  const uint16_t capacity_id_ = 0x103;
#elif ROBOT_LEAGUE_HERO
  const uint16_t capacity_id_ = 0x103;
#endif
  const uint16_t board_id_ = 0x302;
  float input_current_;
};

#endif  // CAP_COMM_H
