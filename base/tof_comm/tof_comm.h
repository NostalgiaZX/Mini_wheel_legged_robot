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

#include <stdint.h>

#include "base/common/connect.h"
#include "can.h"

class TOFComm {
public:
  explicit TOFComm(CAN_HandleTypeDef* hcan);

  void canTxMsg(void);

  bool canRxMsgCheck(const CAN_HandleTypeDef* hcan,
                     const CAN_RxHeaderTypeDef& rx_header) const;

  void canRxMsgCallback(CAN_HandleTypeDef* hcan,
                        const CAN_RxHeaderTypeDef& rx_header,
                        const uint8_t rx_data[8]);

  void setTof(bool tof_activated);

public:
  // connect state TOF连接状态
  Connect connect_;

  // tof to board. Distance unit: 0.1 mm.
  // Current wiring maps USART1 to right and USART2 to left.
  struct RxMsg {
    uint16_t tof_distance_right;
    uint16_t tof_confidence_right;
    uint16_t tof_distance_left;
    uint16_t tof_confidence_left;
  } rx_msg_ = {};

  float tof_distance_left_m = 0.f;
  float tof_distance_right_m = 0.f;

  // 新一帧 TOF 数据到达标志，由 canRxMsgCallback() 在 CAN ISR 置位，
  // 由消费者(WheelLeggedChassis::TofData::handle())读取后清零。
  // 用于在 1kHz 的控制周期里区分"预测步"和"测量修正步"。
  volatile bool has_new_data_ = false;

private:
  CAN_HandleTypeDef* hcan_;
  CAN_TxHeaderTypeDef can_tx_header_ = {};
  uint8_t can_tx_data_[8] = {};
  uint32_t can_tx_mail_box_ = 0U;

  volatile bool tof_activated_ = false;
  volatile bool tof_tx_pending_ = false;
  volatile bool tof_command_initialized_ = false;
  volatile uint8_t tof_command_ = 0U;
};

#endif  // TOF_COMM_H
