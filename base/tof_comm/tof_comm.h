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

#include <math.h>
#include "base/common/connect.h"
#include "base/common/filter.h"
#include "base/common/math.h"
#include "can.h"

class TOFComm {
 public:
  TOFComm(CAN_HandleTypeDef* hcan);

  void canTxMsg(void);

  bool canRxMsgCheck(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header);

  void canRxMsgCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                        uint8_t rx_data[8]);

  float tof_distance_right() const { return tof_distance_right_; }
  float tof_distance_left() const { return tof_distance_left_; }
  float center_distance() const { return center_distance_; }
  float closest_distance() const { return closest_distance_; }
  float angle() const { return angle_; }

  void reset();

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

  // filter
  // MedianFilter right_dis_filter_{10};
  // MedianFilter left_dis_filter_{10};
  // MedianFilter closest_dis_filter_{3};
  // MedianFilter dis_error_filter{10};
  // LowPassFilter closest_distance_filter_{0.69};  // TODO: 调整滤波系数
  LowPassFilter closest_distance_filter_{0.88};
  // no: 0.9 0.8
  // yes:
  // LowPassFilter dis_error_filter{0.1};

  // 单位 m
  float tof_distance_right_;  // 右侧tof测距
  float tof_distance_left_;   // 左侧tof测距
  float center_distance_;     // 底盘中心距离
  float closest_distance_;    // 底盘离台阶最近距离
  float error_distance_;      // 左右tof测距差值

  // 单位 度
  float angle_;  // 台阶法向与底盘前进方向的夹角

  // 单位 m
  const float tof_spacing = 0.175f;  // tof间距，单位m
  const float wheel_base = 0.475f;   // 轮距，单位m

  // tof测量的距离加offset等于底盘中心的距离
  const float tof_offset_ = 0.225f;       // tof离车中心的距离(靠前)
  const float left_tof_offset_ = 0.02f;   // 左tof偏小
  const float right_tof_offset_ = 0.023;  // 右tof偏小

  const uint8_t max_distance_change_per_tick =
      3;  // mm per ms, equivalent to max speed

  const uint16_t tof_id_ = 0x666;
  const uint16_t board_id_ = 0x667;
};

#endif  // TOF_H
