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
#include "app/wheel_legged_chassis.h"

extern WheelLeggedChassis chassis;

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

  if (rx_msg_.tof_distance_left != 0 && rx_msg_.tof_distance_right != 0) {
    // tof_distance_right_ = math::limit(rx_msg_.tof_distance_right * 0.001 +
    // tof_offset_,
    //                                 tof_distance_right_ -
    //                                 max_distance_change, tof_distance_right_
    //                                 + max_distance_change);
    // tof_distance_left_ = math::limit(rx_msg_.tof_distance_left * 0.001 +
    // tof_offset_,
    //                                tof_distance_left_ - max_distance_change,
    //                                tof_distance_left_ + max_distance_change);

    // float max_distance_change = max_distance_change_per_tick *
    //                             (HAL_GetTick() - connect_.lastTick()) *
    //                             0.001;

    float tolerate_k = 1.1f;
    float max_distance_change = fabs(chassis.x().s_dot) *
                                (HAL_GetTick() - connect_.lastTick()) * 0.001 *
                                tolerate_k;
    float max_angle_change = fabs(math::radps2dps(chassis.x().phi_dot)) *
                             (HAL_GetTick() - connect_.lastTick()) * 0.001f *
                             tolerate_k;

    tof_distance_right_ =
        rx_msg_.tof_distance_right * 0.001 + tof_offset_ + right_tof_offset_;
    tof_distance_left_ =
        rx_msg_.tof_distance_left * 0.001 + tof_offset_ + left_tof_offset_;

    // tof_distance_right_ = right_dis_filter_.update(tof_distance_right_ *
    // 1000) * 0.001; tof_distance_left_ =
    // left_dis_filter_.update(tof_distance_left_ * 1000) * 0.001;

    // mon = tof_distance_left_ - tof_distance_right_;
    error_distance_ = math::limit(tof_distance_left_ - tof_distance_right_,
                                  -tof_spacing, tof_spacing);
    // error_distance_ = dis_error_filter.update(error_distance_ * 1000) *
    // 0.001;

    // angle_ = math::limit(math::rad2deg(atanf(error_distance_ / tof_spacing)),
    //                      -45, 45);
    // angle_ = math::limit(angle_, angle_ - max_angle_change,
    //                      angle_ + max_angle_change);

    angle_ = math::limit(
        math::limit(math::rad2deg(atanf(error_distance_ / tof_spacing)), -45,
                    45),
        angle_ - max_angle_change, angle_ + max_angle_change);

    center_distance_ =
        math::limit((tof_distance_left_ + tof_distance_right_) / 2,
                    center_distance_ - max_distance_change,
                    center_distance_ + max_distance_change);
    // center_distance_ = (tof_distance_left_ + tof_distance_right_) / 2;

    // closest_distance_ = center_distance_ - wheel_base / 2 *
    // fabs(tanf(math::deg2rad(angle_)));
    closest_distance_ = math::limit(
        center_distance_ - wheel_base / 2 * fabs(tanf(math::deg2rad(angle_))),
        closest_distance_ - max_distance_change,
        closest_distance_ + max_distance_change);
    // mon = closest_distance_;
    // closest_distance_ =
    // closest_dis_filter_.update(closest_distance_*1000)*0.001;

    closest_distance_ = closest_distance_filter_.update(closest_distance_);

    connect_.refresh();
  }
}

void TOFComm::reset() {
  tof_distance_right_ =
      rx_msg_.tof_distance_right * 0.001 + tof_offset_ + right_tof_offset_;
  tof_distance_left_ =
      rx_msg_.tof_distance_left * 0.001 + tof_offset_ + left_tof_offset_;
  error_distance_ = math::limit(tof_distance_left_ - tof_distance_right_,
                                -tof_spacing, tof_spacing);
  angle_ =
      math::limit(math::rad2deg(atanf(error_distance_ / tof_spacing)), -45, 45);
  center_distance_ = (tof_distance_left_ + tof_distance_right_) / 2;
  closest_distance_ =
      center_distance_ - wheel_base / 2 * fabs(tanf(math::deg2rad(angle_)));
  closest_distance_filter_.reset(closest_distance_);
}

