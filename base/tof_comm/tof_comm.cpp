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
#
namespace {

constexpr uint32_t kTofTimeoutMs = 500U;
constexpr uint32_t kTofMeasurementCanId = 0x666U;
constexpr uint32_t kTofControlCanId = 0x667U;
constexpr uint32_t kTofMeasurementDlc = 8U;
constexpr uint32_t kTofControlDlc = 1U;
constexpr float kTofDistanceUnitMeters = 0.0001f;

struct TOF_RawData {
  uint16_t distance;
  uint16_t confidence;
};

uint16_t decodeUint16LE(const uint8_t* data) {
  return static_cast<uint16_t>(
      static_cast<uint16_t>(data[0]) |
      static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8U));
}

TOF_RawData decodeTOFRawData(const uint8_t* data) {
  TOF_RawData measurement{};
  measurement.distance = decodeUint16LE(data);
  measurement.confidence = decodeUint16LE(data + 2U);
  return measurement;
}

}  // namespace

TOFComm::TOFComm(CAN_HandleTypeDef* hcan)
    : connect_(kTofTimeoutMs), hcan_(hcan) {
  can_tx_header_.StdId = kTofControlCanId;
  can_tx_header_.ExtId = 0U;
  can_tx_header_.IDE = CAN_ID_STD;
  can_tx_header_.RTR = CAN_RTR_DATA;
  can_tx_header_.DLC = kTofControlDlc;
  can_tx_header_.TransmitGlobalTime = DISABLE;
}

void TOFComm::setTof(const bool tof_activated) {
  if (tof_command_initialized_ && tof_activated_ == tof_activated) return;

  tof_activated_ = tof_activated;
  tof_command_ = tof_activated ? 0x01U : 0x00U;
  tof_tx_pending_ = true;
  tof_command_initialized_ = true;
}

// Transmit data to tof
// 向tof发送数据
void TOFComm::canTxMsg(void) {
  if (!tof_tx_pending_) return;

  const uint8_t tof_command = tof_command_;
  can_tx_data_[0] = tof_command;

  // transmit
  if (HAL_CAN_AddTxMessage(hcan_, &can_tx_header_, can_tx_data_,
                           &can_tx_mail_box_) == HAL_OK &&
      tof_command_ == tof_command) {
    tof_tx_pending_ = false;
  }
}

// Check CAN channel and id of received CAN message
// 校验接收信息的CAN通道和ID
bool TOFComm::canRxMsgCheck(const CAN_HandleTypeDef* hcan,
                            const CAN_RxHeaderTypeDef& rx_header) const {
  return hcan == hcan_ && rx_header.IDE == CAN_ID_STD &&
         rx_header.RTR == CAN_RTR_DATA &&
         rx_header.StdId == kTofMeasurementCanId &&
         rx_header.DLC == kTofMeasurementDlc;
}

// Receive feedback data message callback. Called in
// HAL_CAN_RxFifo0MsgPendingCallback()
// tof信息接收回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
void TOFComm::canRxMsgCallback(CAN_HandleTypeDef* hcan,
                               const CAN_RxHeaderTypeDef& rx_header,
                               const uint8_t rx_data[8]) {
  if (!canRxMsgCheck(hcan, rx_header)) return;

  const TOF_RawData left_raw_data = decodeTOFRawData(rx_data);
  const TOF_RawData right_raw_data =
      decodeTOFRawData(rx_data + 4U);

  rx_msg_.tof_distance_right = left_raw_data.distance;
  rx_msg_.tof_confidence_right = left_raw_data.confidence;
  rx_msg_.tof_distance_left = right_raw_data.distance;
  rx_msg_.tof_confidence_left = right_raw_data.confidence;

  tof_distance_left_m =
      static_cast<float>(rx_msg_.tof_distance_left) * kTofDistanceUnitMeters;
  tof_distance_right_m =
      static_cast<float>(rx_msg_.tof_distance_right) * kTofDistanceUnitMeters;

  // 接收到0表示断连, 不刷新
  if (rx_msg_.tof_distance_left != 0U ||
      rx_msg_.tof_distance_right != 0U) {
    connect_.refresh();
    has_new_data_ = true;
  }
}
