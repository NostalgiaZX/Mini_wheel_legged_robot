//
// Created by 流苏 on 2026/5/28.
#include "base/custom_comm/custom_comm.h"
#include <string.h>
const uint32_t custom_timeout = 100;

CustomComm::CustomComm(CAN_HandleTypeDef* hcan)
    : connect_(custom_timeout), hcan_(hcan) {}

// Check CAN channel and id of received CAN message
// 校验接收信息的 CAN 通道和 ID
bool CustomComm::canRxMsgCheck(CAN_HandleTypeDef* hcan,
                               CAN_RxHeaderTypeDef rx_header) {
  return hcan == hcan_ && rx_header.StdId == custom_id_;
}

// 13-bit signed mouse_z/8 -> int16 mouse_z
int16_t CustomComm::unpackMouseZ(uint16_t packed_z_button) {
  int16_t mouse_z_div8 = packed_z_button & 0x1FFF;

  // 13-bit 符号扩展
  if (mouse_z_div8 & 0x1000) {
    mouse_z_div8 |= 0xE000;
  }

  return mouse_z_div8 * 8;
}

// Receive feedback data message callback. Called in
// HAL_CAN_RxFifo0MsgPendingCallback()
// 自定义客户端键鼠信息接收回调，在 HAL_CAN_RxFifo0MsgPendingCallback 中调用
void CustomComm::canRxMsgCallback(CAN_HandleTypeDef* hcan,
                                  CAN_RxHeaderTypeDef rx_header,
                                  uint8_t rx_data[8]) {
  rx_msg_.mouse_x = static_cast<int16_t>(
      static_cast<uint16_t>(rx_data[0]) |
      (static_cast<uint16_t>(rx_data[1]) << 8));

  rx_msg_.mouse_y = static_cast<int16_t>(
      static_cast<uint16_t>(rx_data[2]) |
      (static_cast<uint16_t>(rx_data[3]) << 8));

  uint16_t packed_z_button =
      static_cast<uint16_t>(rx_data[4]) |
      (static_cast<uint16_t>(rx_data[5]) << 8);

  rx_msg_.mouse_z = unpackMouseZ(packed_z_button);

  rx_msg_.mouse_l = packed_z_button & (1u << 13);
  rx_msg_.mouse_r = packed_z_button & (1u << 14);
  rx_msg_.mouse_m = packed_z_button & (1u << 15);

  rx_msg_.key = static_cast<uint16_t>(rx_data[6]) |
                (static_cast<uint16_t>(rx_data[7]) << 8);

  connect_.refresh();
  has_new_data_ = true;
}