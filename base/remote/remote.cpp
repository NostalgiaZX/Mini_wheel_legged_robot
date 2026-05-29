/**
 ******************************************************************************
 * @file    remote.cpp/h
 * @brief   Remote control. 遥控器
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "base/remote/remote.h"
#include "base/custom_comm/custom_comm.h"
#include <string.h>
extern CustomComm custom_comm;
// max time to wait for connect(ms)
const uint32_t rc_connect_timeout = 100;

const int16_t rc_ch_offset = 1024;
const int16_t rc_ch_min = 364;   // -660
const int16_t rc_ch_max = 1684;  // 660

static RCKey ConvertCustomKeyToRCKey(uint16_t custom_key) {
  RCKey key = 0;

  if (custom_key & (1u << 0))  key |= KEY_W;
  if (custom_key & (1u << 1))  key |= KEY_S;
  if (custom_key & (1u << 2))  key |= KEY_A;
  if (custom_key & (1u << 3))  key |= KEY_D;
  if (custom_key & (1u << 4))  key |= KEY_SHIFT;
  if (custom_key & (1u << 5))  key |= KEY_CTRL;
  if (custom_key & (1u << 6))  key |= KEY_Q;
  if (custom_key & (1u << 7))  key |= KEY_E;
  if (custom_key & (1u << 8))  key |= KEY_R;
  if (custom_key & (1u << 9))  key |= KEY_F;
  if (custom_key & (1u << 10)) key |= KEY_G;
  if (custom_key & (1u << 11)) key |= KEY_Z;
  if (custom_key & (1u << 12)) key |= KEY_X;
  if (custom_key & (1u << 13)) key |= KEY_C;
  if (custom_key & (1u << 14)) key |= KEY_V;
  if (custom_key & (1u << 15)) key |= KEY_B;

  return key;
}
void RC::handleCustomKeyboardMouse(void) {
  mouse_.x = custom_comm.rx_msg_.mouse_x;
  mouse_.y = custom_comm.rx_msg_.mouse_y;
  mouse_.z = custom_comm.rx_msg_.mouse_z;

  mouse_.press_l = custom_comm.rx_msg_.mouse_l;
  mouse_.press_r = custom_comm.rx_msg_.mouse_r;

  key_ = ConvertCustomKeyToRCKey(custom_comm.rx_msg_.key);

  // 让 control.cpp 进入原来的键鼠档：左下右中


  // 图传键鼠没有摇杆/拨轮，清零避免旧遥控器残留


  connect_.refresh();
}
RC::RC(UART_HandleTypeDef* huart)
    : huart_(huart), connect_(rc_connect_timeout) {
  rx_len_ = 0;
  switch_.l = DOWN;
  switch_.r = DOWN;
}

// Start UART(SBUS) receive. 打开UART接收
void RC::init(void) {
  rx_len_ = 0;
  reset();
  if (huart_ != nullptr) {
    __HAL_UART_ENABLE_IT(huart_, UART_IT_IDLE);
    HAL_UART_Receive_DMA(huart_, rx_buf_, 1);
  }
}

// Reset RC data. 重置遥控器数据
void RC::reset(void) {
  rc_raw_.ch[0] = 0;
  rc_raw_.ch[1] = 0;
  rc_raw_.ch[2] = 0;
  rc_raw_.ch[3] = 0;
  rc_raw_.s[0] = 0;
  rc_raw_.s[1] = 0;
  mouse_.x = 0;
  mouse_.y = 0;
  mouse_.z = 0;
  mouse_.press_l = false;
  mouse_.press_r = false;
  key_ = 0;
  rc_raw_.ch[4] = 0;

  channel_.r_row = 0;
  channel_.r_col = 0;
  channel_.l_row = 0;
  channel_.l_col = 0;
  channel_.dial_wheel = 0;
}

// Unpack data. 数据解包
void RC::handle(void) {
  // Check connection

  if (!connect_.check()) {
    reset();
    return;
  }

  // Unpack data. 数据解包
  rc_raw_.ch[0] = (rx_data_[0] | rx_data_[1] << 8) & 0x07ff;       // Channel 0
  rc_raw_.ch[1] = (rx_data_[1] >> 3 | rx_data_[2] << 5) & 0x07ff;  // Channel 1
  rc_raw_.ch[2] = (rx_data_[2] >> 6 | rx_data_[3] << 2 | rx_data_[4] << 10) &
                  0x07ff;                                          // Channel 2
  rc_raw_.ch[3] = (rx_data_[4] >> 1 | rx_data_[5] << 7) & 0x07ff;  // Channel 3
  rc_raw_.s[0] = (rx_data_[5] >> 4 & 0x0003);        // Switch left
  rc_raw_.s[1] = (rx_data_[5] >> 4 & 0x000C) >> 2;   // Switch right

  if (custom_comm.connect_.check()) {
    handleCustomKeyboardMouse();
  }
  else {
    mouse_.x = rx_data_[6] | rx_data_[7] << 8;         // Mouse X axis
    mouse_.y = rx_data_[8] | rx_data_[9] << 8;         // Mouse Y axis
    mouse_.z = rx_data_[10] | rx_data_[11] << 8;       // Mouse Z axis
    mouse_.press_l = (rx_data_[12] != 0);              // Mouse left pressed
    mouse_.press_r = (rx_data_[13] != 0);              // Mouse right pressed
    key_ = rx_data_[14] | rx_data_[15] << 8; // Keyboard
  }
  rc_raw_.ch[4] = rx_data_[16] | rx_data_[17] << 8;  // Dial wheel

  channel_.r_row = rc_raw_.ch[0] - rc_ch_offset;
  channel_.r_col = rc_raw_.ch[1] - rc_ch_offset;
  channel_.l_row = rc_raw_.ch[2] - rc_ch_offset;
  channel_.l_col = rc_raw_.ch[3] - rc_ch_offset;
  channel_.dial_wheel = rc_raw_.ch[4] - rc_ch_offset;
  if (rc_raw_.s[0] == 1) {
    switch_.r = UP;
  } else if (rc_raw_.s[0] == 2) {
    switch_.r = DOWN;
  } else if (rc_raw_.s[0] == 3) {
    switch_.r = MID;
  }
  if (rc_raw_.s[1] == 1) {
    switch_.l = UP;
  } else if (rc_raw_.s[1] == 2) {
    switch_.l = DOWN;
  } else if (rc_raw_.s[1] == 3) {
    switch_.l = MID;
  }
}

// Update connect status, restart UART(SBUS) receive.
// 更新连接状态，重新打开UART(SBUS)接收
void RC::rxCallback(void) {
  rx_len_++;
  if (huart_ != nullptr) {
    HAL_UART_Receive_DMA(huart_, rx_buf_ + rx_len_, 1);
  }
}

// Idle callback, update connect status.
// 空闲中断，判断数据长度，更新连接状态，重新打开UART(SBUS)接收
void RC::idleCallback(void) {
  // Check frame length. 判断帧数据长度
  if (rx_len_ >= RC_FRAME_LEN) {
    connect_.refresh();
    memcpy(rx_data_, rx_buf_ + rx_len_ - RC_FRAME_LEN, RC_FRAME_LEN);
  }
  rx_len_ = 0;
  if (huart_ != nullptr) {
    HAL_UART_AbortReceive(huart_);
    HAL_UART_Receive_DMA(huart_, rx_buf_, 1);
  }
}
