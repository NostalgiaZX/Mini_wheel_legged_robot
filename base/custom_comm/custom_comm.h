//
// Created by 流苏 on 2026/5/28.
//

#ifndef WHEEL_LEGGED_ROBOT_2026_CUSTOM_COMM_H
#define WHEEL_LEGGED_ROBOT_2026_CUSTOM_COMM_H


#include "base/common/connect.h"
#include "can.h"

class CustomComm {
public:
  CustomComm(CAN_HandleTypeDef* hcan);

  bool canRxMsgCheck(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header);

  void canRxMsgCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                        uint8_t rx_data[8]);
  void SyncUIData();

public:
  // connect state 自定义客户端/图传键鼠连接状态
  Connect connect_;

  // vt to board
  struct RxMsg {
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    bool mouse_l;
    bool mouse_r;
    bool mouse_m;
    uint16_t key;
  } rx_msg_;

  bool has_new_data_ = false;

private:
  int16_t unpackMouseZ(uint16_t packed_z_button);

private:
  CAN_HandleTypeDef* hcan_;

  const uint16_t custom_id_ = 0x660;
  uint32_t last_tick = 0;
};



#endif //WHEEL_LEGGED_ROBOT_2026_CUSTOM_COMM_H