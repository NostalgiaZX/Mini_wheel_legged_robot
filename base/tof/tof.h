//
// Created by 81301 on 2025/2/21.
//

#ifndef TOF_H
#define TOF_H

#include "base/common/connect.h"
#include "usart.h"

class TOF {
 public:
  TOF() : connect_(100), distance_right_(0), distance_left_(0){};

  void TOFCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                   uint8_t* rx_data);

  float distance_right() const { return distance_right_; }
  float distance_left() const { return distance_left_; }

 public:
  // connect state TOF连接状态
  Connect connect_;

 private:
  // 单位 m
  float distance_right_;
  float distance_left_;
};

#endif  // TOF_H
