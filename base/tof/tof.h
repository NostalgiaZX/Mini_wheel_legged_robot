//
// Created by 81301 on 2025/2/21.
//

#ifndef TOF_H
#define TOF_H

#include <math.h>
#include "base/common/connect.h"
#include "base/common/math.h"
#include "usart.h"

#define TOF_SPACING 0.175f  // tof间距，单位m
#define WHEEL_BASE 0.475f   // 轮距，单位m

class TOF {
 public:
  TOF()
      : connect_(100),
        distance_right_(0),
        distance_left_(0),
        distance_closest_(0),
        angle_(0){};

  void TOFCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                   uint8_t* rx_data);

  float distance_right() const { return distance_right_; }
  float distance_left() const { return distance_left_; }
  float distance_closest();
  float angle();

 public:
  // connect state TOF连接状态
  Connect connect_;

 private:
  // 单位 m
  float distance_right_;
  float distance_left_;
  float distance_closest_;

  // 单位 度
  float angle_;

  // 单位 m
  const float tof_offset_ =
      -0.02f + 0.225f;  // tof的偏移量(偏大) + tof离车中心的距离(靠前)
};

#endif  // TOF_H
