//
// Created by 81301 on 2025/2/21.
//

#include "tof.h"
// volatile float distance_monitor = 0;
void TOF::TOFCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                      uint8_t* rx_data) {
  if (rx_header.StdId != 0x666) {
    return;
  }

  // rx_data[0] 右侧距离低8位 rx_data[1] 右侧距离高8位
  uint16_t dis_temp = 0;
  dis_temp = (uint16_t)(rx_data[0] | rx_data[1] << 8);  // 单位mm
  distance_right_ = dis_temp * 0.001;                   // 单位m

  dis_temp = 0;
  // rx_data[2] 左侧距离低8位 rx_data[3] 左侧距离高8位
  dis_temp = (uint16_t)(rx_data[2] | rx_data[3] << 8);  // 单位mm
  distance_left_ = dis_temp * 0.001;                    // 单位m
  // distance_monitor = distance_closest();
  if (distance_left_ != 0 && distance_right_ != 0) {
    angle_ =
        math::rad2deg(atanf((distance_left_ - distance_right_) / TOF_SPACING));
  } else {
    angle_ = 0;
  }
  distance_closest_ = (distance_left_ + distance_right_) / 2 + tof_offset_ -
                      WHEEL_BASE / 2 * fabs(tanf(math::deg2rad(angle_)));

  connect_.refresh();
}

float TOF::angle() {
  // 计算角度，单位度
  // if (distance_left_ != 0 && distance_right_ != 0) {
  //   angle_ = math::rad2deg(
  //       atanf((distance_left() - distance_right()) / TOF_SPACING));
  // } else {
  //   angle_ = 0;
  // }
  return angle_;
}

float TOF::distance_closest() {
  // distance_closest_ = (distance_left() + distance_right()) / 2 + tof_offset_
  // -
  //                     WHEEL_BASE / 2 * fabs(tanf(math::deg2rad(angle())));
  return distance_closest_;
}
