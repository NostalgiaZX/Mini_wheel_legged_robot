//
// Created by 81301 on 2025/2/21.
//

#include "tof.h"

void TOF::TOFCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                      uint8_t* rx_data) {
  if (rx_header.StdId != 0x666) {
    return;
  }

  // rx_data[0] 右侧距离低8位 rx_data[1] 右侧距离高8位
  uint16_t dis_temp = 0;
  dis_temp = (uint16_t)(rx_data[0] | rx_data[1] << 8);  // 单位mm
  distance_right_ = dis_temp * 0.001;                   // 单位m
  // rx_data[2] 左侧距离低8位 rx_data[3] 左侧距离高8位
  dis_temp = (uint16_t)(rx_data[2] | rx_data[3] << 8);  // 单位mm
  distance_left_ = dis_temp * 0.001;                    // 单位m

  connect_.refresh();
}
