/**
******************************************************************************
* @file    edge.cpp/h
* @brief   Edge detect and handle for balance chassis. 平衡底盘挡边检测与处理
* @author  Airman
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#ifndef WHEEL_LEGGED_ROBOT_2026_EDGE_H
#define WHEEL_LEGGED_ROBOT_2026_EDGE_H
#include <array>

#include "main.h"

class WheelLeggedChassis; // 前向声明，避免循环依赖

enum class EdgeState {
    OFF,
    DETECTING,
    HANDLING,
    COOLDOWN,
    DOWNCOOL
};



class Edge {
public:
  Edge();

  void init();
  void reset();

  void detect_on();
  void detect_off();

  EdgeState get_state() const;

  void fsm(WheelLeggedChassis& chassis);
  void reference(WheelLeggedChassis& chassis);   // 写 x_d_
  void controller(WheelLeggedChassis& chassis);  // 写控制量

  // 腿长参考（供 chassis::ReferenceLegLength 调用）
  float reference_leg_length(float base_length) const;

  // 挡边收腿力补偿（供 controller 调用，独立拆分）
  void compensate_leg_force(WheelLeggedChassis& chassis);

private:
  bool left_hit_edge(WheelLeggedChassis& chassis);
  bool right_hit_edge(WheelLeggedChassis& chassis);

  EdgeState left_state_;
  EdgeState right_state_;

  std::array<float, 20> left_wheel_speed_;
  std::array<float, 20> right_wheel_speed_;
  uint16_t wheel_speed_index_ = 0;
  bool detect_enabled_ = false;
  uint32_t left_handling_start_tick_ = 0;
  uint32_t right_handling_start_tick_ = 0;
  uint32_t left_cooldown_start_tick_ = 0;
  uint32_t right_cooldown_start_tick_ = 0;
  uint32_t left_downcool_start_tick_ = 0;
  uint32_t right_downcool_start_tick_ = 0;

  struct EdgeDetectParameter {
    int detect_time = 10;                 // ms
    float speed_decrease_threshold = 500.f; // deg/s
    float speed_min_threshold = 200.f;      // deg/s
    float leg_force_compensate = 300.f;   // N
    float leg_compensate_time = 25;       // ms
    float cooldown_time = 150;            // ms
    float downcool_time = 300;            // ms
  } param_;
};

#endif //WHEEL_LEGGED_ROBOT_2026_EDGE_H