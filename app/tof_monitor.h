/**
 ******************************************************************************
 * @file    tof_monitor.cpp/h
 * @brief   TOF data processing and activation control.
 ******************************************************************************
 * Copyright (c) 2026 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef TOF_MONITOR_H
#define TOF_MONITOR_H

#include <stdint.h>

#include "app/_robot_switch.h"
#include "base/common/filter.h"
#include "base/common/math.h"
#include "base/remote/remote.h"
#include "base/tof_comm/tof_comm.h"

class TofMonitor {
 public:
  void updateActivation(const RC& rc, TOFComm* tof_comm);
  void handle(float s_dot, float phi_dot, TOFComm* tof_comm, float height,
              float theta_b, uint8_t target);
  void reset(TOFComm* tof_comm, float theta_b);

  bool IsTofAvailable(uint8_t& reject_count, float new_dis, bool working_flag,
                      bool& need_reset);
  bool IsSideValid(float dis, uint16_t confidence) const;

 public:
  // true when tof data need to be reset
  bool reset_flag = false;
  bool tof_left_working_flag = true;
  bool tof_right_working_flag = true;
  bool data_available_flag = false;
  // 单位 m
  float left_dis;
  float right_dis;
  float error_dis;
  float center_dis;
  float closet_dis;
  uint8_t left_reject_count = 0;
  uint8_t right_reject_count = 0;
  bool left_data_available_flag = false;
  bool right_data_available_flag = false;
  // filter
  LowPassFilter closest_dis_filter{0.88};
  float tolerate_k = 1.1f;  // 变化率系数
  float tof_error_distance_max = 5.5f; //VL53L4CX检测到的距离误差较大时，认为tof失效时返回的数据
  float tof_error_distance_min = 0.4f; // tof测距最小值，低于此值不会触发跳跃
  uint16_t tof_error_confidence_min = 960; // tof测距最小置信度，低于此值不会认为数据正确
  float tof_max_difference = 0.5f;
  // 单位 度
  float angle;  // 台阶法向与底盘前进方向的夹角

  struct {
    const float delta_yaw = 17.f;  // 云台与底盘的角度差
  } jump_abort_threshold;

  // 单位 m
#if ROBOT_LEAGUE_HERO
  const float tof_spacing = 0.175f;  // tof间距，单位m
  const float wheel_base = 0.475f;   // 轮距，单位m
  // tof测量的距离加offset等于底盘中心的距离
  // 单位 m
  const float tof_offset = 0.225f;   // tof离车中心的距离(靠前)
  const float left_offset = 0.017f;  // 左tof偏小
  const float right_offset = 0.02f;  // 右tof偏小
#elif ROBOT_NATIONAL_SILVER
  const float tof_spacing = 0.175f;  // tof间距，单位m
  const float wheel_base = 0.475f;   // 轮距，单位m
  // tof测量的距离加offset等于底盘中心的距离
  // 单位 m
  const float tof_offset = 0.225f;   // tof离车中心的距离(靠前)
  const float left_offset = 0.017f;  // 左tof偏小
  const float right_offset = 0.02f;  // 右tof偏小
#elif ROBOT_NATIONAL_BLACK
  const float tof_spacing = 0.175f;  // tof间距，单位m
  const float wheel_base = 0.475f;   // 轮距，单位m
  // tof测量的距离加offset等于底盘中心的距离
  // 单位 m
  const float tof_offset = 0.225f;    // tof离车中心的距离(靠前)
  const float left_offset = 0.019f;   // 左tof偏小
  const float right_offset = 0.016f;  // 右tof偏小
#elif ROBOT_NATIONAL_GOLD
  const float tof_spacing = 0.175f;  // tof间距，单位m
  const float wheel_base = 0.475f;   // 轮距，单位m
  // tof测量的距离加offset等于底盘中心的距离
  // 单位 m
  const float tof_offset = 0.225f;    // tof离车中心的距离(靠前)
  const float left_offset = 0.01f;    // 左tof偏小
  const float right_offset = 0.01f;  // 右tof偏小
#endif

  struct TofKalmanFilterData {
    float left_dis_;
    float right_dis_;
    float differ_dis;
    float center_dis_;
    // 离线卡尔曼滤波权重: TOF 观测值在加权求和中的占比。
    // 越大越信任 TOF 观测, 越小越信任轮速预测。
    float meas_weight = 0.08f;
    void kalman_handle(float left_dis, float right_dis, float s_dot,
                       bool correction);
  } tof_kalman_filter_data;

  struct RData {
    float theta_0;
#if ROBOT_NATIONAL_SILVER
    float theta_tof = math::deg2rad(0.5f);
#elif ROBOT_NATIONAL_BLACK
    float theta_tof = math::deg2rad(0.f);
#elif ROBOT_NATIONAL_GOLD
    float theta_tof = math::deg2rad(0.f);
#endif

    float theta_range;
    float height_bias = 0.f;
    float length = 0.22f;
    float Gain = 200000.f;

    float r = 10000.f;      //计算k
    float r_inst = 10000.f; //判断阈值
    // is_slope: 目标为坡道时 true, 其余(STEP)为 false
    void r_calc(float dis, float theta_b, float height, bool is_slope);
  } r_data_;

 private:
  // updateActivation() 的持有状态 (原为 Observer 中的 static 局部变量)
  bool activation_manual_on_ = false;         // 右下挡时的手动开关状态
  RC::RCSwitchState_e activation_last_r_ = RC::UP;  // 上一周期右挡, 检测入挡
  int16_t activation_last_dial_ = 0;          // 上一周期拨波轮, 边沿检测
};

#endif  // TOF_MONITOR_H
