/**
 ******************************************************************************
 * @file    tof_monitor.cpp/h
 * @brief   TOF data processing and activation control.
 ******************************************************************************
 * Copyright (c) 2026 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/tof_monitor.h"

#include <cmath>

void TofMonitor::updateActivation(const RC& rc, TOFComm* tof_comm) {
  constexpr int16_t dialthreshold = 500;

  const int16_t dial = rc.channel_.dial_wheel;
  bool tof_on;

  if (rc.switch_.r == RC::DOWN) {
    if (activation_last_r_ != RC::DOWN) {
      activation_manual_on_ = true;
    }
    if (dial > dialthreshold && activation_last_dial_ <= dialthreshold) {
      activation_manual_on_ = true;
    } else if (dial < -dialthreshold &&
               activation_last_dial_ >= -dialthreshold) {
      activation_manual_on_ = false;
    }
    tof_on = activation_manual_on_;
  } else if (rc.switch_.l == RC::DOWN) {
    tof_on = true;
  } else {
    tof_on = false;
  }

  activation_last_r_ = rc.switch_.r;
  activation_last_dial_ = dial;
  tof_comm->setTof(tof_on);
}

void TofMonitor::handle(float s_dot, float phi_dot, TOFComm* tof_comm,
                        float height, float theta_b, uint8_t target) {
  // TOF 实测约 30Hz，本函数运行在 1kHz。无新数据时只做"预测步"(用 s_dot 推算
  // distance)，CAN ISR 置位 has_new_data_ 后再做一次"修正步"。
  bool new_measurement = tof_comm->has_new_data_;
  if (new_measurement) {
    tof_comm->has_new_data_ = false;
  }

  if (new_measurement) {

    // left and right distance (raw measurements, only refresh on new frame)
    left_dis = tof_comm->tof_distance_left_m+tof_offset + left_offset;
    right_dis = tof_comm->tof_distance_right_m + tof_offset + right_offset;
    if (left_dis > tof_error_distance_max || left_dis < tof_error_distance_min
      || tof_comm->rx_msg_.tof_confidence_left < tof_error_confidence_min) {
      tof_left_working_flag = false;
    } else {
      tof_left_working_flag = true;
    }
    if (right_dis > tof_error_distance_max || right_dis < tof_error_distance_min
      || tof_comm->rx_msg_.tof_confidence_right < tof_error_confidence_min) {
      tof_right_working_flag = false;
    } else {
      tof_right_working_flag = true;
    }
    if (tof_left_working_flag && tof_right_working_flag &&
        fabs(right_dis - left_dis) > tof_max_difference) {
      tof_left_working_flag = false;
      tof_right_working_flag = false;
    }
    // 机体下倾时拒绝数据 + 强制reset
    if (theta_b < math::deg2rad(-1.f)) {
      tof_left_working_flag = false;
      tof_right_working_flag = false;
      reset_flag = true;
    }

    bool need_reset = false;
    left_data_available_flag = IsTofAvailable(
        left_reject_count, left_dis, tof_left_working_flag, need_reset);
    right_data_available_flag = IsTofAvailable(
        right_reject_count, right_dis, tof_right_working_flag, need_reset);
    if (need_reset) {
      reset_flag = true;
    }
    if (!left_data_available_flag && right_data_available_flag) {
      left_dis = right_dis;
    } else if (left_data_available_flag && !right_data_available_flag) {
      right_dis = left_dis;
    }
    data_available_flag = left_data_available_flag || right_data_available_flag;

    // error distance
    error_dis = left_dis - right_dis;
    // angle —— 两帧 TOF 间隔约 33ms，按此估算最大允许变化量
    float max_angle_change =
        (math::radps2dps(fabs(phi_dot)) + 3.f) * 0.033f * tolerate_k;
    angle = math::limit(
        math::limit(math::rad2deg(atanf(error_dis / tof_spacing)), -45.f, 45.f),
        angle - max_angle_change, angle + max_angle_change);
  }

  // 离线kalman filter，预测步无条件运行
  // 修正步仅在 data_available 成立且有tof新数据时运行。
  bool correction = data_available_flag && new_measurement && target !=6 ;
  if (data_available_flag) {
    r_data_.r_calc(tof_kalman_filter_data.center_dis_, theta_b, height,
                   target == 2);
  }
  tof_kalman_filter_data.kalman_handle(left_dis, right_dis, s_dot, correction);
  // center distance
  center_dis = tof_kalman_filter_data.center_dis_;
  closet_dis = center_dis - 0.5f * tof_kalman_filter_data.differ_dis;
}

bool TofMonitor::IsTofAvailable(uint8_t& reject_count, float new_dis,
                                bool working_flag, bool& need_reset) {
  constexpr uint8_t max_abandon_num = 15;
  if (!working_flag) {
    return false;
  }
  const bool is_aligned =
      fabs(new_dis - center_dis) < 0.3f + (float)reject_count * 0.01f;
  if (is_aligned) {
    reject_count = 0;
    return true;
  }
  if (reject_count < max_abandon_num) {
    reject_count++;
  }
  if (left_reject_count >= max_abandon_num && right_reject_count >= max_abandon_num) {
    need_reset = true;
  }
  return false;
}

bool TofMonitor::IsSideValid(float dis, uint16_t confidence) const {
  if (dis > tof_error_distance_max || dis < tof_error_distance_min) {
    return false;
  }
  if (confidence < tof_error_confidence_min) {
    return false;
  }
  return true;
}

void TofMonitor::reset(TOFComm* tof_comm, float theta_b) {
  // 机体下倾时拒绝reset
  if (theta_b < math::deg2rad(-3.f)) {
    reset_flag = true;
    return;
  }

  float raw_left_dis = tof_comm->tof_distance_left_m + tof_offset + left_offset;
  float raw_right_dis = tof_comm->tof_distance_right_m + tof_offset + right_offset;

  const bool left_valid =
      IsSideValid(raw_left_dis, tof_comm->rx_msg_.tof_confidence_left);
  const bool right_valid =
      IsSideValid(raw_right_dis, tof_comm->rx_msg_.tof_confidence_right);

  // 单侧tof离线时用另一侧数据顶替, 保证仍能完成reset
  if (left_valid && !right_valid) {
    raw_right_dis = raw_left_dis;
  } else if (!left_valid && right_valid) {
    raw_left_dis = raw_right_dis;
  } else if (!left_valid && !right_valid) {
    reset_flag = true;
    return;
  }
  reset_flag = false;
  left_dis = raw_left_dis;
  right_dis = raw_right_dis;

  left_dis = left_dis < tof_error_distance_max + tof_offset + left_offset ? left_dis : tof_error_distance_max + tof_offset + left_offset;
  right_dis = right_dis < tof_error_distance_max + tof_offset + right_offset ? right_dis : tof_error_distance_max + tof_offset + right_offset;
  // reset error distance
  error_dis = fabs(left_dis - right_dis);
  // reset angle
  angle =
      math::limit(math::rad2deg(atanf(error_dis / tof_spacing)), -45.f, 45.f);
  // reset center distance
  tof_kalman_filter_data.left_dis_ = left_dis;
  tof_kalman_filter_data.right_dis_ = right_dis;
  tof_kalman_filter_data.differ_dis = error_dis;
  tof_kalman_filter_data.center_dis_ = (left_dis + right_dis) / 2.f;
  left_reject_count = 0;
  right_reject_count = 0;
  center_dis = (left_dis + right_dis) / 2.f;
  closet_dis = center_dis - 0.5f * error_dis;
}

void TofMonitor::TofKalmanFilterData::kalman_handle(float left_dis,
                                                    float right_dis,
                                                    float s_dot,
                                                    bool correction) {
  left_dis_ -= 0.001f * s_dot;
  right_dis_ -= 0.001f * s_dot;
  if (correction) {
    left_dis_ = left_dis_ + meas_weight * (left_dis - left_dis_);
    right_dis_ = right_dis_ + meas_weight * (right_dis - right_dis_);
  }

  differ_dis = fabs(left_dis_ - right_dis_);
  center_dis_ = (left_dis_ + right_dis_) / 2.f;
}

void TofMonitor::RData::r_calc(float dis, float theta_b, float height,
                               bool is_slope) {
  if (dis == 0.f) {
    dis = 4.f;
  }
  float ideal_height;
  if (is_slope) {
    ideal_height = 1.2 * 0.35f / 2.f;
    theta_range = 1.2 * 0.35f / dis;
  } else {
    // STEP300 || STEP200
    ideal_height = 0.2f / 2;
    theta_range = 1.5 * 0.2f / dis;
  }
  theta_0 = (ideal_height - (height + height_bias + theta_b * length)) / dis;
  float delta_theta = theta_b + theta_tof - theta_0;
  r_inst = math::limitMax(
      Gain * powf(delta_theta / theta_range, 2) + 10000.f, 20000.f);
  r = 0.9f * r + 0.1f * r_inst;
}
