/**
 ******************************************************************************
 * @file    gimbal.cpp/h
 * @brief   Gimbal control. 云台控制
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef GIMBAL_H
#define GIMBAL_H

#include "base/common/timer.h"
#include "base/imu/imu.h"
#include "base/motor/motor.h"

// 云台反馈模式(imu/编码器)
typedef enum GimbalFdbMode {
  IMU_MODE,
  ENCODER_MODE,
} GimbalFdbMode_e;

// 云台运动状态
typedef struct GimbalStatus {
  float yaw;
  float pitch;
  float yaw_speed;
  float pitch_speed;
} GimbalStatus_t;

// 云台类
class Gimbal {
 public:
  Gimbal(Motor* gm_yaw, Motor* gm_pitch, IMU* imu);

  // Initialize gimbal, reset init flag
  // 云台初始化，重置回正标记
  void init(void);

  // 云台初始化判断
  bool initFinish(void) {
    return init_status_.yaw_finish && init_status_.pitch_finish;
  }

  // Set gimbal angle and speed
  // 设置云台角度&速度(deg, dps)
  void setAngleSpeed(const float& yaw, const float& pitch,
                     const float& yaw_speed = 0, const float& pitch_speed = 0);

  // Set gimbal angle
  // 设置云台角度(deg)
  void setAngle(const float& yaw, const float& pitch);

  // Add gimbal angle
  // 设置云台角度增量(deg)
  void addAngle(const float& d_yaw, const float& d_pitch);

  // Set gimbal mode(imu)
  // 设置云台模式(imu反馈或编码器反馈)
  void setMode(GimbalFdbMode_e mode);

  // Send target status to motor and update feedback
  // 设置电机目标状态，更新反馈数据
  void handle(void);

  // Refresh gimbal block state
  // 检测并更新云台堵转状态
  void blockHandle();

  // Check whether gimbal is in safe range that won't interfere with chassis
  // 检查云台是否会和底盘转腿干涉
  bool inSafeRange();
  bool isUWBInLeftInterfereRange();
  bool isUWBInRightInterfereRange();

  // Shut off all gimbal motor output by setting PID::output_max
  // 关闭云台电机输出
  void Stop();

  // 翻倒起身阶段使用，关闭yaw电机输出
  void yawStop();

  // Turn on all gimbal motor output by setting PID::output_max
  // 开启云台电机输出
  void Reset();

  // 重力补偿
  void PitchGravityAutotune();
  void PitchGravityAutotuneBegin() { gravity_autotune_enable_ = true; }
  // 摩擦力补偿
  void YawFrictionAutotune();
  void YawFrictionAutotuneBegin() { friction_autotune_enable_ = true; }

 private:
  // pitch轴力矩补偿(作为力矩前馈输入)
  float PitchCompensate(const float pitch);

 public:
  Motor *gm_yaw_, *gm_pitch_;  // 电机指针
  IMU* imu_;                   // imu指针

  // 目标状态数据
  GimbalStatus_t ref_;
  // 反馈状态数据
  GimbalStatus_t fdb_;
  // 控制模式
  GimbalFdbMode_e mode_;
  // pitch轴补偿
  float pitch_compensate_;
  // 角度限位(deg)
  struct GimbalAngleLimit_t {
    float yaw_min;
    float yaw_max;
    float pitch_min;
    float pitch_max;
  } limit_;

  // 上电按编码器初始化相关参数
  struct InitStatus_t {
    bool yaw_finish;
    bool pitch_finish;
  } init_status_;

  float kYawInitTarget = 10;
  float yawInitSafeRange = 30;

  bool need_full_init_ = true;  // if consider only one ref angle
  bool block_state_ = false;

  uint32_t over_torque_time_ = 0;
  uint32_t over_torque_time_limit_ = 3000;
  uint32_t block_time_ = 0;
  uint32_t block_time_limit_ = 300;

  // motor PID output_max for Reset()
  const float gimbal_yaw_outmax_;
  const float gimbal_pitch_outmax_;

  // 力矩补偿整定变量
  Timer gravity_autotune_timer_{2000};
  Timer friction_autotune_timer_{5000};
  bool gravity_autotune_enable_ = false;
  bool friction_autotune_enable_ = false;
  struct AngleCurrent {
    float angle;    // deg
    float current;  // A
  } gravity_point_;
  struct FrictionCurrent {
    float speed;    // dps
    float current;  // A
  } friction_point_;
};

extern const float yaw_zero_ecd, pitch_zero_ecd;

#endif  // GIMBAL_H