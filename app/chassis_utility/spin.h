/**
******************************************************************************
* @file    spin.cpp/h
* @brief   Balanced chassis. 平衡底盘
* @author  Tianzhe Yang
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#ifndef WHEEL_LEGGED_ROBOT_2026_SPIN_H
#define WHEEL_LEGGED_ROBOT_2026_SPIN_H
#include <cstdint>

#include "main.h"
#include "base/common/trigger.h"

class WheelLeggedChassis;  // 前向声明，避免循环依赖

enum class SpinMode {
  OFF,
  SWITCH_IN,
  SWITCH_OUT,
  NORMAL,       // 匀速
  MANUAL,       // 手动
  VARIABLE,     // 变速
  INCLINE,       // 倾斜
  AUTO_INCLINE,  // 自动倾斜（云台压低自动触发）
  OSCILLATE,     // 震荡
  ON_FORTRESS,  // 堡垒地形（检测到站上堡垒后锁定并保持）
};

struct SpinParam {
  float w;            // rad/s
  float v;            // m/s
  float v_angle;      // deg, direction of the linear velocity in spinning
  float delta_angle;  // deg angle between gimbal and chassis
};

class Spin {
 public:
  Spin();

  void init();
  void reset();

  // 子模式设置（纯状态，不改变 chassis_mode_）
  void start(SpinMode target_mode);
  void stop();
  SpinMode get_mode() const { return mode_; }

  // 参数设置（供 control.cpp 通过 chassis 转发调用）
  void set_param(const SpinParam& param);
  void set_param(float w, float v, float v_angle, float delta_angle);
  SpinParam get_param() const { return param_; }

  // 每帧调用（供 chassis::Handle 调用）
  void fsm(WheelLeggedChassis& chassis);
  void reference(WheelLeggedChassis& chassis);   // 写 x_d_
  void controller(WheelLeggedChassis& chassis);  // 写控制量

  // 腿长参考（供 chassis::ReferenceLegLength 调用）
  float reference_leg_length(float base_length) const;

 private:
  bool detect_fortress(float l_l, float l_r);  // 滑窗方差检测
  void reset_fortress_detection();

  SpinMode mode_ = SpinMode::OFF;
  SpinMode target_mode_ = SpinMode::OFF;
  SpinParam param_;

  static constexpr uint32_t kSwitchInTimeout = 500;    // ms，切入缓冲时间
  static constexpr uint32_t kSwitchOutTimeout = 5000;   // ms，切出回正超时
  uint32_t switch_start_tick_ = 0;

  // 倾斜/震荡陀螺参数（调参在此修改）
  static constexpr float kInclineOmegaGain = 0.66f;         // 倾斜陀螺转速增益
  static constexpr float kInclineAngle = 15.f;              // deg, 倾斜陀螺目标倾角
  static constexpr float kInclineRampRate = 15.f;           // dps, 倾角缓变速率
  static constexpr float kOscillateAmplitude = 15.f;         // deg, 震荡幅度
  static constexpr float kOscillatePeriod = 2.5f;           // s, 震荡周期
  static constexpr float kInclineWThreshold = 5.f;          // rad/s, 倾斜保护开启阈值
  static constexpr float kStopWThreshold = 3.f;             // rad/s, 倾斜保护关闭阈值
  // 自动倾斜参数（调参在此修改）
  static constexpr float kAutoInclineTriggerPitch = 15.f;   // deg, 云台俯角触发阈值
  static constexpr float kAutoInclineReleasePitch = 15.f;   // deg, 云台俯角恢复阈值
  static constexpr float kAutoInclineMaxPitch = kInclineAngle + kAutoInclineTriggerPitch;        // deg, 对应最大倾角的云台俯角

  SchmittTrigger<float> incline_protector_;
  uint32_t oscillate_start_tick_ = 0;  // 震荡模式开始时间

  // 统一倾角管理：各模式只写 target，current 缓变追踪实现缓入缓出
  float target_incline_angle_ = 0.f;   // 目标倾角 (deg)
  float current_incline_angle_ = 0.f;  // 当前倾角 (deg)

  // 堡垒检测状态（从 OnFortTest 迁移）
  struct FortressDetector {
    static constexpr int WINDOW_SIZE = 50;
    float buffer[2][WINDOW_SIZE]{};
    int index = 0;
    int count = 0;
    int consecutive_count = 0;
    static constexpr int CONSECUTIVE_THRESHOLD = 15;
    static constexpr int SUBSAMPLE_INTERVAL = 10;
    int subsample_counter = 0;
    const float threshold = 0.00015f;
    bool result = false;  // 缓存最近一次检测结果
    float var[2] = {};
  } fort_;
};

#endif  // WHEEL_LEGGED_ROBOT_2026_SPIN_H
