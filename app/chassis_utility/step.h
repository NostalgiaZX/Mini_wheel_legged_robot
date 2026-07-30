/**
******************************************************************************
* @file    step.cpp/h
* @brief   Step climb control for balance chassis. 平衡底盘磕台阶控制
* @author  Airman
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#ifndef WHEEL_LEGGED_ROBOT_2026_STEP_H
#define WHEEL_LEGGED_ROBOT_2026_STEP_H

#include <cstdint>

#include "main.h"

class WheelLeggedChassis;  // 前向声明，避免循环依赖

/// @brief 单腿台阶状态（每腿独立）
enum class StepState {
    OFF,         // 未启用
    TURN_FRONT,  // 身体摆正
    DETECTING,   // 等待台阶碰撞检测（监控单腿角度）
    ANGLE,       // 腿向后摆动
    LENGTH,      // 缩短腿长（收腿过程）
    RECOVER,     // 腿角恢复（转腿过程）
};

class Step {
 public:
  Step();

  void init();
  void reset();

  void start();   // 进入台阶模式，双腿进入 DETECTING
  void stop();    // 退出台阶模式

  StepState get_state() const;
  StepState left_state() const { return left_state_; }
  StepState right_state() const { return right_state_; }

  /// @brief 该腿是否正在执行步行动作（ANGLE/LENGTH/RECOVER），供 LQR 蒙版判断
  bool is_leg_in_step_action(bool is_left) const;

  // 接口
  void fsm(WheelLeggedChassis& chassis);
  void reference(WheelLeggedChassis& chassis) const;   // 写 x_d_
  static void controller(WheelLeggedChassis& chassis);  // 写控制量

  /// @brief 按腿返回目标腿长（供 ReferenceLegLength 调用）
  /// @param is_left true=左腿, false=右腿
  /// @param base_length 基线腿长（来自 target_height_）
  float reference_leg_length(const WheelLeggedChassis& chassis, bool is_left, float base_length) const;

 private:
  /// @brief 单腿台阶碰撞检测
  bool detect_step_left(const WheelLeggedChassis& chassis) const;
  bool detect_step_right(const WheelLeggedChassis& chassis) const;

  StepState left_state_;
  StepState right_state_;

  // 各腿 DETECTING debounce 起始 tick（0=未检测到）
  uint32_t left_ready_start_tick_ = 0;
  uint32_t right_ready_start_tick_ = 0;

  // 各腿计时 tick
  uint32_t left_angle_start_tick_ = 0;
  uint32_t right_angle_start_tick_ = 0;
  uint32_t left_length_start_tick_ = 0;
  uint32_t right_length_start_tick_ = 0;
  uint32_t left_recover_start_tick_ = 0;
  uint32_t right_recover_start_tick_ = 0;

  // LENGTH 完成标记（腿长收缩后置 true，用于判断双腿均已磕上台阶）
  bool left_length_ok_ = false;
  bool right_length_ok_ = false;

  // RECOVER 完成标记（腿角收敛后置 true，用于判断双腿均已走完台阶序列）
  bool left_recover_ok_ = false;
  bool right_recover_ok_ = false;

  /// @brief 参数结构体（可在线调参）
  struct StepParameter {
    // 检测参数
    float leg_angle_threshold = 23.f;      // deg, 单腿角度碰撞阈值
    float body_pitch_threshold = 12.5f;    // deg, 车身俯仰角阈值（全局触发双腿）
    uint16_t ready_time = 500;             // ms, debounce 持续时间

    // 动作时序
    uint16_t angle_time = 50;              // ms, 向后摆腿最短保持时间
    uint16_t length_time = 100;            // ms, 收腿最短保持时间
    uint16_t recover_timeout = 2000;         // ms, RECOVER 超时（强制回到 DETECTING）
    float recover_angle_tolerance = 15.f;  // deg, 恢复完成判据（腿角与目标差 < 该值）

    // 角度目标
    float angle_target = -70.f;            // deg, 摆腿目标角（ANGLE / LENGTH）
    float recover_target = -5.f;           // deg, 恢复目标角（RECOVER）

    // 腿长目标
    float ready_leg_length = 0.338f;       // m, DETECTING 腿长（伸长预备）
    float short_leg_length = 0.26f;        // m, ANGLE 缩腿触发后的缩短目标
    float lift_leg_length = 0.05f;         // m, LENGTH / RECOVER 提腿高度
    float angle_short_trigger = 0.30f;     // m, 实际腿长低于此值时触发缩腿
  } param_;
};

#endif  // WHEEL_LEGGED_ROBOT_2026_STEP_H
