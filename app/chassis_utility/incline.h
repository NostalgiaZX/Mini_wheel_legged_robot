/**
******************************************************************************
* @file    incline.cpp/h
* @brief   Inclined Balanced chassis. 倾斜平衡底盘
* @author  Yuchen Jiang
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#ifndef WHEEL_LEGGED_ROBOT_2026_INCLINE_H
#define WHEEL_LEGGED_ROBOT_2026_INCLINE_H

class WheelLeggedChassis;

class Incline {
public:
  Incline() = default;
  void init();
  void reset();

  // === 倾斜参数设置 ===
  void SetInclineAngle(float target_incline_angle);
  void AddInclineAngle(float delta_incline_angle);
  float GetTargetInclineAngle();
  void SetBarrelChassisError(float barrel_chassis_error);
  void AddBarrelChassisError(float delta_barrel_chassis_error);

  // === 标准模块接口（ChassisMode::INCLINE）===
  void fsm(WheelLeggedChassis& chassis);        // 管理 INCLINE ↔ NORMAL 转换
  void reference(WheelLeggedChassis& chassis);   // 写 x_d_：Locomotion + 倾斜姿态
  void controller(WheelLeggedChassis& chassis);  // 写控制量：LQR + SupportForce
  float reference_leg_length(float base_length) const;  // 倾斜模式腿长

private:
  // 倾斜参数（调参在此修改）
  static constexpr float kMaxInclineAngle = 10.f;  // deg, 最大倾角
  // 无theta_b时质心与腿轴心高度差 (m)，质心高于轴心为正，参考：26银翼0.02
  static constexpr float kZCom = 0.02f;

  float target_incline_angle_ = 0.f;
  float barrel_chassis_error_ = 0.f;  // deg，云台向左为正
};

#endif //WHEEL_LEGGED_ROBOT_2026_INCLINE_H
