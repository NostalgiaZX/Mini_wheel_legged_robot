/**
******************************************************************************
* @file    incline_math.h
* @brief   倾斜姿态计算 — 纯数学工具，供 Incline 和 Spin 共用
* @author  Yuchen Jiang
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#ifndef INCLINE_MATH_H
#define INCLINE_MATH_H

namespace incline_math {

/// @brief 质心与腿轴心高度差 (m)，质心高于轴心为正
constexpr float kDefaultZCom = 0.06f;

/// @brief 倾斜姿态计算结果
struct InclineAttitude {
  float roll_rad;   // body roll 目标 (rad)，正方向与 roll PID 一致
  float pitch_rad;  // body pitch 目标 (rad)，正方向与 theta_b 一致
};

/**
 * @brief 计算使枪管活动平面竖直所需的机体姿态
 *
 * 设机体 pitch = θ, roll = ψ, 枪管-底盘 yaw 偏差 = α, 目标枪管俯角 = β
 * 联立旋转矩阵方程解得：
 *   sin(θ) = cos(α) * sin(β)
 *   sin(ψ) = -sin(α) * sin(β) / cos(θ)
 *
 * @param target_incline_deg  目标倾角 (deg)，底盘向下倾为正
 * @param barrel_error_deg    枪管-底盘 yaw 偏差 (deg)，云台向左为正
 * @return InclineAttitude    机体 roll/pitch 目标 (rad)
 */
InclineAttitude CalcInclineAttitude(float target_incline_deg,
                               float barrel_error_deg);

/**
 * @brief 倾斜时腿角映射（补偿质心偏移）
 *
 * 设腿角 α（世界系竖直为零），腿长 l，机体倾角 θ，质心在 x/h 方向偏移腿轴心
 * 原始：l * sin(α) = x
 * 倾斜后：l * sin(α') = x * cos(θ) - h * sin(θ)
 *
 * @param theta_l_rad     原始腿角 (rad)，世界系竖直为零
 * @param leg_length_m    当前腿长 (m)
 * @param body_pitch_rad  机体 pitch 角 (rad)，底盘前倾为正
 * @param z_com_m         质心与腿轴心高度差 (m)
 * @return 映射后的腿角 (rad)
 */
float MapLegAngle(float theta_l_rad, float leg_length_m,
                  float body_pitch_rad, float z_com_m);

}  // namespace incline_math

#endif  // INCLINE_MATH_H
