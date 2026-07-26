/**
******************************************************************************
* @file    incline_math.cpp
* @brief   倾斜姿态计算
* @author  Yuchen Jiang
******************************************************************************
* Copyright (c) 2026 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#include "incline_math.h"
#include "base/common/math.h"

#include <cmath>

namespace incline_math {

InclineAttitude CalcInclineAttitude(float target_incline_deg,
                               float barrel_error_deg) {
  /* x axis - roll
   * y axis - pitch
   * z axis - yaw
   * 右手系、右手定则确定正方向
   * 设机体pitch角theta，roll角psi，枪管和底盘正方向夹角alpha，正方向同yaw
   * 由旋转矩阵，枪管向量在世界坐标系为：
   * | cos(theta)  0  sin(theta) |   | 1     0          0     |   | cos(alpha) |
   * |     0       1       0     | * | 0  cos(psi)  -sin(psi) | * | sin(alpha) |
   * | sin(theta)  0  cos(theta) |   | 0  sin(psi)   cos(psi) |   |     0      |
   *
   *    |  cos(alpha)cos(theta) + sin(theta)sin(psi)sin(alpha) |
   * == |                   cos(psi)sin(alpha)                 | 在单位球上
   *    | -sin(theta)cos(alpha) + cos(theta)sin(psi)sin(alpha) |
   * 为使枪管活动平面竖直，枪管向量z坐标取最小值，
   * 即 {-sin(theta)cos(alpha) + cos(theta)sin(psi)sin(alpha)}min
   * 即 cos(theta)sin(psi) / (-sin(theta)) == tan(alpha) ...............(1)
   * 又枪管向量在世界坐标系下pitch角应与目标pitch角相同
   * 即 (-sin(theta))^2 + (cos(theta)sin(psi))^2 == sin^2(target_pitch)..(2)
   * 联立解得 sin(theta) = cos(alpha)sin(target_pitch),
   *         sin(psi) = -sin(alpha)sin(target_pitch) / cos(theta)
   */
  float pitch = math::deg2rad(target_incline_deg);
  float alpha = math::deg2rad(barrel_error_deg);

  float sin_theta = sinf(pitch) * cosf(alpha);
  float cos_theta = sqrtf(1.f - sin_theta * sin_theta);
  float sin_psi = -sinf(alpha) * sinf(pitch) / cos_theta;

  // roll/theta_b 正方向与此处定义相反
  return {
    -asinf(sin_psi),
    -asinf(sin_theta)
  };
}

float MapLegAngle(float theta_l_rad, float leg_length_m,
                  float body_pitch_rad, float z_com_m) {
  /* 腿角theta_l零点是世界系竖直
   * 设腿长l，质心在底盘x方向上偏离腿轴心x，z方向偏离腿轴心h，
   * 无theta_b时腿角alpha，有theta_b时腿角alpha'
   * 则 l * sin(alpha) = x; l * sin(alpha') = x * cos(theta_b) - h * sin(theta_b)
   */
  return asinf(sinf(theta_l_rad) * cosf(body_pitch_rad)
              - z_com_m * sinf(body_pitch_rad) / leg_length_m);
}

}  // namespace incline_math
