/**
 ******************************************************************************
 * @file    mahony.cpp/h
 * @brief   Mahony algorithm. Mahony算法实现
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef MAHONY_H
#define MAHONY_H

#include "app/_robot_switch.h"
#include "base/common/filter.h"

const float gravity_accel = 9.8f;

class Mahony {
 public:
  // Initialize & config parameter(time step & fusion coefficient)
  // 初始化，配置参数（时间步长，数据融合系数）
  Mahony(float dt, float kg, float km, float ka, float g_thres, float ca_thres,
         float r)
      : dt_(dt),
        kg_(kg),
        km_(km),
        ka_(ka),
        g_thres_(g_thres),
        ca_thres_(ca_thres),
        r_(r),
        yaw_velocity_(0),
        centripetal_acceleration_(0),
        ax_sensor_filter_(0.02),
        ay_sensor_filter_(0.02),
        az_sensor_filter_(0.02) {}

  // Mahony algorithm, sensor data fusion, update quaternion
  // Mahony算法，传感器数据融合，四元数更新
  void update(float q[4], float ws[3], float as[3], float ms[3]);

  // Calculate centripetal acceleration
  // 计算当前向心加速度
  void sloveCentripetalAcceleration();

  // Set dt
  // 设置时间步长
  void setDt(float dt);

  // Set sensor fusion coefficient
  // 设置数据融合系数
  void setK(float kg, float km);
  void SetKg(const float kg) { kg_ = kg; }
  void SetKm(const float km) { km_ = km; }
  float GetKg() const { return kg_; }
  float GetKm() const { return km_; }

  // set yaw velocity
  // 更新旋转角速度（计算向心加速度）
  void setYawVelocity(float yaw_velocity);

  float* refCenAccelSensor() { return ca_s_; }
  float* a_s_filtered() { return as_filtered_; }
  float refOverallAccelNorm();

 public:
  float q_[4];                   // quaternion
  float ws_[3], as_[3], ms_[3];  // gyro/accleration/magnet(sensor)
  float R_[3][3];                // rotate matrix
  float ww_[3], aw_[3], mw_[3];  // gyro & acceleration(no g) & magnet (world)

 private:
  float dq_[4];          // quaternion increment
  float RT_[3][3];       // rotate matrix transpose
  float _gs_[3];         // minus gravity acceleration (sensor)
  float mr_[3];          // magnet reference
  float eg_[3], em_[3];  // error vector, ea=cross(-am,g), em=cross(um,um~)
  float wu_[3], we_[3];  // wu(update)=ws+kg*ea+km*em

  float dt_;       // update time step;
  float kg_, km_;  // data fusion coefficient

  const float _gw_[3] = {0, 0, gravity_accel};  // -g(world)
  const float g_thres_;                         // threshold of g offset

  const float r_;  // spin radius of imu // m
#ifdef ROBOT_NATIONAL_SILVER
  const float r_roll = -0.00f;
#else
  const float r_roll = 0.f;
#endif
  const float ca_thres_;  // threshold of centripetal acceleration offset
  const float ka_;        // data fusion coefficient of overall acceleration

  float yaw_velocity_;              // chassis spin velocity // rad/s
  float centripetal_acceleration_;  // m/s^2
  float ca_s_[3];                   // centripetal acceleration (sensor)
  float ref_accel_sum_s_[3];        // reference total acceleration (sensor)

  LowPassFilter ax_sensor_filter_, ay_sensor_filter_, az_sensor_filter_;
  float as_filtered_[3];
};

#endif  // MAHONY_H