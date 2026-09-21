/**
 ******************************************************************************
 * @file    imu.cpp
 * @brief   IMU数据处理
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "base/imu/imu.h"
#include <cmath>
#include <cstring>
#include "app/wheel_legged_chassis.h"
#include "base/common/math.h"
#include "base/common/timer.h"
#include "base/imu/driver/bmi088.h"
#include "lib/arm_math/arm_math.h"
#include "main.h"
#include "spi.h"

extern WheelLeggedChassis chassis;

// Quaternion to Euler angle(rad). 四元数转欧拉角
void quat2eulerRad(float q[4], EulerAngle_t& euler) {
  euler.yaw = atan2f(2.0f * (q[1] * q[2] + q[0] * q[3]),
                     1 - 2.0f * (q[2] * q[2] + q[3] * q[3]));
  euler.pitch = asinf(2.0f * (q[0] * q[2] - q[1] * q[3]));
  euler.roll = atan2f(2.0f * (q[2] * q[3] + q[0] * q[1]),
                      1 - 2.0f * (q[1] * q[1] + q[2] * q[2]));
}

// Euler angle(rad) to Quaternion. 欧拉角转换为四元数
void eulerRad2quat(EulerAngle_t& euler, float q[4]) {
  // cos(*/2)
  float c[3] = {cosf(0.5f * euler.yaw), cosf(0.5f * euler.pitch),
                cosf(0.5f * euler.roll)};
  // sin(*/2)
  float s[3] = {sinf(0.5f * euler.yaw), sinf(0.5f * euler.pitch),
                sinf(0.5f * euler.roll)};
  q[0] = c[0] * c[1] * c[2] + s[0] * s[1] * s[2];  // q0=cos(θ/2)
  q[1] = c[0] * c[1] * s[2] - s[0] * s[1] * c[2];  // q1=rx*sin(θ/2)
  q[2] = c[0] * s[1] * c[2] + s[0] * c[1] * s[2];  // q2=ry*sin(θ/2)
  q[3] = s[0] * c[1] * c[2] - c[0] * s[1] * s[2];  // q3=rz*sin(θ/2)
}

// 陀螺仪毫秒延时
void imu::delay(uint16_t ms) {
  HAL_Delay(ms);
}

// Set transform matrix, Mahony parameter, pre-calibrated bias, temperature
// control pid & port
// 设置坐标变换矩阵，Mahony算法参数，零漂预校准参数，温控参数和输出端口
IMU::IMU(const float& dt, const float& kg, const float& km, const float& ka,
         const float& g_thres, const float& ca_thres, const float& r,
         const float R_imu[3][3], const float R_mag[3][3],
         const float gyro_bias[3], const float accel_bias[3],
         const float mag_bias[3], const float accel_sen,
         void (*readSensor)(imu::RawData_t&))
    : readSensor_(readSensor),accel_sen_(accel_sen), mahony_(dt, kg, km, ka, g_thres, ca_thres, r) {
  memcpy(R_imu_, R_imu, 9 * sizeof(float));
  memcpy(R_mag_, R_mag, 9 * sizeof(float));
  memcpy(gyro_bias_, gyro_bias, 3 * sizeof(float));
  memcpy(accel_bias_, accel_bias, 3 * sizeof(float));
  memcpy(mag_bias_, mag_bias, 3 * sizeof(float));
}

// IMU sensor initialization, set initial pose, calibrate bias
// IMU传感器初始化，设置初始姿态，校准偏移
void IMU::init(EulerAngle_t euler_deg_init, bool is_calibrated,
               uint16_t calibrate_time_ms) {
  // 初始化姿态角
  euler_deg_ = euler_deg_init;
  euler_rad_.yaw = math::deg2rad(euler_deg_.yaw);
  euler_rad_.pitch = math::deg2rad(euler_deg_.pitch);
  euler_rad_.roll = math::deg2rad(euler_deg_.roll);
  eulerRad2quat(euler_deg_, q_);

  is_calibrated_ = is_calibrated;
  // 传感器偏移校准
  if (!is_calibrated_) {
    calibrateGyroBias(calibrate_time_ms);
  }
}
bool IMU::spicheck(SPI_HandleTypeDef* hspi) {
  return hspi==BMI088_SPI;
}
void IMU::read_start_bmi088() {
  if (HAL_SPI_GetState(BMI088_SPI) != HAL_SPI_STATE_READY) {
    HAL_SPI_Abort(BMI088_SPI);
  }
  BMI088_ACCEL_NS_H();
  BMI088_GYRO_NS_H();
  bmi088_dma.state = BMI088_DMA_ACCEL;
  BMI088_ACCEL_NS_L();
  HAL_SPI_TransmitReceive_DMA(BMI088_SPI, bmi088_dma.accel_tx, bmi088_dma.accel_rx,
                              BMI088_ACCEL_DMA_LEN);
}
// Update IMU data, period should match dt_. 更新IMU数据，运行周期需与dt_匹配
// Called after read data from sensor
void IMU::update(void) {
  if (data_ready_ == false) {
    data_timeout_count_++;
    if (readSensor_ != nullptr && data_timeout_count_ > 50) {
      read_start_bmi088();
      data_timeout_count_ = 0;
    }
    return;
  }
  data_timeout_count_ = 0;
  // Read sensor data. 传感器读取
  if (readSensor_ != nullptr) {
    readSensor_(raw_data_);
    read_start_bmi088();
  }
  data_ready_ = false;
/*
  if (calibratecount==0 || HAL_GetTick()>calibratecount+10000) {
    calibratecount=HAL_GetTick();
    gyro_bias[0] = 0;
        gyro_bias[1] = 0;
        gyro_bias[2] = 0;
    accel_sen = 0;
    calibrate_num = 0;
  }
  if (HAL_GetTick()< calibratecount+8000) {
    gyro_bias[0] += gyro_sensor_[0] ;
    gyro_bias[1] += gyro_sensor_[1] ;
    gyro_bias[2] += gyro_sensor_[2] ;
    accel_sen += gravity_accel /
                 sqrtf(accel_sensor_[0] * accel_sensor_[0] +
                       accel_sensor_[1] * accel_sensor_[1] +
                       accel_sensor_[2] * accel_sensor_[2]) ;
    calibrate_num++;
  }*/
  // Sensor data transform(orientation&bias). 坐标变换(方向&偏移)
  sensorDataTransform();
  // Mahony algorithm
  mahony_.setYawVelocity(chassis.x().phi_dot);
  mahony_.sloveCentripetalAcceleration();
  mahony_.update(q_, gyro_sensor_, accel_sensor_, mag_sensor_);

  // Update data
  quat2eulerRad(q_, euler_rad_);
  euler_deg_.yaw = math::rad2deg(euler_rad_.yaw);
  euler_deg_.pitch = math::rad2deg(euler_rad_.pitch);
  euler_deg_.roll = math::rad2deg(euler_rad_.roll);
  memcpy(gyro_world_, mahony_.ww_, 3 * sizeof(float));
  memcpy(accel_world_, mahony_.aw_, 3 * sizeof(float));
  memcpy(mag_world_, mahony_.mw_, 3 * sizeof(float));
  for (int i = 0; i < 3; i++) {
    gyro_sensor_dps_[i] = math::radps2dps(gyro_sensor_[i]);
    gyro_world_dps_[i] = math::radps2dps(gyro_world_[i]);
  }

  if (gyro_bias_autotune_) {
    GyroBiasAutotune();
  }
}

// Calibrate gyro bias, keep IMU remain still
// 校准陀螺仪零漂，期间保持IMU静止(BMI088可预先校准，无需开机校准)
void IMU::calibrateGyroBias(uint16_t ms) {
  float gyro_bias[3] = {0};
  float accel_sen = 0;
  for (int i = 0; i < ms; i++) {
    update();
    gyro_bias[0] += gyro_sensor_[0] / (float)ms;
    gyro_bias[1] += gyro_sensor_[1] / (float)ms;
    gyro_bias[2] += gyro_sensor_[2] / (float)ms;
    accel_sen += gravity_accel /
                 sqrtf(accel_sensor_[0] * accel_sensor_[0] +
                       accel_sensor_[1] * accel_sensor_[1] +
                       accel_sensor_[2] * accel_sensor_[2]) /
                 (float)ms;
    imu::delay(1);
  }
  gyro_bias_[0] = gyro_bias[0];
  gyro_bias_[1] = gyro_bias[1];
  gyro_bias_[2] = gyro_bias[2];
  accel_sen_ = accel_sen;
  is_calibrated_ = true;
}

void IMU::GyroBiasAutotune() {
  // kg=0
  static float kg_copy = mahony_.GetKg();
  mahony_.SetKg(0);

  static Timer wait_for_autotune{5000};             // 等待5s后开始自动调节
  static Counter gyro_bias_autotune_counter(5000);  // 每5s更新一次
  static bool autotune_started = true;
  if (autotune_started) {
    wait_for_autotune.Reset();
    autotune_started = false;
  }
  // wait for 5s
  if (!wait_for_autotune.Triggered()) {
    return;
  }

  const float zero_drift_threshold = math::dps2radps(1.f / 360.f);
  static float gyro_bias[3] = {0};
  static float zero_drift[3] = {0};

  if (!gyro_bias_autotune_counter.Triggered()) {
    zero_drift[0] += gyro_sensor_[0];
    zero_drift[1] += gyro_sensor_[1];
    zero_drift[2] += gyro_sensor_[2];
    gyro_bias_autotune_counter.Increment();
  } else {
    for (uint8_t i = 0; i < 3; i++) {
      gyro_bias[i] = zero_drift[i] / gyro_bias_autotune_counter.GetDuration();
    }
    for (uint8_t i = 0; i < 3; i++) {
      gyro_bias_[i] += gyro_bias[i];
    }
    if (gyro_bias[0] + gyro_bias[1] + gyro_bias[2] < zero_drift_threshold) {
      mahony_.SetKg(kg_copy);
      gyro_bias_autotune_ = false;
    }
    // Reset zero drift
    for (uint8_t i = 0; i < 3; i++) {
      zero_drift[i] = 0;
    }
    gyro_bias_autotune_counter.Reset();
  }
}

// Sensor data transform(orientation&bias). 坐标变换(方向&偏移)
void IMU::sensorDataTransform(void) {
  for (uint8_t i = 0; i < 3; i++) {
    gyro_sensor_[i] = raw_data_.gyro[0] * R_imu_[i][0] +
                      raw_data_.gyro[1] * R_imu_[i][1] +
                      raw_data_.gyro[2] * R_imu_[i][2] - gyro_bias_[i];
    accel_sensor_[i] = accel_sen_ * (raw_data_.accel[0] * R_imu_[i][0] +
                                     raw_data_.accel[1] * R_imu_[i][1] +
                                     raw_data_.accel[2] * R_imu_[i][2]) -
                       accel_bias_[i];
    mag_sensor_[i] = raw_data_.mag[0] * R_mag_[i][0] +
                     raw_data_.mag[1] * R_mag_[i][1] +
                     raw_data_.mag[2] * R_mag_[i][2] - mag_bias_[i];
  }
}

float IMU::accelNorm(void) {
  return Vector3fNorm(accel_sensor_);
}
