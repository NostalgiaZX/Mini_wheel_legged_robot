/**
 ******************************************************************************
 * @file    mini_wheel_legged.h
 * @brief   Mini 轮腿小车控制逻辑(Observer -> Controller(RL策略) -> ApplyControlVector)
 ******************************************************************************
 */

#ifndef MINI_WHEEL_LEGGED_H
#define MINI_WHEEL_LEGGED_H

#include <cstdint>

#include "app/servo.h"
#include "base/imu/imu.h"
#include "base/motor/motor.h"

class MiniWheelLegged {
 public:
  // RL观测, Observer()采集填充. 角度/角速度单位为deg/dps, 轮速为电机侧dps
  struct Observation {
    float pitch_deg;        // 俯仰角, deg
    float roll_deg;         // 横滚角, deg
    float wy_dps;           // 俯仰角速度, dps
    float wheel_l_speed;    // 左轮速度反馈(realSpeed), dps
    float wheel_r_speed;    // 右轮速度反馈(realSpeed), dps
    float leg_l_front_deg;  // 左前舵机实际角度, deg
    float leg_l_back_deg;   // 左后舵机实际角度, deg
    float leg_r_front_deg;  // 右前舵机实际角度, deg
    float leg_r_back_deg;   // 右后舵机实际角度, deg
  };

  // RL动作, Controller()产出, ApplyControlVector()执行
  struct ControlVector {
    float wheel_l_speed_dps;  // 左轮目标转速, dps
    float wheel_r_speed_dps;  // 右轮目标转速, dps
    float leg_l_front_deg;    // 左前舵机目标角度, deg
    float leg_l_back_deg;     // 左后舵机目标角度, deg
    float leg_r_front_deg;    // 右前舵机目标角度, deg
    float leg_r_back_deg;     // 右后舵机目标角度, deg
  };

  MiniWheelLegged(Motor* wheel_l, Motor* wheel_r, servo* leg_l_front,
                  servo* leg_l_back, servo* leg_r_front, servo* leg_r_back,
                  IMU* imu);

  // 舵机/电机一次性初始化(运行模式、扭矩开关等)
  void Init();
  // 按5ms周期调用: Observer -> Controller(RL策略) -> ApplyControlVector
  void Handle(uint32_t tick_ms);

  // 观测/动作公开成员, 方便调试时直接查看(RTT/CMSIS view等)
  Observation obs_{};
  ControlVector ctrl_{};

 private:
  void Observer();                    // 采集传感器/舵机反馈 -> obs_
  void Controller(uint32_t tick_ms);  // 调用RL策略: obs_ -> ctrl_
  void ApplyControlVector();          // ctrl_ -> 轮速目标/舵机目标角
  // RL策略推理入口(暂留空): 观测 -> 网络推理 -> 写ctrl_
  void RlPolicy(uint32_t tick_ms);

  Motor* wheel_l_;
  Motor* wheel_r_;
  servo* leg_l_front_;
  servo* leg_l_back_;
  servo* leg_r_front_;
  servo* leg_r_back_;
  IMU* imu_;
};

#endif  // MINI_WHEEL_LEGGED_H
