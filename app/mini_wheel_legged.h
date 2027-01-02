/**
 ******************************************************************************
 * @file    mini_wheel_legged.h
 * @brief   Mini 轮腿小车控制逻辑(Observer -> Controller(RL策略) -> ApplyControlVector)
 ******************************************************************************
 */

#ifndef MINI_WHEEL_LEGGED_H
#define MINI_WHEEL_LEGGED_H

#include <cstdint>

#include "app/rl_policy.h"
#include "app/d56_control.h"
#include "app/servo.h"
#include "base/imu/imu.h"
#include "base/motor/motor.h"

class MiniWheelLegged {
 public:
  // 腿/轮的数组下标顺序与策略的观测/动作顺序严格一致, 不要改
  enum LegIdx : uint8_t { kLegRf = 0, kLegRb, kLegLb, kLegLf, kLegNum };
  enum WheelIdx : uint8_t { kWheelR = 0, kWheelL, kWheelNum };

  // 运行状态机
  enum State : uint8_t {
    kIdle,     // 失能: 保持腿目标, 轮力矩为零
    kRunning,  // 策略接管
  };

  // RL观测, Observer()采集填充(物理单位, 未归一化)
  struct Observation {
    float gravity_b[3];          // 机体系重力方向单位向量, 直立时≈(0,0,-1)
    float gyro[3];            // 机体系三轴角速度, rad/s
    float leg_angle_deg[4];      // 五连杆内角(deg), 顺序 右前/右后/左后/左前
    float leg_rate[4];           // 最新反馈的内角速度，rad/s
    float wheel_fwd_rate[2];     // 轮速(前进为正), rad/s, 顺序 右/左
    // 调试用原始量
    float pitch_deg;
    float roll_deg;
  };

  // RL动作, Controller()产出, ApplyControlVector()执行
  using ControlVector = d56::Targets;

  // 指令: 与训练端 WLRCommandCfg 同义, 范围也应落在训练范围内
  struct Command {
    float vx = 0.f;         // 前进速度, m/s   (训练范围 ±0.4)
    float wz = 0.f;         // 偏航角速度, rad/s (训练范围 ±1.0)
    float height = 0.117f;   // 机体离地高度, m  (训练范围 0.09~0.14)
  };

  MiniWheelLegged(Motor* wheel_l, Motor* wheel_r, servo* leg_l_front,
                  servo* leg_l_back, servo* leg_r_front, servo* leg_r_back,
                  IMU* imu);

  // 舵机/电机一次性初始化(运行模式、扭矩开关等)
  void Init();
  // Motor task is the sole writer on the bus. Never send constructor defaults.
  volatile bool servo_writes_ready_ = false;
  // 按5ms周期调用; 策略本身按 10ms(100Hz, 与训练一致)执行
  void Handle(uint32_t tick_ms);

  // 外部(遥控/上位机)写入指令
  Command cmd_{};


  // 观测/动作/状态公开, 方便调试时直接查看(RTT/CMSIS view等)
  Observation obs_{};
  ControlVector ctrl_{};
  State state_ = kIdle;
  float obs_vec_[kRlNumObs]{};  // 实际喂给网络的观测向量
  float act_[kRlNumAct]{};      // 策略原始输出
  float infer_us_ = 0.f;        // 单次推理耗时(us), 仅调试参考
  float selftest_err_ = -1.f;   // 上电自检: 黄金向量最大误差

 private:
  void Observer();
  void Controller(uint32_t tick_ms);
  void ApplyControlVector();
  // 观测装配 + 网络推理 + 动作映射
  void RlPolicy(uint32_t tick_ms);
  // 安全检查: 倾倒/掉线 -> 返回false
  bool SafetyOk() const;

  Motor* wheel_l_;
  Motor* wheel_r_;
  servo* leg_l_front_;
  servo* leg_l_back_;
  servo* leg_r_front_;
  servo* leg_r_back_;
  IMU* imu_;

  servo* legs_[kLegNum]{};    // 按 kLegRf/kLegRb/kLegLb/kLegLf 排好的舵机指针
  Motor* wheels_[kWheelNum]{};  // 按 kWheelR/kWheelL 排好的电机指针

  d56::SpeedPD speed_pd_[2]{};
  bool home_ready_ = false;
  uint32_t home_step_ms_ = 0;
  bool MoveToHome(uint32_t tick_ms);
  bool policy_phase_ = false;   // 5ms 调用的二分频标志
  uint32_t stable_since_ms_ = 0;
  uint32_t last_control_ms_ = 0;
};

#endif  // MINI_WHEEL_LEGGED_H
