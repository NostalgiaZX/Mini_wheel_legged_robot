/**
 ******************************************************************************
 * @file    mini_wheel_legged.h
 * @brief   Mini 轮腿小车控制逻辑(角速度/角度/速度/腿高四环级联 + 跳跃状态机)
 ******************************************************************************
 */

#ifndef MINI_WHEEL_LEGGED_H
#define MINI_WHEEL_LEGGED_H

#include <cstdint>

#include "app/leg_kinematics.h"
#include "app/servo.h"
#include "base/common/pid.h"
#include "base/imu/imu.h"
#include "base/motor/motor.h"

class MiniWheelLegged {
 public:
  enum class JumpPhase {
    kNone,     // 未在跳跃
    kBurst,    // 阶段1: 蹬腿爆发
    kAirPrep,  // 阶段2: 空中准备(轻微伸腿)
    kLanding   // 阶段3: 落地缓冲(缓慢收腿)
  };

  MiniWheelLegged(Motor* wheel_l, Motor* wheel_r, servo* leg_l_front,
                  servo* leg_l_back, servo* leg_r_front, servo* leg_r_back,
                  IMU* imu);

  // 舵机/电机一次性初始化(运行模式、扭矩开关等)
  void Init();
  // 按1ms周期调用, 内部按tick_ms分频驱动5ms/20ms环
  void Handle(uint32_t tick_ms);

  // 触发一次跳跃(3阶段状态机自动推进)
  void JumpStart();

  // 对外目标, 供后续RC/导航接入(暂无输入源, 先占位)
  float target_velocity = 0.f;      // 期望车速, m/s, 前进为正
  float target_yaw_velocity = 0.f;  // 期望偏航角速度, dps(占位, 未接入转向)

  // PID(2026-12-22辨识 + 2024 MJCF, 2026-12-29质量/参数大范围域随机化鲁棒性整定;
  // 3508去掉减速箱, 电机输出轴直连轮子: |ratio|=1时targetTorque即轮轴力矩N*m,
  // C620限幅±0.3125N*m)
  // 符号约定: torque_output_>0=两轮前进方向力矩指令; 各轮方向由motor_monitor.cpp中
  // wheel_l/wheel_r的ratio符号(1或-1)标定, 同时归一化力矩输出与轮速反馈方向.
  // phi0>0=足端向前, speed_fdb_=前进方向车速m/s(由kfSpeed换算).
  PID pid_wz{-1.6e-3f, 0.f, 0.f, 0.f, 0.18f};        // 1ms, N*m/dps, 限幅0.18N*m/轮(抓地极限内)
  PID pid_pitch{11.f, 0.f, 0.f, 0.f, 200.f};         // 5ms, 输出期望角速度dps, dps/deg
  PID pid_speed{-0.42f, -0.004f, 0.f, 40.f, 0.35f};  // 20ms, rad/(m/s), 输出phi0(rad), 实际由phi0_limit_deg限幅
  PID pid_roll{2.0e-5f, 0.f, 1.2e-3f, 0.f, 1.0e-3f};  // 5ms增量式PD, kp[m/deg/拍], kd[m/deg], out_max[m/拍]

  // 五连杆几何参数(默认值已按 2024.xml 校对)
  FiveBarGeometry leg_geo;

  // 腿部虚拟坐标的标称值/限幅
  float L0_nominal = 0.121053f;  // 站立腿长(电机连线中点到轮轴)
  float L0_diff_limit = 0.015f;  // roll平衡左右腿长差限幅(防增量积分饱和)
  // 跳跃暂时关闭, 以下参数与状态机保留待后续启用
  float L0_jump_extend = 0.22f;  // 跳跃爆发阶段腿长
  float L0_jump_prep = 0.17f;    // 空中准备阶段腿长
  float phi0_limit_deg = 20.f;   // 腿摆角(来自速度环解耦量)限幅

  // 跳跃各阶段时长(ms, 占位值)
  uint32_t jump_burst_ms = 80;
  uint32_t jump_air_prep_ms = 200;
  uint32_t jump_landing_ms = 150;

  // ------ 以下为观测/中间量, 全部做成公开成员方便调试时直接查看(RTT/CMSIS view等) ------
  // 传感器反馈原始值
  float pitch_fdb_ = 0.f;          // 实际俯仰角反馈, deg
  float roll_fdb_ = 0.f;           // 实际横滚角反馈, deg
  float wy_fdb_ = 0.f;             // 实际俯仰角速度反馈, dps
  float wheel_l_speed_fdb_ = 0.f;  // 左轮kfSpeed(dps, 已按ratio符号归一化, 前进应为正)
  float wheel_r_speed_fdb_ = 0.f;  // 右轮kfSpeed(dps, 已按ratio符号归一化, 前进应为正)
  float speed_fdb_ = 0.f;          // 左右轮前进方向车速均值, m/s(速度环反馈量)

  // 实际腿部虚拟状态(正解反馈, 调试用): 由舵机status_.angle(即标定偏置后的
  // 五边形内角真实角度, 而非舵机自身原始角度)做正解得到, 和下发目标(L0/phi0)对比
  // 可以看出舵机跟随误差
  LegVirtualState leg_l_state_fdb_;
  LegVirtualState leg_r_state_fdb_;

  // 四个环的输出(中间量)
  float wz_disturbance_ = 0.f;  // 角度环输出, 叠加到角速度环目标
  float torque_output_ = 0.f;   // 角速度环输出, 实际下发给两轮的力矩
  float phi0_offset_ = 0.f;     // 速度环输出, 左右腿同号叠加到phi0
  float L0_diff_ = 0.f;         // 腿高环输出, 左右腿反号叠加到L0

  // 跳跃状态机当前状态(调试查看用; 当前跳跃已关闭)
  JumpPhase jump_phase_ = JumpPhase::kNone;
  uint32_t jump_phase_start_ms_ = 0;

 private:
  void UpdateAngularVelocityLoop();  // 1ms: 角速度环 -> 轮毂target_torque
  void UpdateAngleLoop();            // 5ms: 角度环 -> 角速度环目标扰动
  void UpdateSpeedLoop();            // 20ms: 速度环 -> 腿摆角偏移(解耦)
  void UpdateLegHeightLoop();        // 5ms: roll平衡 -> 左右腿长差分
  void UpdateJump(uint32_t tick_ms);
  void ApplyLegTargets();  // 用当前L0/phi0目标做逆解, 写入4个舵机target_angle_deg_
  void UpdateLegFeedback();  // 用舵机status_.angle做正解, 更新leg_l/r_state_fdb_

  Motor* wheel_l_;
  Motor* wheel_r_;
  servo* leg_l_front_;
  servo* leg_l_back_;
  servo* leg_r_front_;
  servo* leg_r_back_;
  IMU* imu_;

  // 跳跃期间角度环/速度环P增益减半, 结束后恢复
  float pid_pitch_kp_backup_ = 0.f;
  float pid_speed_kp_backup_ = 0.f;
};

#endif  // MINI_WHEEL_LEGGED_H
