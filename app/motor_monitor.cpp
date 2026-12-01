/**
 ******************************************************************************
 * @file    motor_monitor.cpp/h
 * @brief   Motor parameter, id config and management. 电机参数id配置和统一管理
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/motor_monitor.h"

#include <cmath>

#include "app/_robot_switch.h"
#include "base/common/math.h"

// Motor parameter config
// 电机参数配置

float TorqueToC620Intensity(const Motor& motor, const float& torque,
                            const float& speed = 0) {
  // 从最后轮子的扭矩输出到发送给3508的控制量
  // 系数计算方式：k = 线性映射系数/转矩系数
  // 其中 线性映射系数 = 控制量最大值/Imax = 16384/20
  // 3508电机屁股(无减速箱)在19.2减速比下的转矩系数为0.3
  // 转矩系数 = 0.3 / 19.2
  // 在这里的扭矩是转子输出端的扭矩
  // torque * (16384.f / 20.f) / (0.3f / 19.2f * fabs(motor.ratio_));
  return math::limitAbs(torque * 52428.8f / fabs(motor.ratio_), 16384);
}

float TorqueTo_DM8009_Intensity(const Motor& motor, const float& torque,
                                const float& speed = 0) {
  //float intensity = torque * 312.68f / fabs(motor.ratio_);
  //return intensity;
  // 系数计算方式：k = 线性映射系数/转矩系数
  // 其中 线性映射系数 = 控制量最大值/Imax = 10000/41
  // 转矩系数 = 1.5*极对数*磁链*减速比*齿轮系数 = 1.5*21*0.004522*9*1
#if ROBOT_NATIONAL_BLACK
  constexpr float RatioMin = 1.4f;  // hip=1.4, knee=1.5
#else
  constexpr float RatioMin = 1.f;    // 无差比，相同削顶
#endif
  constexpr float k = 0.1f;
  const float r = RatioMin / fabs(motor.ratio_);
  const float intensity_max =
      10000.f * (r + k * (1.f - r));
  return math::limitAbs(torque * 312.68f / fabs(motor.ratio_), intensity_max);
}

// 电机停转速度上限(dps)
const float motor_stop_rotate_speed_thres = 1200;

// DM8009电机参数
namespace dm8009 {
// position limit(rad)
const float p_min = -12.566f;
const float p_max = 12.566f;
// velocity limit(rad/s)
const float v_min = -45;
const float v_max = 45;
// PD param limit
const float kp_min = 0;
const float kp_max = 500;
const float kv_min = 0;
const float kv_max = 5;
// feedforward torque limit(N·m)
const float t_ff_min = -54;
const float t_ff_max = 54;
// feedback torque limit(N·m)
const float t_min = -54;
const float t_max = 54;
}  // namespace dm8009

// DM6006电机参数
namespace dm6006 {
// position limit(rad)
const float p_min = -12.566f;
const float p_max = 12.566f;
// velocity limit(rad/s)
const float v_min = -45;
const float v_max = 45;
// PD param limit
const float kp_min = 0;
const float kp_max = 500;
const float kv_min = 0;
const float kv_max = 5;
// feedforward torque limit(N·m)
const float t_ff_min = -12;
const float t_ff_max = 12;
// feedback torque limit(N·m)
const float t_min = -12;
const float t_max = 12;
}  // namespace dm6006

// Chassis wheel motor 底盘轮电机
const Motor::KFParam_t wheel_kf_param(2, 1e4, 1, 0.75, 50);

// Chassis joint motor 底盘关节电机
const Motor::KFParam_t joint_kf_param(2, 1e4, 1, 0.75, 50);

// GM6020电机在数组中的位置 = 电机ID + 4

// 电机实例化及ID配置
#if ROBOT_LEAGUE_HERO
// Chassis wheel motor 底盘轮电机
Motor wheel_l(Motor::M3508, 16.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
Motor wheel_r(Motor::M3508, -16.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
// Chassis joint motor 底盘关节电机
Motor hip_l(Motor::MIT, -1.0f, Motor::TORQUE, PID(), PID(), true);
Motor hip_r(Motor::MIT, 1.0f, Motor::TORQUE, PID(), PID(), true);
Motor knee_l(Motor::MIT, -1.0f, Motor::TORQUE, PID(), PID(), true);
Motor knee_r(Motor::MIT, 1.0f, Motor::TORQUE, PID(), PID(), true);
// Friction wheel motors 摩擦轮电机
const PID fricl_spid(4, 0, 0, 0, 16384);
const PID fricr_spid(4, 0, 0, 0, 16384);
Motor FRICL(Motor::M3508, -1, Motor::SPEED,  // type, ratio, method
            PID(), fricl_spid);              // ppid, spid
Motor FRICR(Motor::M3508, -1, Motor::SPEED,  // type, ratio, method
            PID(), fricr_spid);              // ppid, spid
// Stir motor 拨盘电机
Motor STIR(Motor::LK_MG4005, -10, Motor::POSITION_SPEED,  // type, ratio, method
           PID(1025, 0, 8000, 0, 14000, 0.1),             // ppid
           PID(0.08, 0, 0, 0, 1250));                     // spid
// Gimbal motor 云台电机
Motor GMY(Motor::GM6020_CURRENT, -1,
          Motor::POSITION_SPEED,            // type, ratio, method
          PID(30, 0.3, 110, 20, 480, 0.1),  // ppid
          PID(230, 0, 0, 500, 30000),       // spid
          false);                           // use kf
Motor GMP(Motor::GM6020_CURRENT, 1,
          Motor::POSITION_SPEED,          // type, ratio, method
          PID(22, 1, 300, 5, 1800, 0.1),  // ppid
          PID(120, 1, 0, 500, 30000),     // spid
          false);                         // use kf
// DJI电机ID配置，M3508，M2006可配置范围为1~8，GM6020可配置范围为5~11
Motor* can1_dji_motor[11] = {
    &FRICL,   // id:1
    &FRICR,   // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    &GMY,     // id:5
    &GMP,     // id:6
    nullptr,  // id:7
    nullptr,  // id:8
    nullptr,  // id:9
    nullptr,  // id:10
    nullptr   // id:11
};
Motor* can2_dji_motor[11] = {
    nullptr,   // id:1
    nullptr,   // id:2
    nullptr,   // id:3
    nullptr,   // id:4
    nullptr,   // id:5
    &wheel_r,  // id:6
    &wheel_l,  // id:7
    nullptr,   // id:8
    nullptr,   // id:9
    nullptr,   // id:10
    nullptr    // id:11
};

// DM一拖四协议电机ID配置
Motor* can1_dm_motor[8] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
};
Motor* can2_dm_motor[8] = {
    &knee_l,  // id:1
    &hip_l,   // id:2
    &hip_r,   // id:3
    &knee_r,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
};

// LK协议电机ID配置
LKMotorDriver lk_motor_driver[] = {LKMotorDriver(&STIR, &hcan1, 0x146)};

#elif ROBOT_NATIONAL_SILVER
// Chassis wheel motor 底盘轮电机
Motor wheel_l(Motor::M3508, 16.3f, Motor::TORQUE, PID(), PID(), false,
              wheel_kf_param, TorqueToC620Intensity);
Motor wheel_r(Motor::M3508, -13.3f, Motor::TORQUE, PID(), PID(), false,
              wheel_kf_param, TorqueToC620Intensity);
// Chassis joint motor 底盘关节电机
Motor hip_l(Motor::DM8009, -1.0f, Motor::TORQUE, PID(), PID(), false,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor hip_r(Motor::DM8009, 1.0f, Motor::TORQUE, PID(), PID(), false,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_l(Motor::DM8009, -1.0f, Motor::TORQUE, PID(), PID(), false,
             joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_r(Motor::DM8009, 1.0f, Motor::TORQUE, PID(), PID(), false,
             joint_kf_param, TorqueTo_DM8009_Intensity);
// Friction wheel motors 摩擦轮电机
const PID fricl_spid(4, 0, 0, 0, 16384);
const PID fricr_spid(4, 0, 0, 0, 16384);
Motor FRICL(Motor::M3508, -1, Motor::SPEED, PID(), fricl_spid, false);
Motor FRICR(Motor::M3508, -1, Motor::SPEED, PID(), fricr_spid, false);
// Stir motor 拨盘电机
Motor STIR(Motor::LK_MG4005, -10, Motor::POSITION_SPEED,
           PID(55, 1, 1000, 500, 20000, 0.1), PID(0.7, 0, 0, 0, 1000), false);
// Gimbal motor 云台电机
Motor GMY(Motor::GM6020_VOLTAGE, -1, Motor::POSITION_SPEED,
          PID(35, 0.3, 90, 20, 480, 0.1), PID(230, 0, 0, 500, 30000), false);
Motor GMP(Motor::GM6020_VOLTAGE, 1, Motor::POSITION_SPEED,
          PID(25, 0.5, 350, 5, 1800, 0.1), PID(120, 1, 0, 500, 30000), false);
// DJI电机ID配置，M3508，M2006可配置范围为1~8，GM6020可配置范围为5~11
Motor* can1_dji_motor[11] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    &GMY,     // id:5
    &GMP,     // id:6
    &FRICL,   // id:7
    &FRICR,   // id:8
    nullptr,  // id:9
    nullptr,  // id:10
    nullptr   // id:11
};
Motor* can2_dji_motor[11] = {
    nullptr,   // id:1
    nullptr,   // id:2
    nullptr,   // id:3
    nullptr,   // id:4
    &wheel_r,  // id:5
    &wheel_l,  // id:6
    nullptr,   // id:7
    nullptr,   // id:8
    nullptr,   // id:9
    nullptr,   // id:10
    nullptr    // id:11
};

// DM一拖四协议电机ID配置
Motor* can1_dm_motor[8] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
};
Motor* can2_dm_motor[8] = {
    &knee_l,  // id:1
    &hip_l,   // id:2
    &hip_r,   // id:3
    &knee_r,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
};

// LK协议电机ID配置
LKMotorDriver lk_motor_driver[] = {LKMotorDriver(&STIR, &hcan1, 0x146)};

#elif ROBOT_NATIONAL_BLACK
// Chassis wheel motor 底盘轮电机
Motor wheel_l(Motor::M3508, 16.3f, Motor::TORQUE, PID(), PID(), false,
              wheel_kf_param, TorqueToC620Intensity);
Motor wheel_r(Motor::M3508, -16.3f, Motor::TORQUE, PID(), PID(), false,
              wheel_kf_param, TorqueToC620Intensity);
// Chassis joint motor 底盘关节电机
Motor hip_l(Motor::DM8009, -1.f, Motor::TORQUE, PID(), PID(), false,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor hip_r(Motor::DM8009, 1.f, Motor::TORQUE, PID(), PID(), false,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_l(Motor::DM8009, -1.f, Motor::TORQUE, PID(), PID(), false,
             joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_r(Motor::DM8009, 1.f, Motor::TORQUE, PID(), PID(), false,
             joint_kf_param, TorqueTo_DM8009_Intensity);
// Friction wheel motors 摩擦轮电机
const PID fricl_spid(4, 0, 0, 0, 16384);
const PID fricr_spid(4, 0, 0, 0, 16384);
Motor FRICL(Motor::M3508, -1, Motor::SPEED, PID(), fricl_spid, false);
Motor FRICR(Motor::M3508, -1, Motor::SPEED, PID(), fricr_spid, false);
// Stir motor 拨盘电机
Motor STIR(Motor::LK_MG4005, -10, Motor::POSITION_SPEED,
           PID(48, 0.55, 1300, 45, 20000, 0.3), PID(0.7, 0, 0, 0, 1000), false);
// Gimbal motor 云台电机
Motor GMY(Motor::GM6020_VOLTAGE, -1, Motor::POSITION_SPEED,
          PID(32, 0.31, 65, 15, 480, 0.1), PID(300, 0, 0, 500, 30000), false);
Motor GMP(Motor::GM6020_VOLTAGE, 1, Motor::POSITION_SPEED,
          PID(38, 0.3, 360, 8, 1800, 0.1), PID(145, 0, 0, 0, 30000), false);
// DJI电机ID配置，M3508，M2006可配置范围为1~8，GM6020可配置范围为5~11
Motor* can1_dji_motor[11] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    &GMY,     // id:5
    &GMP,     // id:6
    &FRICL,   // id:7
    &FRICR,   // id:8
    nullptr,  // id:9
    nullptr,  // id:10
    nullptr   // id:11
};
Motor* can2_dji_motor[11] = {
    nullptr,   // id:1
    nullptr,   // id:2
    nullptr,   // id:3
    nullptr,   // id:4
    nullptr,   // id:5
    &wheel_l,  // id:6
    &wheel_r,  // id:7
    nullptr,   // id:8
    nullptr,   // id:9
    nullptr,   // id:10
    nullptr    // id:11
};

// DM一拖四协议电机ID配置
Motor* can1_dm_motor[8] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
};
Motor* can2_dm_motor[8] = {
    &hip_r,  // id:1 hip_r
    &knee_r,   // id:2 knee_r
    &knee_l,   // id:3 knee_l
    &hip_l,  // id:4 hip_l
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
};

// LK协议电机ID配置
LKMotorDriver lk_motor_driver[] = {LKMotorDriver(&STIR, &hcan1, 0x141)};

#elif ROBOT_NATIONAL_GOLD
// Chassis wheel motor 底盘轮电机
Motor wheel_l(Motor::M3508, 16.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
Motor wheel_r(Motor::M3508, -16.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
// Chassis joint motor 底盘关节电机
Motor hip_l(Motor::DM8009, -1.f, Motor::TORQUE, PID(), PID(), false,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor hip_r(Motor::DM8009, 1.f, Motor::TORQUE, PID(), PID(), false,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_l(Motor::DM8009, -1.f, Motor::TORQUE, PID(), PID(), false,
             joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_r(Motor::DM8009, 1.f, Motor::TORQUE, PID(), PID(), false,
             joint_kf_param, TorqueTo_DM8009_Intensity);
// Friction wheel motors 摩擦轮电机
const PID fricl_spid(4, 0, 0, 0, 16384);
const PID fricr_spid(4, 0, 0, 0, 16384);
Motor FRICL(Motor::M3508, -1, Motor::SPEED, PID(), fricl_spid, false);
Motor FRICR(Motor::M3508, -1, Motor::SPEED, PID(), fricr_spid, false);
// Stir motor 拨盘电机
Motor STIR(Motor::LK_MG4005, -10, Motor::POSITION_SPEED,
           PID(50, 0.7, 1200, 100, 20000, 0.4), PID(0.7, 0, 0, 0, 1000), false);
// Gimbal motor 云台电机
Motor GMY(Motor::GM6020_CURRENT, -1, Motor::POSITION_SPEED,
          PID(30, 0.5, 250, 50, 480, 0.1), PID(190, 0, 0, 500, 30000), false);
Motor GMP(Motor::GM6020_CURRENT, 1, Motor::POSITION_SPEED,
          PID(45, 0.4, 350, 50, 1800, 0.1), PID(120, 1, 0, 500, 30000), false);

// DJI电机ID配置，M3508，M2006可配置范围为1~8，GM6020可配置范围为5~11
Motor* can1_dji_motor[11] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,   // id:7
    nullptr,   // id:8
    nullptr,     // id:9
    nullptr,     // id:10
    nullptr   // id:11
};
Motor* can2_dji_motor[11] = {
    nullptr,   // id:1
    nullptr,   // id:2
    nullptr,   // id:3
    nullptr,   // id:4
    nullptr,  // id:5
    nullptr,   // id:6
    nullptr,  // id:7
    nullptr,   // id:8
    nullptr,   // id:9
    nullptr,   // id:10
    nullptr    // id:11
};

// DM一拖四协议电机ID配置
Motor* can1_dm_motor[8] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
};
Motor* can2_dm_motor[8] = {
    nullptr,  // id:1
    nullptr,   // id:2
    nullptr,   // id:3
    nullptr,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
};

// LK协议电机ID配置
LKMotorDriver lk_motor_driver[] = {LKMotorDriver(&STIR, &hcan1, 0x141)};

#endif

// G431 FOC驱动板电机(位置+速度双环, 反馈位置rad/速度rad/s), 挂载在CAN1
// 对应电机板CAN_MOTOR_ID=1/2, 请根据实际用途重命名/配置
// ppid_: 目标角度(deg) -> 目标转速(dps), 输出限幅为占位值, 需按实际负载调试
// spid_: 目标转速(dps) -> 目标电流(A), 输出限幅即为max_intensity(8A, 与电机板电流限幅一致)
const PID g431_ppid(5, 0, 0, 0, 300);          // kp,ki,kd,i_max,out_max(dps)
const PID g431_spid(0.05, 0, 0, 0.5, 8);       // kp,ki,kd,i_max,out_max(A)
Motor g431_motor1(Motor::G431_FOC, 1.0f, Motor::POSITION_SPEED, g431_ppid,
                  g431_spid, false);
Motor g431_motor2(Motor::G431_FOC, 1.0f, Motor::POSITION_SPEED, g431_ppid,
                  g431_spid, false);
Motor* can1_g431_motor[2] = {
    &g431_motor1,  // id:1 (CAN_MOTOR_ID=1)
    &g431_motor2,  // id:2 (CAN_MOTOR_ID=2)
};
Motor* can2_g431_motor[2] = {
    nullptr,  // id:1
    nullptr,  // id:2
};

DJIMotorDriver dji_motor_driver(can1_dji_motor, can2_dji_motor);
MITMotorDriver mit_motor_driver[] = {};
DMMotorDriver dm_motor_driver(can1_dm_motor, can2_dm_motor);
G431MotorDriver g431_motor_driver(can1_g431_motor, can2_g431_motor);

MotorConnection motor_connection;

// Stop and shut off all motors
// 所有电机先停转再断电
void allMotorsStopShutoff(void) {
  for (int i = 0; i < 11; i++) {
    if (can1_dji_motor[i] != nullptr &&
        can1_dji_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can1_dji_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can1_dji_motor[i]->mode_ = Motor::STOP;
      } else {
        can1_dji_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
    if (can2_dji_motor[i] != nullptr &&
        can2_dji_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can2_dji_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can2_dji_motor[i]->mode_ = Motor::STOP;
      } else {
        can2_dji_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
  }
  for (int i = 0; i < 8; i++) {
    if (can1_dm_motor[i] != nullptr && can1_dm_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can1_dm_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can1_dm_motor[i]->mode_ = Motor::STOP;
      } else {
        can1_dm_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
    if (can2_dm_motor[i] != nullptr && can2_dm_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can2_dm_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can2_dm_motor[i]->mode_ = Motor::STOP;
      } else {
        can2_dm_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
  }
  for (int i = 0; i < sizeof(mit_motor_driver) / sizeof(MITMotorDriver); i++) {
    mit_motor_driver[i].motor_->mode_ = Motor::POWEROFF;
  }
  for (int i = 0; i < sizeof(lk_motor_driver) / sizeof(LKMotorDriver); i++) {
    //    lk_motor_driver[i].motor_->mode_ = Motor::POWEROFF;
    if (lk_motor_driver[i].motor_->mode_ != Motor::INIT) {
      if (fabs(lk_motor_driver[i].motor_->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        lk_motor_driver[i].motor_->mode_ = Motor::STOP;
      } else {
        lk_motor_driver[i].motor_->mode_ = Motor::POWEROFF;
      }
    }
  }
  for (int i = 0; i < 2; i++) {
    if (can1_g431_motor[i] != nullptr &&
        can1_g431_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can1_g431_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can1_g431_motor[i]->mode_ = Motor::STOP;
      } else {
        can1_g431_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
    if (can2_g431_motor[i] != nullptr &&
        can2_g431_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can2_g431_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can2_g431_motor[i]->mode_ = Motor::STOP;
      } else {
        can2_g431_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
  }
}

// Startup all motors
// 所有电机启动
void allMotorsOn(void) {
  for (int i = 0; i < 11; i++) {
    if (can1_dji_motor[i] != nullptr &&
        can1_dji_motor[i]->mode_ != Motor::INIT) {
      can1_dji_motor[i]->mode_ = Motor::WORKING;
    }
    if (can2_dji_motor[i] != nullptr &&
        can2_dji_motor[i]->mode_ != Motor::INIT) {
      can2_dji_motor[i]->mode_ = Motor::WORKING;
    }
  }
  for (int i = 0; i < 8; i++) {
    if (can1_dm_motor[i] != nullptr && can1_dm_motor[i]->mode_ != Motor::INIT) {
      can1_dm_motor[i]->mode_ = Motor::WORKING;
    }
    if (can2_dm_motor[i] != nullptr && can2_dm_motor[i]->mode_ != Motor::INIT) {
      can2_dm_motor[i]->mode_ = Motor::WORKING;
    }
  }
  for (int i = 0; i < sizeof(mit_motor_driver) / sizeof(MITMotorDriver); i++) {
    mit_motor_driver[i].motor_->mode_ = Motor::WORKING;
  }
  for (int i = 0; i < sizeof(lk_motor_driver) / sizeof(LKMotorDriver); i++) {
    lk_motor_driver[i].motor_->mode_ = Motor::WORKING;
  }
  for (int i = 0; i < 2; i++) {
    if (can1_g431_motor[i] != nullptr &&
        can1_g431_motor[i]->mode_ != Motor::INIT) {
      can1_g431_motor[i]->mode_ = Motor::WORKING;
    }
    if (can2_g431_motor[i] != nullptr &&
        can2_g431_motor[i]->mode_ != Motor::INIT) {
      can2_g431_motor[i]->mode_ = Motor::WORKING;
    }
  }
}

// Reset all motors.
// 电机统一初始化
void allMotorsInit(void) {
  dji_motor_driver.idConfig();
  for (int i = 0; i < 11; i++) {
    if (can1_dji_motor[i] != nullptr) {
      can1_dji_motor[i]->reset();
    }
    if (can2_dji_motor[i] != nullptr) {
      can2_dji_motor[i]->reset();
    }
  }
  dm_motor_driver.idConfig();
  for (int i = 0; i < 8; i++) {
    if (can1_dm_motor[i] != nullptr) {
      can1_dm_motor[i]->reset();
    }
    if (can2_dm_motor[i] != nullptr) {
      can2_dm_motor[i]->reset();
    }
  }
  for (int i = 0; i < sizeof(mit_motor_driver) / sizeof(MITMotorDriver); i++) {
    mit_motor_driver[i].motor_->reset();
    mit_motor_driver[i].setCmd(mitmotor::MOTOR_MODE);
  }
  for (int i = 0; i < sizeof(lk_motor_driver) / sizeof(LKMotorDriver); i++) {
    lk_motor_driver[i].motor_->reset();
    lk_motor_driver[i].add_cmd(lk_motor::CmdType_e::CLEAR_ERROR);
    lk_motor_driver[i].add_cmd(lk_motor::CmdType_e::OPERATE);
    lk_motor_driver[i].add_cmd(lk_motor::CmdType_e::READ_STATE);
  }
  g431_motor_driver.idConfig();
  for (int i = 0; i < 2; i++) {
    if (can1_g431_motor[i] != nullptr) {
      can1_g431_motor[i]->reset();
    }
    if (can2_g431_motor[i] != nullptr) {
      can2_g431_motor[i]->reset();
    }
  }
}

// Handle all motors. Called in motorTask
// 电机统一处理，在motorTask中调用
void allMotorsHandle(void) {
  for (int i = 0; i < 11; i++) {
    if (can1_dji_motor[i] != nullptr) {
      can1_dji_motor[i]->handle();
    }
    if (can2_dji_motor[i] != nullptr) {
      can2_dji_motor[i]->handle();
    }
  }
  for (int i = 0; i < 8; i++) {
    if (can1_dm_motor[i] != nullptr) {
      can1_dm_motor[i]->handle();
    }
    if (can2_dm_motor[i] != nullptr) {
      can2_dm_motor[i]->handle();
    }
  }
  for (int i = 0; i < sizeof(mit_motor_driver) / sizeof(MITMotorDriver); i++) {
    // call motor::handle() through MITMotorDriver::handle()
    mit_motor_driver[i].handle();
  }
  for (int i = 0; i < sizeof(lk_motor_driver) / sizeof(LKMotorDriver); i++) {
    lk_motor_driver[i].handle();
  }
  for (int i = 0; i < 2; i++) {
    if (can1_g431_motor[i] != nullptr) {
      can1_g431_motor[i]->handle();
    }
    if (can2_g431_motor[i] != nullptr) {
      can2_g431_motor[i]->handle();
    }
  }
  allMotorsConnection();
}

// Check CAN channel and id of received CAN message
// 校验接收信息的CAN通道和ID，调用对应回调函数
void motorsCanRxMsgHandle(CAN_HandleTypeDef* hcan,
                          CAN_RxHeaderTypeDef rx_header, uint8_t* rx_data) {
  if (dji_motor_driver.canRxMsgCheck(hcan, rx_header)) {
    dji_motor_driver.canRxMsgCallback(hcan, rx_header, rx_data);
  }
  if (dm_motor_driver.canRxMsgCheck(hcan, rx_header)) {
    dm_motor_driver.canRxMsgCallback(hcan, rx_header, rx_data);
  }
  for (int i = 0; i < sizeof(mit_motor_driver) / sizeof(MITMotorDriver); i++) {
    if (mit_motor_driver[i].canRxMsgCheck(hcan, rx_header)) {
      mit_motor_driver[i].canRxMsgCallback(hcan, rx_header, rx_data);
    }
  }
  for (int i = 0; i < sizeof(lk_motor_driver) / sizeof(LKMotorDriver); i++) {
    if (lk_motor_driver[i].canRxMsgCheck(hcan, rx_header)) {
      lk_motor_driver[i].canRxMsgCallback(hcan, rx_header, rx_data);
    }
  }
  if (g431_motor_driver.canRxMsgCheck(hcan, rx_header)) {
    g431_motor_driver.canRxMsgCallback(hcan, rx_header, rx_data);
  }
}

void allMotorsConnection() {
  motor_connection.bits.wheel_l = wheel_l.connect_.check();
  motor_connection.bits.wheel_r = wheel_r.connect_.check();
  motor_connection.bits.hip_l = hip_l.connect_.check();
  motor_connection.bits.hip_r = hip_r.connect_.check();
  motor_connection.bits.knee_l = knee_l.connect_.check();
  motor_connection.bits.knee_r = knee_r.connect_.check();
  motor_connection.bits.fricl = FRICL.connect_.check();
  motor_connection.bits.fricr = FRICR.connect_.check();
  motor_connection.bits.gmy = GMY.connect_.check();
  motor_connection.bits.gmp = GMP.connect_.check();
  motor_connection.bits.stir = STIR.connect_.check();
}
