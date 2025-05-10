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
#include "lib/arm_math/arm_math.h"

// Motor parameter config
// 电机参数配置

float TorqueToC620Intensity(const Motor& motor, const float& torque,
                            const float& speed = 0) {
  // 系数计算方式：k = 线性映射系数/转矩系数
  // 其中 线性映射系数 = 控制量最大值/Imax = 16384/20
  // 3508在19.2减速比下的转矩系数为0.3
  // 转矩系数 = 0.3 / 19.2
  // 在这里的扭矩是转子输出端的扭矩
  float intensity =
      torque * (16384.f / 20.f) / (0.3f / 19.2f * fabs(motor.ratio_));
  return intensity;
}

float TorqueTo_DM8009_Intensity(const Motor& motor, const float& torque,
                                const float& speed = 0) {
  float intensity = torque * 312.68f / fabs(motor.ratio_);
  // 系数计算方式：k = 线性映射系数/转矩系数
  // 其中 线性映射系数 = 控制量最大值/Imax = 10000/41
  // 转矩系数 = 1.5*极对数*磁链*减速比*齿轮系数 = 1.5*21*0.004522*9*1
  return intensity;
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
Motor wheel_l(Motor::M3508, 16.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
Motor wheel_r(Motor::M3508, -16.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
// Chassis joint motor 底盘关节电机
Motor hip_l(Motor::DM8009, -1.0f, Motor::TORQUE, PID(), PID(), true,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor hip_r(Motor::DM8009, 1.0f, Motor::TORQUE, PID(), PID(), true,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_l(Motor::DM8009, -1.0f, Motor::TORQUE, PID(), PID(), true,
             joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_r(Motor::DM8009, 1.0f, Motor::TORQUE, PID(), PID(), true,
             joint_kf_param, TorqueTo_DM8009_Intensity);
// Friction wheel motors 摩擦轮电机
const PID fricl_spid(4, 0, 0, 0, 16384);
const PID fricr_spid(4, 0, 0, 0, 16384);
Motor FRICL(Motor::M3508, -1, Motor::SPEED,  // type, ratio, method
            PID(), fricl_spid);              // ppid, spid
Motor FRICR(Motor::M3508, -1, Motor::SPEED,  // type, ratio, method
            PID(), fricr_spid);              // ppid, spid
// Stir motor 拨盘电机
Motor STIR(Motor::LK_MG4005, -1, Motor::POSITION_SPEED,  // type, ratio, method
           PID(550, 1, 1000, 1000, 20000, 0.1),          // ppid
           PID(0.07, 0, 0, 0, 1000));                    // spid
// Gimbal motor 云台电机
Motor GMY(Motor::GM6020_VOLTAGE, -1,
          Motor::POSITION_SPEED,            // type, ratio, method
          PID(30, 0.3, 110, 20, 480, 0.1),  // ppid
          PID(230, 0, 0, 500, 30000),       // spid
          false);                           // use kf
Motor GMP(Motor::GM6020_VOLTAGE, 1,
          Motor::POSITION_SPEED,            // type, ratio, method
          PID(25, 0.5, 350, 5, 1800, 0.1),  // ppid
          PID(120, 1, 0, 500, 30000),       // spid
          false);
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
Motor wheel_l(Motor::M3508, 13.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
Motor wheel_r(Motor::M3508, -13.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
// Chassis joint motor 底盘关节电机
Motor hip_l(Motor::DM8009, -1.0f, Motor::TORQUE, PID(), PID(), true,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor hip_r(Motor::DM8009, 1.0f, Motor::TORQUE, PID(), PID(), true,
            joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_l(Motor::DM8009, -1.0f, Motor::TORQUE, PID(), PID(), true,
             joint_kf_param, TorqueTo_DM8009_Intensity);
Motor knee_r(Motor::DM8009, 1.0f, Motor::TORQUE, PID(), PID(), true,
             joint_kf_param, TorqueTo_DM8009_Intensity);
// Friction wheel motors 摩擦轮电机
const PID fricl_spid(4, 0, 0, 0, 16384);
const PID fricr_spid(4, 0, 0, 0, 16384);
Motor FRICL(Motor::M3508, -1, Motor::SPEED,  // type, ratio, method
            PID(), fricl_spid);              // ppid, spid
Motor FRICR(Motor::M3508, -1, Motor::SPEED,  // type, ratio, method
            PID(), fricr_spid);              // ppid, spid
// Stir motor 拨盘电机
Motor STIR(Motor::LK_MG4005, -1, Motor::POSITION_SPEED,  // type, ratio, method
           PID(550, 1, 1000, 1000, 20000, 0.1),          // ppid
           PID(0.07, 0, 0, 0, 1000));                    // spid
// Gimbal motor 云台电机
Motor GMY(Motor::GM6020_VOLTAGE, -1,
          Motor::POSITION_SPEED,            // type, ratio, method
          PID(30, 0.3, 110, 20, 480, 0.1),  // ppid
          PID(230, 0, 0, 500, 30000),       // spid
          false);                           // use kf
Motor GMP(Motor::GM6020_VOLTAGE, 1,
          Motor::POSITION_SPEED,            // type, ratio, method
          PID(25, 0.5, 350, 5, 1800, 0.1),  // ppid
          PID(120, 1, 0, 500, 30000),       // spid
          false)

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

#elif ROBOT_REGIONAL_GOLD
// Chassis wheel motor 底盘轮电机
Motor wheel_l(Motor::M3508, 13.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
Motor wheel_r(Motor::M3508, -13.3f, Motor::TORQUE, PID(), PID(), true,
              wheel_kf_param, TorqueToC620Intensity);
// Chassis joint motor 底盘关节电机
Motor hip_l(Motor::DM8009, -20.0f / 15, Motor::TORQUE, PID(0.2, 0.01, 0, 2, 5),
            PID(0.2, 0.01, 0, 2, 5), true,
            Motor::KFParam_t(2, 1e4, 1, 0.75, 50), TorqueTo_DM8009_Intensity);
Motor hip_r(Motor::DM8009, 20.0f / 15, Motor::TORQUE, PID(0.2, 0.01, 0, 2, 5),
            PID(0.2, 0.01, 0, 2, 5), true,
            Motor::KFParam_t(2, 1e4, 1, 0.75, 50), TorqueTo_DM8009_Intensity);
Motor knee_l(Motor::DM8009, -20.0f / 16, Motor::TORQUE, PID(0.2, 0.01, 0, 2, 5),
             PID(0.2, 0.01, 0, 2, 5), true,
             Motor::KFParam_t(2, 1e4, 1, 0.75, 50), TorqueTo_DM8009_Intensity);
Motor knee_r(Motor::DM8009, 20.0f / 16, Motor::TORQUE, PID(0.2, 0.01, 0, 2, 5),
             PID(0.2, 0.01, 0, 2, 5), true,
             Motor::KFParam_t(2, 1e4, 1, 0.75, 50), TorqueTo_DM8009_Intensity);
// Friction wheel motors 摩擦轮电机
const PID fricl_spid(4, 0, 0, 0, 16384);
const PID fricr_spid(4, 0, 0, 0, 16384);
Motor FRICL(Motor::M3508, -1, Motor::SPEED,  // type, ratio, method
            PID(), fricl_spid);              // ppid, spid
Motor FRICR(Motor::M3508, -1, Motor::SPEED,  // type, ratio, method
            PID(), fricr_spid);              // ppid, spid
// Stir motor 拨盘电机
Motor STIR(Motor::LK_MG4005, -10, Motor::POSITION_SPEED,  // type, ratio, method
           PID(55, 1, 1000, 1000, 20000, 0.1),            // ppid
           PID(0.7, 0, 0, 0, 1000));                      // spid
// Gimbal motor 云台电机
Motor GMY(Motor::GM6020_CURRENT, -1,
          Motor::POSITION_SPEED,            // type, ratio, method
          PID(30, 0.3, 110, 20, 480, 0.1),  // ppid
          PID(180, 0, 0, 500, 30000),       // spid
          false);                           // use kf
Motor GMP(Motor::GM6020_CURRENT, 1,
          Motor::POSITION_SPEED,            // type, ratio, method
          PID(25, 0.5, 350, 5, 1800, 0.1),  // ppid
          PID(120, 1, 0, 500, 30000),       // spid
          false);

// DJI电机ID配置，M3508，M2006可配置范围为1~8，GM6020可配置范围为5~11
Motor* can1_dji_motor[11] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    &FRICL,   // id:7
    &FRICR,   // id:8
    &GMY,     // id:9
    &GMP,     // id:10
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
LKMotorDriver lk_motor_driver[] = {LKMotorDriver(&STIR, &hcan1, 0x141)};

#endif
DJIMotorDriver dji_motor_driver(can1_dji_motor, can2_dji_motor);
MITMotorDriver mit_motor_driver[] = {};
DMMotorDriver dm_motor_driver(can1_dm_motor, can2_dm_motor);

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
}
