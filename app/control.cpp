/**
 ******************************************************************************
 * @file    control.cpp/h
 * @brief   Robot control design. 机器人控制设计（模式/键位）
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "iwdg.h"

#include "app/_robot_switch.h"
#include "app/autoaim.h"
#include "app/board_comm.h"
#include "app/control.h"
#include "app/gimbal.h"
#include "app/imu_monitor.h"
#include "app/key_mapping.h"
#include "app/motor_monitor.h"
#include "app/shoot.h"
#include "app/wheel_legged_chassis.h"
#include "base/bsp/bsp_buzzer.h"
#include "base/bsp/bsp_led.h"
#include "base/cap_comm/cap_comm.h"
#include "base/common/math.h"
#include "base/cv_comm/cv_comm.h"
#include "base/imu/imu_comm.h"
#include "base/referee_comm/referee_comm.h"
#include "base/referee_comm/referee_ui.h"
#include "base/remote/remote.h"
#include "base/remote/wfly.h"
#include "base/servo/servo.h"
#include "base/tof_comm/tof_comm.h"

void iwdgHandler(bool iwdg_refresh_flag);
void robotPowerStateFSM(bool stop_flag);
void robotReset(void);
bool robotStartup(void);
void robotControl(void);
void boardLedHandle(void);
void boardBuzzerHandle();

#ifdef RF206S
extern WFLY rc;
#elif defined(DR16)
extern RC rc;
#endif
extern CVComm cv_comm;
extern CapComm ultra_cap;
extern RefereeComm referee;
extern UI ui;
extern BoardComm board_comm;
extern ImuComm imu_comm;
extern TOFComm tof_comm;

#if ROBOT_NATIONAL_SILVER
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
    51.06f - (78.35f), 51.06f - (164.53f), 113.06f - (147.08f),
    113.06f - (-116.19f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::SpringType::MPA15, chassis_joint_offset};
#elif ROBOT_NATIONAL_BLACK
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
    51.06f - (108.73f), 51.06f - (41.13f), 117.06f - (119.39f),
    117.06f - (-93.73f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::SpringType::MPA15, chassis_joint_offset};
#elif ROBOT_LEAGUE_HERO
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
    45.573f - (-26.7513371f), 45.573f - (118.688751f),
    101.923f - (-18.2919579f), 101.923f - (6.01452637f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::SpringType::MPA12, chassis_joint_offset};
#elif ROBOT_NATIONAL_GOLD
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
    47.45f - (-127.046f), 47.45f - (-99.272), 109.45f - (-139.175),
    109.45f - (169.849f)};
// ecd angle: hip_l:72.55 hip_r:78.62 knee_l:42.93 knee_r:318.56
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::SpringType::MPA15_GOLD, chassis_joint_offset};
#endif

WheelLeggedChassis chassis(kMechanicalDesign, &wheel_l, &wheel_r, &hip_l,
                           &hip_r, &knee_l, &knee_r, &body_imu, &ultra_cap,
                           &tof_comm, &referee);
Gimbal gimbal(&GMY, &GMP, &gimbal_imu);
Shoot shoot(&FRICL, &FRICR, &STIR);
BoardLed led;
Autoaim autoaim;
BoardBuzzer buzzer;

namespace remote {
const float chassis_speed_rate = 5e-3f;
const float gimbal_rate = 6e-4f;
const float top_speed = 15.f;  // rad/s
const float leg_length_rate = 2e-4f;
}  // namespace remote

namespace keyboard {
const float gimbal_rate = 3e-3f;
const float chassis_default_speed = 2.5f;
const float autoaim_adjust_rate = 0.2f;
const float leg_length_rate = 2e-4f;
}  // namespace keyboard

// 上电状态
enum RobotPowerState_e {
  STOP = 0,
  STARTUP = 1,
  WORKING = 2,
} robot_state;

// 初始化标志
bool robot_init_flag = false;

// 遥控器挡位记录
#ifdef RF206S
WFLY::RCSwitch last_rc_switch;
#endif
#ifdef DR16
RC::RCSwitch last_rc_switch;
RC::RCChannel last_rc_channel;
RCKey last_key;
int16_t last_mouse_z;
uint32_t last_change_time;
#endif

// 持续按下
bool IsPressed(const uint16_t key) {
  return (rc.key_ & key) == key;
}
// 上次按下
bool IsLastPressed(const uint16_t key) {
  return (last_key & key) == key;
}
// 新按下
bool IsNewPressed(const uint16_t key) {
  return IsPressed(key) && !IsLastPressed(key);
}

// 执行翻倒起身
bool IfExecuteSelfRecovery() {
  return (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP &&
          rc.channel_.dial_wheel < -500) ||
         (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID &&
          IsPressed(KEY_RESET));
}

// 控制初始化
void controlInit(void) {
  UART_HandleTypeDef* rc_uart = RC_UART;
  rc_uart->Init.BaudRate = 100000;
  rc_uart->Init.WordLength = UART_WORDLENGTH_9B;
#ifdef RF206S
  rc_uart->Init.StopBits = UART_STOPBITS_2;
#endif
#ifdef DR16
  rc_uart->Init.StopBits = UART_STOPBITS_1;
#endif
  rc_uart->Init.Parity = UART_PARITY_EVEN;
  rc_uart->Init.Mode = UART_MODE_RX;
  rc_uart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
  rc_uart->Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(rc_uart) != HAL_OK) {
    Error_Handler();
  }
  chassis.Initialize();
  led.init();
  buzzer.init();
  robot_state = STOP;
}

// 控制主循环
void controlLoop(void) {
  iwdgHandler(rc.connect_.check());
  robotPowerStateFSM(!rc.connect_.check() || rc.switch_.r == RC::DOWN ||
                     !board_comm.connect_.check());

  if (robot_state == STOP) {
    allMotorsStopShutoff();
    robotReset();
  } else if (robot_state == STARTUP) {
    allMotorsOn();                     // 电机上电
    robot_init_flag = robotStartup();  // 开机状态判断
  } else if (robot_state == WORKING) {
    allMotorsOn();   // 电机上电
    robotControl();  // 机器人控制
  }
  chassis.Handle();
  gimbal.handle();
  shoot.handle();
  autoaim.handle();
  cv_comm.handle();
  boardLedHandle();
  boardBuzzerHandle();

  if (IsPressed(KEY_CONFIGURE) && IsPressed(KEY_REFRESH_UI)) {
    ui.reload();
  }
}

// IWDG处理，true持续刷新，false进入STOP状态并停止刷新
void iwdgHandler(bool iwdg_refresh_flag) {
  if (!iwdg_refresh_flag) {
    robot_state = STOP;
  } else {
    HAL_IWDG_Refresh(&hiwdg);
  }
}

// STOP(断电，安全模式)/开机/正常运行 状态机
void robotPowerStateFSM(bool stop_flag) {
  if (robot_state == STOP) {
    if (!stop_flag) {
      robot_state = STARTUP;
    }
  } else if (robot_state == STARTUP) {
    if (stop_flag) {
      robot_state = STOP;
    } else if (robot_init_flag) {
      // 初始化/复位完成
      robot_state = WORKING;
    }
  } else if (robot_state == WORKING) {
    if (stop_flag) {
      robot_state = STOP;
    }
  }
}

// 重置各功能状态
void robotReset(void) {
  robot_init_flag = false;

  chassis.Initialize();

  gimbal.setMode(IMU_MODE);

  shoot.fricOff();

  autoaim.setState(false, false);
  cv_comm.mode_ = CVMode::AUTOAIM;

  last_rc_switch = rc.switch_;
}

void gimbalChassisStartup() {
  gimbal.need_full_init_ = !chassis.IsWideRangeStartupState();

  if (chassis.IsWideRangeStartupState()) {
    gimbal.init();
    gimbal.handle();
    if (IfExecuteSelfRecovery()) {
      chassis.Working();
    } else {
      chassis.Stop();
    }
  } else if (chassis.GetStartupState() ==
             WheelLeggedChassis::StartupState::ROTATE) {
    gimbal.init();
    gimbal.handle();
    if (!gimbal.initFinish()) {
      // when rotating leg will interfere with gimbal
      if (!(GMY.connect_.check() &&
            (fabs(math::degNormalize180(GMY.motor_data_.angle -
                                        gimbal.ref_.yaw)) <
             gimbal.yawInitSafeRange)) &&
          chassis.IsLegPossiblyInterfereWithGimbal()) {
        gimbal.Stop();
        chassis.Working();
      } else {
        chassis.Stop();
      }
    } else {
      chassis.Working();
    }
  } else {
    chassis.Working();
  }
}

bool robotStartup(void) {
  // 等待双板通信连通
  if (!board_comm.connect_.check()) {
    return false;
  }

  gimbal.need_full_init_ = !chassis.IsWideRangeStartupState();

#ifndef NO_GIMBAL
  gimbal.init();
  gimbal.handle();
  if (IfExecuteSelfRecovery()) {
    chassis.Working();
  } else {
    chassis.Stop();
  }
  if (chassis.GetStartupState() == WheelLeggedChassis::StartupState::ROTATE) {
    if (!(GMY.connect_.check() &&
          (fabs(
               math::degNormalize180(GMY.motor_data_.angle - gimbal.ref_.yaw)) <
           gimbal.yawInitSafeRange)) &&
        chassis.IsLegPossiblyInterfereWithGimbal()) {
      gimbal.yawStop();
      chassis.Working();
    } else {
      gimbal.Reset();
      chassis.Stop();
    }
  }
#endif

#if ROBOT_NATIONAL_SILVER || ROBOT_NATIONAL_BLACK || ROBOT_NATIONAL_GOLD
  shoot.initStir();
#endif
  shoot.setShootParam(120, 10);

  return gimbal.initFinish();
}

enum class SpinningTop { OFF, ON };

float target_velocity;
float target_yaw_velocity;  // rad/s
float chassis_error;        // rad
SpinningTop spinning_mode;
bool fixed_speed_mode = false;

bool boost_mode = false;

void ChassisTargetCalculation(float x, float y, SpinningTop mode) {
  float max_top_speed_use;
  if ((float)ultra_cap.rx_msg_.cap_voltage * 1e-3f < 18.f) {
    max_top_speed_use = remote::top_speed * 0.7f;
  } else if (referee.robot_status_.chassis_power_limit < 80) {
    max_top_speed_use = remote::top_speed * 0.9f;
  } else {
    max_top_speed_use = remote::top_speed;
  }

  if ((float)ultra_cap.rx_msg_.cap_voltage / 1000.f < 20.f) {
    boost_mode = false;
  } else if ((float)ultra_cap.rx_msg_.cap_voltage / 1000.f > 23.f) {
    boost_mode = true;
  }

  float top_speed_use = 0;
  static bool if_target_high = false;
  if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP) {
    top_speed_use = max_top_speed_use * (float)rc.channel_.dial_wheel / 660.f;
  } else {
    float feedback = math::deg2rad(body_imu.wzWorld());
    if (!if_target_high) {
      if (fabs(feedback) < max_top_speed_use * 0.3f) {
        if_target_high = true;
      }
    } else {
      if (fabs(feedback) > max_top_speed_use * 0.8f) {
        if_target_high = false;
      }
    }
    if (if_target_high) {
      top_speed_use = max_top_speed_use;
    } else {
      top_speed_use = 0.f;
    }
  }

  if (fixed_speed_mode || !boost_mode ||
      referee.robot_status_.chassis_power_limit < 60) {
    top_speed_use = 0.9f * max_top_speed_use;
  }

  static float gimbal_chassis_target = 0.f;
  if (fabs(x) > 0.01f || fabs(y) > 0.01f) {
    gimbal_chassis_target = math::rad2deg(atan2f(y, x));
  }

  // Calculate linear velocity
  float gimbal_chassis_diff = gimbal_chassis_target + GMY.motor_data_.angle;
  if (mode == SpinningTop::ON) {
    // 90: empirical compensation
    target_velocity =
        sqrtf(x * x + y * y) * cosf(math::deg2rad(gimbal_chassis_diff - 90));
    target_velocity = math::limit(target_velocity, -0.5f, 0.5f);
  } else {
    target_velocity = sqrtf(x * x + y * y) *
                      cosf(math::deg2rad(gimbal_chassis_diff)) *
                      fabs(cosf(math::deg2rad(gimbal_chassis_diff)));
  }

  // Calculate rotation
  if (mode == SpinningTop::OFF) {
    if (fabs(body_imu.wzWorld()) < 300.f) {
      if (chassis.GetChassisState() ==
              WheelLeggedChassis::ChassisMode::STEP_READY_200 ||
          chassis.GetChassisState() ==
              WheelLeggedChassis::ChassisMode::JUMP_READY ||
          chassis.GetFlyMode() == WheelLeggedChassis::FlyMode::ON) {
        gimbal_chassis_target = 0.f;
        chassis_error = math::deg2rad(math::degNormalize180(
            GMY.motor_data_.angle + gimbal_chassis_target));
        if (fabs(chassis_error) > 0.6f) {
          target_velocity = 0.f;
        }
      } /*else if (cv_comm.mode_ == CVMode::ENERGY) {
        gimbal_chassis_target = 45.f;
        chassis_error = math::deg2rad(math::degNormalize180(
            GMY.motor_data_.angle + gimbal_chassis_target));
      }*/
      else {
        chassis_error = math::deg2rad(math::degNormalize180(
            GMY.motor_data_.angle + gimbal_chassis_target));
        chassis_error = fabs(chassis_error) > math::deg2rad(100.f)
                            ? math::radNormalizePI(chassis_error + PI)
                            : chassis_error;
      }
      target_yaw_velocity = 0.f;
    } else {
      // 停止陀螺降速
      target_velocity = 0.f;
      chassis_error = 0.f;
      target_yaw_velocity =
          math::limit(0.f, math::deg2rad(body_imu.wzWorld()) - 8.f,
                      math::deg2rad(body_imu.wzWorld()) + 8.f);
    }
  } else {
    if (fabs(x) < 0.01f && fabs(y) < 0.01f) {
      // 陀螺
      chassis_error = 0.f;
      target_yaw_velocity =
          math::limit(top_speed_use, math::deg2rad(body_imu.wzWorld()) - 5.f,
                      math::deg2rad(body_imu.wzWorld()) + 5.f);
    } else {
      // 陀螺平移
      chassis_error = 0.f;
      target_yaw_velocity = math::limit(
          0.6f * top_speed_use, math::deg2rad(body_imu.wzWorld()) - 1.5f,
          math::deg2rad(body_imu.wzWorld()) + 1.5f);
    }
  }
}

// 机器人控制
void robotControl(void) {
  if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
    chassis.race_mode_ = WheelLeggedChassis::RaceMode::ON;
  } else {
    chassis.race_mode_ = WheelLeggedChassis::RaceMode::OFF;
  }

  float l_col = math::deadBand((float)rc.channel_.l_col, -10, 10);
  float l_row = math::deadBand((float)rc.channel_.l_row, -10, 10);
  float r_col = math::deadBand((float)rc.channel_.r_col, -10, 10);
  float r_row = math::deadBand((float)rc.channel_.r_row, -10, 10);

  // 遥控器挡位左上右上
  if (rc.switch_.l == RC::UP && rc.switch_.r == RC::UP) {
    gimbalChassisStartup();
    chassis.two_wheels_mode_ = false;
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
#ifndef NO_GIMBAL
    ChassisTargetCalculation(r_col * remote::chassis_speed_rate,
                             -r_row * remote::chassis_speed_rate,
                             SpinningTop::OFF);
    chassis.SetTarget(
        target_velocity,
        target_yaw_velocity +
            math::deg2rad(gimbal.gm_yaw_->realSpeed()),  // 底盘前馈
        chassis_error);
#else
    chassis.SetTarget(
        (float)math::deadBand(rc.channel_.r_col, -10, 10) * remote::x_K, 0.f,
        (float)math::deadBand(rc.channel_.l_row, -10, 10) * -0.01f);
#endif
    if (rc.channel_.dial_wheel > 200) {
      chassis.AddLegLength(-remote::leg_length_rate);
    } else if (rc.channel_.dial_wheel < -200) {
      chassis.AddLegLength(remote::leg_length_rate);
    }

    if (rc.channel_.l_col < -600) {
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::ON);
    } else {
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
    }

    gimbal.addAngle(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

    shoot.fricOff();

    autoaim.setState(false, false);
    cv_comm.mode_ = CVMode::AUTOAIM;
  }
  // 遥控器挡位左中右上
  else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::UP) {
    gimbalChassisStartup();
    chassis.two_wheels_mode_ = false;
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::CONTROL);
#ifndef NO_GIMBAL
    ChassisTargetCalculation(r_col * remote::chassis_speed_rate,
                             -r_row * remote::chassis_speed_rate,
                             SpinningTop::OFF);
    chassis.SetTarget(target_velocity, target_yaw_velocity, chassis_error);
#else
    chassis.SetTarget(
        (float)math::deadBand(rc.channel_.r_col, -10, 10) * remote::x_K, 0.f,
        (float)math::deadBand(rc.channel_.l_row, -10, 10) * -0.01f);
#endif
    if (rc.channel_.dial_wheel < -200) {
      chassis.StepStart();
    } else if (rc.channel_.dial_wheel > 200) {
      chassis.ForceNormal();
    }
    chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
    chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);

    gimbal.addAngle(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

    shoot.fricOff();
    autoaim.setState(false, false);
    cv_comm.mode_ = CVMode::AUTOAIM;
  }
  // 遥控器挡位左下右上
  else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP) {
    gimbalChassisStartup();
    chassis.two_wheels_mode_ = false;
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
    ChassisTargetCalculation(
        r_col * remote::chassis_speed_rate, -r_row * remote::chassis_speed_rate,
        // fabs(rc.channel_.dial_wheel) > 10 ? SpinningTop::ON :
        SpinningTop::OFF);
    chassis.SetTarget(target_velocity, target_yaw_velocity, chassis_error);
    chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
#if ROBOT_NATIONAL_SILVER || ROBOT_NATIONAL_BLACK || ROBOT_NATIONAL_GOLD
    chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
    if (rc.channel_.dial_wheel < -200) {
      chassis.JumpStart();
    } else if (rc.channel_.dial_wheel > 200) {
      chassis.ForceNormal();
    }
#endif
    if (rc.channel_.l_col < -600) {
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::ON);
    } else {
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
    }
    if (rc.channel_.l_col > 600) {
      chassis.JumpStart();
    }

    gimbal.addAngle(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

    shoot.fricOff();

    autoaim.setState(false, false);
    cv_comm.mode_ = CVMode::AUTOAIM;
  }
  // 遥控器挡位左上右中
  else if (rc.switch_.l == RC::UP && rc.switch_.r == RC::MID) {
    chassis.SetTarget(0.f, 0.f, 0.f);
    chassis.Stop();
    gimbal.addAngle(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

    shoot.fricOn();
    shoot.setCD(50);
    if (rc.channel_.r_col <= -630) {
      shoot.shootOneBullet();
    } else if (rc.channel_.r_col >= 630 && last_rc_channel.r_col < 630) {
      shoot.shootOneBullet();
    }

    if (rc.channel_.dial_wheel > 600 && last_rc_channel.dial_wheel < 600) {
      shoot.ManualCalibration();
    }

    autoaim.setState(false, false);
    cv_comm.mode_ = CVMode::AUTOAIM;
  }
  // 遥控器挡位左中右中
  else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::MID) {
    chassis.SetTarget(0.f, 0.f, 0.f);
    chassis.Stop();
    gimbal.addAngle(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

    shoot.fricOn();
    shoot.setCD(50);

    if (last_rc_switch.l != rc.switch_.l || last_rc_switch.r != rc.switch_.r) {
      cv_comm.mode_ = CVMode::AUTOAIM;
    }
    if (rc.channel_.dial_wheel > 300) {
      cv_comm.mode_ = CVMode::ENERGY_DISTURB;
    } else if (rc.channel_.dial_wheel < -300) {
      cv_comm.mode_ = CVMode::ENERGY;
    }

    if (cv_comm.mode_ == CVMode::AUTOAIM) {
      if (rc.channel_.r_col <= -630) {
        autoaim.setState(true, true);
      } else if (rc.channel_.r_col >= 630 && last_rc_channel.r_col < 630) {
        autoaim.setState(true, true);
      } else {
        autoaim.setState(true, false);
      }
    } else {
      autoaim.setState(true, true);
      if (rc.channel_.r_col > 300) {
        autoaim.is_big_energy_ = 1;
      } else if (rc.channel_.r_col < -300) {
        autoaim.is_big_energy_ = 0;
      }
    }
  }
  // 遥控器挡位左下右中(键鼠)
  else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
    // 初始化
    // ------------------------------------------------------------------------
    gimbalChassisStartup();
    // 新切换到键鼠档初始化
    if (last_rc_switch.l != rc.switch_.l || last_rc_switch.r != rc.switch_.r) {
      spinning_mode = SpinningTop::OFF;
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
      chassis.ForceNormal();
      chassis.two_wheels_mode_ = false;
      cv_comm.mode_ = CVMode::AUTOAIM;
    }

    // 模式按照优先级排序
    // 高优先级模式强制覆盖低优先级模式
    // 低优先级模式在高优先级模式全部符合条件时触发

    // 底盘
    // ------------------------------------------------------------------------
    // 陀螺模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_RESET)) {
        spinning_mode = SpinningTop::OFF;
        fixed_speed_mode = false;
      } else if (IsPressed(KEY_TOP)) {
        spinning_mode = SpinningTop::ON;
        chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
        chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
        chassis.ForceNormal();
        chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::TOP);
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
        fixed_speed_mode = false;
      } else if (IsPressed(KEY_TOP_FIXED)) {
        spinning_mode = SpinningTop::ON;
        chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
        chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
        chassis.ForceNormal();
        chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::TOP);
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
        fixed_speed_mode = true;
      }
    }

    // 自瞄模式切换
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_ENERGY)) {
        cv_comm.mode_ = CVMode::ENERGY;
        chassis.two_wheels_mode_ = true;
        // chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
        // chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
        chassis.ForceNormal();
        // chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
        // chassis.SetDisplacementMode(
        // WheelLeggedChassis::Displacement::NO_CONTROL);
      } else if (IsPressed(KEY_DISTURB)) {
        cv_comm.mode_ = CVMode::ENERGY_DISTURB;
        chassis.two_wheels_mode_ = false;
        // chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
        // chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
        chassis.ForceNormal();
        // chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
        // chassis.SetDisplacementMode(
        // WheelLeggedChassis::Displacement::NO_CONTROL);
      } else if (IsPressed(KEY_RESET)) {
        cv_comm.mode_ = CVMode::AUTOAIM;
        chassis.two_wheels_mode_ = false;
        chassis.ForceNormal();
      }
    }

    // 飞坡模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_FLY) && !IsPressed(KEY_SLOPE) &&
          spinning_mode == SpinningTop::OFF &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfFlyReady()) {
        chassis.SetFlyMode(WheelLeggedChassis::FlyMode::ON);
        chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
        chassis.ForceNormal();
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
      } else {
        chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      }
    }

    // 爬坡模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_SLOPE) && !IsPressed(KEY_FLY) &&
          spinning_mode == SpinningTop::OFF &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfSlopeReady()) {
        chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::ON);
        chassis.ForceNormal();
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
      } else {
        chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      }
    }

    // 台阶模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_STEP) && spinning_mode == SpinningTop::OFF &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfStepReady()) {
        chassis.StepStart();
      } else if (IsPressed(KEY_RESET)) {
        chassis.ForceNormal();
      }
    }

    // 跳跃模式
    if (IsPressed(KEY_CHANGE_TARGET)) {
      if (!IsLastPressed(KEY_RIGHT_JUMP_TARGET) &&
          IsPressed(KEY_RIGHT_JUMP_TARGET)) {
        if (chassis.GetJumpTarget() ==
            WheelLeggedChassis::JumpTarget::STEP200) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP300) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::SLOPE) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP200);
        }
      } else if (!IsLastPressed(KEY_LEFT_JUMP_TARGET) &&
                 IsPressed(KEY_LEFT_JUMP_TARGET)) {
        if (chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::SLOPE) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP300) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP200);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP200) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        }
      } else if (!IsLastPressed(KEY_JUMP_BY_HAND) &&
                 IsPressed(KEY_JUMP_BY_HAND)) {
        if (chassis.GetJumpTarget() ==
            WheelLeggedChassis::JumpTarget::BY_HAND) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        } else {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::BY_HAND);
        }
      }
    } else {
      if (rc.mouse_.z >= 50 && last_mouse_z < 50 &&
          HAL_GetTick() - last_change_time > 250) {
        last_change_time = HAL_GetTick();
        if (chassis.GetJumpTarget() ==
            WheelLeggedChassis::JumpTarget::STEP200) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP300) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::SLOPE) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP200);
        }
      }
      if (rc.mouse_.z <= -50 && last_mouse_z > -50 &&
          HAL_GetTick() - last_change_time > 250) {
        last_change_time = HAL_GetTick();
        if (chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::SLOPE) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP300) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP200);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP200) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        }
      }
      if (!IsLastPressed(KEY_JUMP_BY_HAND) && IsPressed(KEY_JUMP_BY_HAND) &&
          chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::BY_HAND) {
        chassis.JumpStart_Hand();
      }
      if (IsPressed(KEY_JUMP) && spinning_mode == SpinningTop::OFF &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfJumpReady()) {
        chassis.JumpStart();
      } else if (IsPressed(KEY_RESET)) {
        chassis.ForceNormal();
      }
    }

    // 站高模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_TALL) && spinning_mode == SpinningTop::OFF &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfTallReady()) {
        chassis.tall_mode_ = WheelLeggedChassis::TallMode::ON;
      } else {
        chassis.tall_mode_ = WheelLeggedChassis::TallMode::OFF;
      }
    }

    // 定心模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_DISPLACE) && spinning_mode == SpinningTop::OFF &&
          chassis.IfDispReady()) {
        chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::CONTROL);
      } else if (IsPressed(KEY_RESET)) {
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
      }
    }

    // 腿长设置
    if (IsPressed(KEY_CONFIGURE)) {
      if (!IsLastPressed(KEY_RIGHT_JUMP_TARGET) &&
          IsPressed(KEY_RIGHT_JUMP_TARGET)) {
        if (chassis.GetJumpTarget() ==
            WheelLeggedChassis::JumpTarget::STEP200) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP300) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::SLOPE) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP200);
        }
      } else if (!IsLastPressed(KEY_LEFT_JUMP_TARGET) &&
                 IsPressed(KEY_LEFT_JUMP_TARGET)) {
        if (chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::SLOPE) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP300) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP200);
        } else if (chassis.GetJumpTarget() ==
                   WheelLeggedChassis::JumpTarget::STEP200) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        }
      }
    } else {
      if (IsPressed(KEY_RESET)) {
        chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::DEFAULT);
      }
    }

    // 底盘运动
    float velocity_x = 0.f;
    float velocity_y = 0.f;

    if (IsPressed(KEY_CONFIGURE)) {
      velocity_x = velocity_y = 0;
    } else {
      // 前后运动
      if (IsPressed(KEY_FORWARD) && !IsPressed(KEY_BACKWARD)) {
        velocity_x = keyboard::chassis_default_speed;
      }
      if (IsPressed(KEY_BACKWARD) && !IsPressed(KEY_FORWARD)) {
        velocity_x = -keyboard::chassis_default_speed;
      }
      // 左右运动
      if (IsPressed(KEY_SHIFT)) {
      } else {
        if (IsPressed(KEY_LEFT) && !IsPressed(KEY_RIGHT)) {
          velocity_y = keyboard::chassis_default_speed;
        }
        if (IsPressed(KEY_RIGHT) && !IsPressed(KEY_LEFT)) {
          velocity_y = -keyboard::chassis_default_speed;
        }
      }
    }
    ChassisTargetCalculation(velocity_x, velocity_y, spinning_mode);
    chassis.SetTarget(target_velocity, target_yaw_velocity, chassis_error);

    // 云台控制
    // ------------------------------------------------------------------------
    gimbal.addAngle(-(float)rc.mouse_.x * keyboard::gimbal_rate,
                    -(float)rc.mouse_.y * keyboard::gimbal_rate);

    // 发射
    // ------------------------------------------------------------------------
    shoot.fricOn();

    if (IsPressed(KEY_CONFIGURE)) {
      if (IsNewPressed(KEY_B)) {
        shoot.ManualCalibration();
      }
    }

    // 自瞄
    // ------------------------------------------------------------------------
    // 装甲板
    if (cv_comm.mode_ == CVMode::AUTOAIM) {
      // 右键开启自瞄
      if (rc.mouse_.press_r) {
        // 左键发射
        if (rc.mouse_.press_l) {
          autoaim.setState(true, true);
          shoot.setCD(50);
        } else {
          autoaim.setState(true, false);
          shoot.setCD(500);
        }
        // 自瞄调整
        if (IsPressed(KEY_CONFIGURE)) {
          // pitch
          if (IsNewPressed(KEY_PITCH_UP)) {
            autoaim.offset_.pitch -= keyboard::autoaim_adjust_rate;
          } else if (IsNewPressed(KEY_PITCH_DOWN)) {
            autoaim.offset_.pitch += keyboard::autoaim_adjust_rate;
          }
          // yaw
          else if (IsNewPressed(KEY_YAW_LEFT)) {
            autoaim.offset_.yaw += keyboard::autoaim_adjust_rate;
          } else if (IsNewPressed(KEY_YAW_RIGHT)) {
            autoaim.offset_.yaw -= keyboard::autoaim_adjust_rate;
          }
          // reset
          else if (IsNewPressed(KEY_CLEAR_AIM_OFFSET)) {
            autoaim.offset_.yaw = 0;
            autoaim.offset_.pitch = 0;
          }
        }
      }
      // 未开启自瞄
      else {
        autoaim.setState(false, false);
        shoot.setCD(100);
        // 左键发射
        if (rc.mouse_.press_l) {
          shoot.shootOneBullet();
        }
      }
    }
    // 打符 or 反符
    else if (cv_comm.mode_ == CVMode::ENERGY ||
             cv_comm.mode_ == CVMode::ENERGY_DISTURB) {
      // chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
      autoaim.setState(true, true);
      shoot.setCD(200);
      // 左键发射
      if (rc.mouse_.press_l) {
        shoot.shootOneBullet();
      }
      // 打符自瞄调整
      if (IsPressed(KEY_CONFIGURE)) {
        // pitch
        if (IsNewPressed(KEY_PITCH_UP)) {
          autoaim.offset_.energy_pitch -= keyboard::autoaim_adjust_rate;
        } else if (IsNewPressed(KEY_PITCH_DOWN)) {
          autoaim.offset_.energy_pitch += keyboard::autoaim_adjust_rate;
        }
        // yaw
        else if (IsNewPressed(KEY_YAW_LEFT)) {
          autoaim.offset_.energy_yaw += keyboard::autoaim_adjust_rate;
        } else if (IsNewPressed(KEY_YAW_RIGHT)) {
          autoaim.offset_.energy_yaw -= keyboard::autoaim_adjust_rate;
        }
        // reset
        else if (IsNewPressed(KEY_CLEAR_AIM_OFFSET)) {
          autoaim.offset_.energy_yaw = 0;
          autoaim.offset_.energy_pitch = 0;
        }
      }
    }
  }
  // UI
  // ------------------------------------------------------------------------
  // 手动刷新UI
  if (IsPressed(KEY_CONFIGURE)) {
    if (IsNewPressed(KEY_REFRESH_UI)) {
      ui.reload();
    }
  }
  if (IsPressed(KEY_CONFIGURE)) {
    if (IsNewPressed(KEY_RESET)) {
      chassis.zero_calibrated = false;
    }
  }

  // 记录遥控器挡位状态
  last_rc_switch = rc.switch_;
  last_rc_channel = rc.channel_;
  last_key = rc.key_;
  last_mouse_z = rc.mouse_.z;
}

// 板载LED指示灯效果
void boardLedHandle(void) {
#ifdef DBC
  if (robot_state == STOP) {
    led.setColor(255, 0, 0);  // red
    led.setModeOn();
  } else if (robot_state == STARTUP) {
    led.setColor(150, 150, 0);  // yellow
    led.setModeBreath();
  } else if (robot_state == WORKING) {
    led.setColor(0, 0, 255);  // blue
    led.setModeBreath();
  }
#elif defined DBA
#endif
  led.handle();
}

void boardBuzzerHandle() {
  if (!board_comm.connect_.check()) {
    buzzer.SetBuzzer(8, H7);
  } else if ((robot_state == STOP || robot_state == STARTUP) &&
             rc.switch_.r != RC::DOWN) {
    buzzer.SetBuzzer(8, H3);
  } else if (!ultra_cap.connect_.check()) {
    buzzer.SetBuzzer(4, H7);
  } else if (!hip_l.connect_.check()) {
    buzzer.SetBuzzer(1, M1);
  } else if (!knee_l.connect_.check()) {
    buzzer.SetBuzzer(2, M1);
  } else if (!hip_r.connect_.check()) {
    buzzer.SetBuzzer(3, M1);
  } else if (!knee_r.connect_.check()) {
    buzzer.SetBuzzer(4, M1);
  } else if (!wheel_l.connect_.check()) {
    buzzer.SetBuzzer(5, M1);
  } else if (!wheel_r.connect_.check()) {
    buzzer.SetBuzzer(6, M1);
  } else if (!GMY.connect_.check()) {
    buzzer.SetBuzzer(1, L1);
  } else if (!GMP.connect_.check()) {
    buzzer.SetBuzzer(2, L1);
  } else if (!STIR.connect_.check()) {
    buzzer.SetBuzzer(3, L1);
  } else if (!FRICL.connect_.check()) {
    buzzer.SetBuzzer(4, L1);
  } else if (!FRICR.connect_.check()) {
    buzzer.SetBuzzer(5, L1);
  } else if (!referee.connect_.check()) {
    buzzer.SetBuzzer(1, H7);
  } else if (!tof_comm.connect_.check()) {
    buzzer.SetBuzzer(3, H7);
  } else if (!cv_comm.aim_shoot_connect_.check()) {
    buzzer.SetBuzzer(2, H7);
  } else {
    buzzer.SetBuzzer(0, 0);
  }
  buzzer.Handle();
}
