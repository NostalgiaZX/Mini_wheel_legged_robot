/**
 ******************************************************************************
 * @file    control.cpp/h
 * @brief   Robot control design. 机器人控制设计（模式/键位）
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/control.h"
#include "app/board_comm.h"

#include "iwdg.h"

#include "app/_robot_switch.h"
#include "app/autoaim.h"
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
extern BoardComm board_comm;
extern ImuComm imu_comm;
extern TOFComm tof_comm;

#if ROBOT_NATIONAL_SILVER
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
    47.45f - (-6.86f), 47.45f - (62.66f), 109.45f - (-130.47f),
    109.45f - (-29.17f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::LegType::SIMILAR,
    WheelLeggedChassis::HipType::SLIP_RING,
    WheelLeggedChassis::SpringType::MPA15, chassis_joint_offset};
#elif ROBOT_NATIONAL_BLACK
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
    47.45f - (-128.847656f), 47.45f - (-56.0302734f), 108.13f - (-82.6171875f),
    108.13f - (-171.958008f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::LegType::SIMILAR,
    WheelLeggedChassis::HipType::SLIP_RING,
    WheelLeggedChassis::SpringType::MPA15, chassis_joint_offset};
#elif ROBOT_LEAGUE_HERO
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
    45.573f - (-26.7513371f), 45.573f - (118.688751f),
    101.923f - (-18.2919579f), 101.923f - (6.01452637f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::LegType::SIMILAR,
    WheelLeggedChassis::HipType::SLIP_RING,
    WheelLeggedChassis::SpringType::MPA12, chassis_joint_offset};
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
const float x_K = 5e-3f;
const float gimbal_rate = 6e-4f;
const float mouse_K = 3e-3f;
const float top_speed = 15.f;  // rad/s
}  // namespace remote

const float kAutoAimAdjustRate = 0.2f;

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
#endif

bool IsPressed(uint16_t key) {
  return (rc.key_ & key) == key;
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
  *RC_UART.Init.BaudRate = 100000;
  *RC_UART.Init.WordLength = UART_WORDLENGTH_9B;
#ifdef RF206S
  *RC_UART.Init.StopBits = UART_STOPBITS_2;
#endif
#ifdef DR16
  *RC_UART.Init.StopBits = UART_STOPBITS_1;
#endif
  *RC_UART.Init.Parity = UART_PARITY_EVEN;
  *RC_UART.Init.Mode = UART_MODE_RX;
  *RC_UART.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  *RC_UART.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(RC_UART) != HAL_OK) {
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
  buzzer.Handle();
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
    gimbal.handle();  // TODO: redundant
    if (IfExecuteSelfRecovery()) {
      chassis.Working();
    } else {
      chassis.Stop();
    }
  } else if (chassis.GetStartupState() ==
             WheelLeggedChassis::StartupState::ROTATE) {
    gimbal.init();
    gimbal.handle();  // TODO: redundant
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
  gimbal.handle();  // TODO: redundant
  if (IfExecuteSelfRecovery()) {
    chassis.Working();
  } else {
    chassis.Stop();
  }
#endif

#if ROBOT_NATIONAL_SILVER || ROBOT_NATIONAL_BLACK
  shoot.initStir();
#endif
  shoot.setShootParam(120, 10);

  return gimbal.initFinish();
}

float target_velocity;
float target_yaw_velocity;  // rad/s
float chassis_error;        // rad
bool fixed_speed_mode = false;

enum class SpinningTop { OFF, ON };

bool boost_mode = false;

void ChassisTargetCalculation(float x, float y, SpinningTop mode) {
  float max_top_speed_use;
  if ((float)ultra_cap.rx_msg_.cap_voltage * 1e-3f < 18.f) {
    max_top_speed_use = remote::top_speed * 0.6f;
  } else if (referee.robot_status_.chassis_power_limit < 80) {
    max_top_speed_use = remote::top_speed * 0.8f;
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
    top_speed_use = 0.8f * max_top_speed_use;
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
              WheelLeggedChassis::ChassisMode::STEP_READY ||
          chassis.GetChassisState() ==
              WheelLeggedChassis::ChassisMode::JUMP_READY ||
          chassis.GetFlyMode() == WheelLeggedChassis::FlyMode::ON) {
        gimbal_chassis_target = 0.f;
        chassis_error = math::deg2rad(math::degNormalize180(
            GMY.motor_data_.angle + gimbal_chassis_target));
        if (fabs(chassis_error) > 0.6f) {
          target_velocity = 0.f;
        }
      } else if (cv_comm.mode_ == CVMode::ENERGY) {
        gimbal_chassis_target = 45.f;
        chassis_error = math::deg2rad(math::degNormalize180(
            GMY.motor_data_.angle + gimbal_chassis_target));
      } else {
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
bool can_jump = false;
float target_distance_ = 0;
// 机器人控制
void robotControl(void) {
  if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
    chassis.race_mode_ = WheelLeggedChassis::RaceMode::ON;
  } else {
    chassis.race_mode_ = WheelLeggedChassis::RaceMode::OFF;
  }

  float l_col = math::deadBand((float)rc.channel_.l_col, -10, 10);
  float l_row = math::deadBand((float)rc.channel_.l_row, -10, 10);

  // 遥控器挡位左上右上
  if (rc.switch_.l == RC::UP && rc.switch_.r == RC::UP) {
    gimbalChassisStartup();
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
#ifndef NO_GIMBAL
    ChassisTargetCalculation(
        (float)math::deadBand(rc.channel_.r_col, -10, 10) * remote::x_K,
        -(float)math::deadBand(rc.channel_.r_row, -10, 10) * remote::x_K,
        SpinningTop::OFF);
    chassis.SetTarget(
        target_velocity,
        target_yaw_velocity + math::deg2rad(gimbal.gm_yaw_->realSpeed()),
        chassis_error);
#else
    chassis.SetTarget(
        (float)math::deadBand(rc.channel_.r_col, -10, 10) * remote::x_K, 0.f,
        (float)math::deadBand(rc.channel_.l_row, -10, 10) * -0.01f);
#endif
    if (rc.channel_.dial_wheel > 200) {
      chassis.AddLegLength(-0.0002f);
    } else if (rc.channel_.dial_wheel < -200) {
      chassis.AddLegLength(0.0002f);
    }

    if (rc.channel_.l_col < -600) {
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::ON);
    } else {
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
    }
    chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);

    gimbal.addAngle(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

    shoot.fricOff();

    autoaim.setState(false, false);
    cv_comm.mode_ = CVMode::AUTOAIM;
  }
  // 遥控器挡位左中右上
  else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::UP) {
    gimbalChassisStartup();
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::CONTROL);
#ifndef NO_GIMBAL
    ChassisTargetCalculation(
        (float)math::deadBand(rc.channel_.r_col, -10, 10) * remote::x_K,
        -(float)math::deadBand(rc.channel_.r_row, -10, 10) * remote::x_K,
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
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
    // ChassisTargetCalculation(
    //     (float)math::deadBand(rc.channel_.r_col, -10, 10) * remote::x_K
    //     * 1.f,
    //     -(float)math::deadBand(rc.channel_.r_row, -10, 10) * remote::x_K
    //     * 1.f, -abs(rc.channel_.dial_wheel) > 10 ? SpinningTop::ON :
    //     SpinningTop::OFF);
    ChassisTargetCalculation(
        (float)math::deadBand(rc.channel_.r_col, -10, 10) * remote::x_K * 1.f,
        -(float)math::deadBand(rc.channel_.r_row, -10, 10) * remote::x_K * 1.f,
        SpinningTop::OFF);
    chassis.SetTarget(target_velocity, target_yaw_velocity, chassis_error);
    chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
#if ROBOT_NATIONAL_SILVER
    chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
    // 银翼，使用tof自动跳跃
    // if (rc.channel_.l_col < -600) {
    //   // 最高点在第一级台阶中点，第一级台阶宽0.465m，从起跳到最高点时间0.38s
    //   // 速度为v，v > 2.4m/s
    //   // 起跳时离台阶距离 x = 0.38 * v - 0.465 / 2 +- 0.05
    //   // chassis.JumpStart();
    //   float robot_target_distance =
    //       0.367f * chassis.x().s_dot - 0.2325f * 0;  // 车的中心的目标距离
    //   robot_target_distance = math::limitMin(robot_target_distance, 0);
    //   target_distance_ = robot_target_distance;
    //   if (can_jump && chassis.x().s_dot > 2.4f &&
    //       tof_comm.closest_distance() < robot_target_distance + 0.05f &&
    //       tof_comm.closest_distance() > robot_target_distance - 0.05f) {
    //     chassis.JumpStart();
    //     can_jump = false;
    //   }
    // } else if (rc.channel_.l_col > 600) {
    //   can_jump = true;
    // }
    if (rc.channel_.dial_wheel < -200) {
      chassis.JumpStart();
    } else if (rc.channel_.dial_wheel > 200) {
      chassis.ForceNormal();
    }

#else
    if (rc.channel_.l_col < -600) {
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::ON);
    } else {
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
    }
#endif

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
    shoot.setCD(40);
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
    shoot.setCD(40);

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
  // 遥控器挡位左下右中
  else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
    gimbalChassisStartup();
    static SpinningTop mnk_mode = SpinningTop::OFF;
    if (last_rc_switch.l != rc.switch_.l || last_rc_switch.r != rc.switch_.r) {
      mnk_mode = SpinningTop::OFF;
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      chassis.ForceNormal();
      cv_comm.mode_ = CVMode::AUTOAIM;
    }

    // 模式按照优先级排序
    // 高优先级模式强制覆盖低优先级模式
    // 低优先级模式在高优先级模式全部符合条件时触发

    if (IsPressed(KEY_RESET)) {
      mnk_mode = SpinningTop::OFF;
      fixed_speed_mode = false;
    } else if (IsPressed(KEY_TOP)) {
      mnk_mode = SpinningTop::ON;
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      chassis.ForceNormal();
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::TOP);
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
      fixed_speed_mode = false;
    } else if (IsPressed(KEY_TOP_SLOW) && !IsPressed(KEY_CTRL) &&
               !IsPressed(KEY_SHIFT)) {
      mnk_mode = SpinningTop::ON;
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      chassis.ForceNormal();
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::TOP);
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
      fixed_speed_mode = true;
    }

    if ((rc.key_ & KEY_ENERGY) == KEY_ENERGY) {
      cv_comm.mode_ = CVMode::ENERGY;
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      chassis.ForceNormal();
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
    } else if ((rc.key_ & KEY_DISTURB) == KEY_DISTURB) {
      cv_comm.mode_ = CVMode::ENERGY_DISTURB;
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      chassis.ForceNormal();
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
    } else if ((rc.key_ & KEY_RESET) == KEY_RESET) {
      cv_comm.mode_ = CVMode::AUTOAIM;
    }

    if (IsPressed(KEY_FLY) && !IsPressed(KEY_CTRL) &&
        mnk_mode == SpinningTop::OFF && cv_comm.mode_ == CVMode::AUTOAIM) {
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::ON);
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      chassis.ForceNormal();
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
    } else {
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
    }

    if (IsPressed(KEY_SLOPE) && !IsPressed(KEY_SHIFT) &&
        mnk_mode == SpinningTop::OFF && cv_comm.mode_ == CVMode::AUTOAIM &&
        chassis.IfSlopeReady()) {
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::ON);
      chassis.ForceNormal();
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
    } else {
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
    }

    if (IsPressed(KEY_STEP) && mnk_mode == SpinningTop::OFF &&
        cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfStepReady()) {
      chassis.StepStart();
    } else if (IsPressed(KEY_RESET)) {
      chassis.ForceNormal();
    }

    if (IsPressed(KEY_TALL) && mnk_mode == SpinningTop::OFF &&
        cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfTallReady()) {
      chassis.tall_mode_ = WheelLeggedChassis::TallMode::ON;
    } else {
      chassis.tall_mode_ = WheelLeggedChassis::TallMode::OFF;
    }

    if (IsPressed(KEY_DISP) && mnk_mode == SpinningTop::OFF &&
        chassis.IfDispReady()) {
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::CONTROL);
    } else if (IsPressed(KEY_RESET)) {
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
    }

    if ((rc.key_ & KEY_RESET) == KEY_RESET) {
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::DEFAULT);
    }

    float velocity_x = 0.f;
    float velocity_y = 0.f;

    if ((rc.key_ & KEY_FORWARD) == KEY_FORWARD &&
        (rc.key_ & KEY_BACKWARD) != KEY_BACKWARD) {
      velocity_x = kSpeedNormal;
    }
    if ((rc.key_ & KEY_BACKWARD) == KEY_BACKWARD &&
        (rc.key_ & KEY_FORWARD) != KEY_FORWARD) {
      velocity_x = -kSpeedNormal;
    }
    if ((rc.key_ & KEY_LEFT) == KEY_LEFT &&
        (rc.key_ & KEY_RIGHT) != KEY_RIGHT) {
      velocity_y = kSpeedNormal;
    }
    if ((rc.key_ & KEY_RIGHT) == KEY_RIGHT &&
        (rc.key_ & KEY_LEFT) != KEY_LEFT) {
      velocity_y = -kSpeedNormal;
    }
    if (IsPressed(KEY_CTRL) && IsPressed(KEY_SHIFT)) {
      velocity_x = velocity_y = 0;
    }
    ChassisTargetCalculation(velocity_x, velocity_y, mnk_mode);
    chassis.SetTarget(target_velocity, target_yaw_velocity, chassis_error);

    // 鼠标云台控制
    gimbal.addAngle(-(float)rc.mouse_.x * remote::mouse_K,
                    (float)rc.mouse_.y * remote::mouse_K);

    shoot.fricOn();

    if ((rc.key_ & KEY_B) && !(last_key & KEY_B)) {
      shoot.ManualCalibration();
    }

    if (cv_comm.mode_ == CVMode::AUTOAIM) {
      // 右键开启自瞄
      if (rc.mouse_.press_r) {
        if (rc.mouse_.press_l) {
          autoaim.setState(true, true);
          shoot.setCD(40);
        } else {
          autoaim.setState(true, false);
          shoot.setCD(500);
        }
        if (rc.key_ & KEY_CTRL && rc.key_ & KEY_SHIFT) {
          if (rc.key_ & KEY_W && !(last_key & KEY_W)) {
            autoaim.offset_.pitch -= kAutoAimAdjustRate;
          }
          if (rc.key_ & KEY_S && !(last_key & KEY_S)) {
            autoaim.offset_.pitch += kAutoAimAdjustRate;
          }
          if (rc.key_ & KEY_A && !(last_key & KEY_A)) {
            autoaim.offset_.yaw += kAutoAimAdjustRate;
          }
          if (rc.key_ & KEY_D && !(last_key & KEY_D)) {
            autoaim.offset_.yaw -= kAutoAimAdjustRate;
          }
          if (rc.key_ & KEY_E && !(last_key & KEY_E)) {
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
    } else if (cv_comm.mode_ == CVMode::ENERGY ||
               cv_comm.mode_ == CVMode::ENERGY_DISTURB) {
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
      autoaim.setState(true, true);
      shoot.setCD(200);
      if (rc.mouse_.press_l) {
        shoot.shootOneBullet();
      }
      if (rc.key_ & KEY_CTRL && rc.key_ & KEY_SHIFT) {
        if (rc.key_ & KEY_W && !(last_key & KEY_W)) {
          autoaim.offset_.energy_pitch -= kAutoAimAdjustRate;
        }
        if (rc.key_ & KEY_S && !(last_key & KEY_S)) {
          autoaim.offset_.energy_pitch += kAutoAimAdjustRate;
        }
        if (rc.key_ & KEY_A && !(last_key & KEY_A)) {
          autoaim.offset_.energy_yaw += kAutoAimAdjustRate;
        }
        if (rc.key_ & KEY_D && !(last_key & KEY_D)) {
          autoaim.offset_.energy_yaw -= kAutoAimAdjustRate;
        }
        if (rc.key_ & KEY_E && !(last_key & KEY_E)) {
          autoaim.offset_.energy_yaw = 0;
          autoaim.offset_.energy_pitch = 0;
        }
      }
    }
  }

  // 记录遥控器挡位状态
  last_rc_switch = rc.switch_;
  last_rc_channel = rc.channel_;
  last_key = rc.key_;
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
    if (rc.switch_.l == RC::UP && rc.switch_.r == RC::UP) {
      // 遥控器挡位左上右上
      led.setModeBlink(1);
    } else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::UP) {
      // 遥控器挡位左中右上
      led.setModeBlink(2);
    } else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP) {
      // 遥控器挡位左下右上
      led.setModeBlink(3);
    } else if (rc.switch_.l == RC::UP && rc.switch_.r == RC::MID) {
      // 遥控器挡位左上右中
      led.setModeBlink(4);
    } else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::MID) {
      // 遥控器挡位左中右中
      led.setModeBlink(5);
    } else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
      // 遥控器挡位左下右中
      led.setModeBlink(6);
    }
  }
  led.handle();
#elif defined DBA
  if (robot_state == STOP) {
    led.setLED(true, false, 0);  // red
  } else if (robot_state == STARTUP) {
    led.setLED(true, true, 0);  // red+green
  } else if (robot_state == WORKING) {
    if (rc.switch_.l == RC::UP && rc.switch_.r == RC::UP) {
      // 遥控器挡位左上右上
      led.setLED(false, true, 1);  // green
    } else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::UP) {
      // 遥控器挡位左中右上
      led.setLED(false, true, 2);  // green
    } else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP) {
      // 遥控器挡位左下右上
      led.setLED(false, true, 3);  // green
    } else if (rc.switch_.l == RC::UP && rc.switch_.r == RC::MID) {
      // 遥控器挡位左上右中
      led.setLED(false, true, 4);  // green
    } else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::MID) {
      // 遥控器挡位左中右中
      led.setLED(false, true, 5);  // green
    } else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
      // 遥控器挡位左下右中
      led.setLED(false, true, 6);  // green
    }
  }
#endif
}

void boardBuzzerHandle() {
  if (!board_comm.connect_.check()) {
    buzzer.SetBuzzer(8, H7);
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
}
