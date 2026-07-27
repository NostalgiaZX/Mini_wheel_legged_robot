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
extern ImuComm imu_comm;
extern TOFComm tof_comm;

#if ROBOT_NATIONAL_SILVER
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
  51.06f - (78.2666016f), 51.06f - (-154.423828f), 113.06f - (146.118164f),
 113.06f - (-90.f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::SpringType::MPA15, chassis_joint_offset};
#elif ROBOT_NATIONAL_BLACK
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
  50.43f - (14.1064453f), 50.43f - (119.487305f),
 145.61f - (-9.58007812f), 145.61f - (71.5869141f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::SpringType::MPA15_NEW_LEG, chassis_joint_offset};
#elif ROBOT_LEAGUE_HERO
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
    45.573f - (-26.7513371f), 45.573f - (118.688751f),
    101.923f - (-18.2919579f), 101.923f - (6.01452637f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::SpringType::MPA12, chassis_joint_offset};
#elif ROBOT_NATIONAL_GOLD
const WheelLeggedChassis::JointMotorOffset chassis_joint_offset = {
  50.43f - (52.6464844f), 50.43f - (178.407227f),
  145.61f - (55.7666016f), 145.61f - (106.161133f)};
const WheelLeggedChassis::MechanicalDesign kMechanicalDesign = {
    WheelLeggedChassis::SpringType::MPA15_NEW_LEG, chassis_joint_offset};
#endif

WheelLeggedChassis chassis(kMechanicalDesign, &wheel_l, &wheel_r, &hip_l,
                           &hip_r, &knee_l, &knee_r, &body_imu, &ultra_cap,
                           &tof_comm, &referee);
Gimbal gimbal(&GMY, &GMP, &camera_imu);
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
          IsPressed(KEY_RECOVER));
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
  robotPowerStateFSM(!rc.connect_.check() || rc.switch_.r == RC::DOWN);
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
  // 等待IMU通信连通
  if (!imu_comm.connect_.check()) {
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


float target_velocity;
float target_yaw_velocity;  // rad/s
float chassis_error;        // rad
float spin_w;               // rad/s
float spin_delta_angle;     // deg angle difference between chassis and gimbal
float spin_v_angle;         // deg angle between the velocity vector and gimbal

void ApplyChassisControl() {
  // Force-front 状态强制退出小陀螺
  if (chassis.IsChassisForceFrontState()) {
    chassis.SpinOff();
  }

  if (chassis.GetChassisState() != WheelLeggedChassis::ChassisMode::SPIN) {
    // 非小陀螺：零化 spin 参数，走正常底盘目标
    chassis.SetSpinVariables(0.f, 0.f, 0.f, 0.f);
    chassis.SetTarget(target_velocity, target_yaw_velocity, chassis_error);
  } else {
    // 小陀螺：传递 spin 参数，底盘平移/偏航目标清零
    chassis.SetSpinVariables(spin_w, spin_delta_angle, target_velocity,
                             spin_v_angle);
    chassis.SetTarget(0.f, 0.f, 0.f);
  }
}

void ChassisTargetCalculation(float vx, float vy, float manual_dial = 0.f) {
  // Static: 维持最后一次摇杆输入方向
  static float target_gimbal_diff = 0.f;                            // deg
  if (fabsf(vx) > 0.01f || fabsf(vy) > 0.01f) {
    target_gimbal_diff = math::rad2deg(atan2f(vy, vx));
  }
  float target_chassis_diff =
      GMY.motor_data_.angle + target_gimbal_diff;  // deg
  float desired_velocity = sqrtf(vx * vx + vy * vy);

  // 特殊状态，底盘与云台对齐
  if (chassis.IsChassisForceFrontState()) {
    chassis_error = math::deg2rad(math::degNormalize180(GMY.motor_data_.angle));
    target_velocity = (fabsf(chassis_error) < 0.6f) ?
                      desired_velocity * cosf(math::deg2rad(target_chassis_diff))
            : 0.f;
    target_yaw_velocity = 0.f;
    target_gimbal_diff =
        0.f;  // 目标速度对齐云台方向, 以避免状态退出时底盘方向突变
    spin_delta_angle = 0.f;
    return;
  }

  if (chassis.IsChassisForceBackState()) {
    chassis_error = math::deg2rad(math::degNormalize180(GMY.motor_data_.angle + 180.f));
    target_velocity = (fabsf(chassis_error) < 0.6f) ?
                      desired_velocity * cosf(math::deg2rad(target_chassis_diff))
            : 0.f;
    target_yaw_velocity = 0.f;
    target_gimbal_diff =
        0.f;  // 目标速度对齐云台方向, 以避免状态退出时底盘方向突变
    spin_delta_angle = 0.f;
    return;
  }

  if (chassis.GetChassisState() != WheelLeggedChassis::ChassisMode::SPIN) {
    chassis_error = math::deg2rad(math::degNormalize180(target_chassis_diff));
    chassis_error = fabsf(chassis_error) > math::deg2rad(100.f)
                        ? math::radNormalizePI(chassis_error + PI)
                        : chassis_error;
    target_velocity =
        desired_velocity * cosf(math::deg2rad(target_chassis_diff)) *
        fabsf(cosf(math::deg2rad(target_chassis_diff)));  // 速度衰减
    target_yaw_velocity = 0.f;
  } else {
    chassis_error = 0.f;
    target_velocity = desired_velocity;
    target_yaw_velocity = 0.f;
    spin_w = manual_dial * 15.f / 660.f;
    spin_delta_angle = GMY.motor_data_.angle;
    spin_v_angle = target_gimbal_diff;
  }
}

/**
 * @brief 倾斜模式下云台-底盘俯仰分配
 * @note  倾斜模式时优先调底盘倾角，超出范围再调云台
 */
void YawPitchCalculation(float delta_yaw, float delta_pitch) {
  if (chassis.GetChassisState() == WheelLeggedChassis::ChassisMode::INCLINE) {
    float pitch_max = gimbal.limit_.pitch_max;
    float gimbal_pitch = GMP.control_data_.target_angle;
    float body_pitch = chassis.GetInclineTarget();

    if (delta_pitch >= 0.f) {
      if (gimbal_pitch + delta_pitch <= pitch_max) {
        gimbal.addAngle(delta_yaw, delta_pitch);
      } else {
        gimbal.addAngle(delta_yaw, delta_pitch);
        chassis.AddInclineTarget(delta_pitch + gimbal_pitch - pitch_max);
      }
    } else if (delta_pitch < 0.f) {
      if (body_pitch + delta_pitch >= 0.f) {
        chassis.AddInclineTarget(delta_pitch);
        gimbal.addAngle(delta_yaw, 0.f);
      } else {
        chassis.SetInclineTarget(0.f);
        gimbal.addAngle(delta_yaw, body_pitch + delta_pitch);
      }
    }
  } else {
    gimbal.addAngle(delta_yaw, delta_pitch);
  }

  chassis.SetInclineYaw(GMY.motor_data_.angle + delta_yaw);
}

// 机器人控制
void robotControl(void) {
  if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
    chassis.race_mode_ = WheelLeggedChassis::RaceMode::ON;
  } else {
    chassis.race_mode_ = WheelLeggedChassis::RaceMode::OFF;
  }

  tof_comm.setTof(rc.switch_.r != RC::DOWN);

  float l_col = math::deadBand((float)rc.channel_.l_col, -10, 10);
  float l_row = math::deadBand((float)rc.channel_.l_row, -10, 10);
  float r_col = math::deadBand((float)rc.channel_.r_col, -10, 10);
  float r_row = math::deadBand((float)rc.channel_.r_row, -10, 10);

  // 遥控器挡位左上右上
  if (rc.switch_.l == RC::UP && rc.switch_.r == RC::UP) {
    gimbalChassisStartup();
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
#ifndef NO_GIMBAL
    ChassisTargetCalculation(r_col * remote::chassis_speed_rate,
                             -r_row * remote::chassis_speed_rate);
    ApplyChassisControl();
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

    if (rc.channel_.l_col > 600 && last_rc_channel.l_col < 600) {
      chassis.Step50Start();
      // chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::ON);
    } else if (rc.channel_.l_col < -200){
      chassis.ForceNormal();
      // chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
    }

    YawPitchCalculation(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

    shoot.fricOff();

    autoaim.setState(false, false);
    cv_comm.mode_ = CVMode::AUTOAIM;
  }
  // 遥控器挡位左中右上
  else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::UP) {
    gimbalChassisStartup();
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::CONTROL);
#ifndef NO_GIMBAL
    ChassisTargetCalculation(r_col * remote::chassis_speed_rate,
                             -r_row * remote::chassis_speed_rate);
    ApplyChassisControl();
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

    if (rc.channel_.l_col < -600 && last_rc_channel.l_col > -600) {
      chassis.ForceNormal();
      chassis.InclineOn();
    } else if (rc.channel_.l_col > -200 && last_rc_channel.l_col < -200) {
      chassis.ForceNormal();
    }

    YawPitchCalculation(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

    shoot.fricOff();
    autoaim.setState(false, false);
    cv_comm.mode_ = CVMode::AUTOAIM;
  }
  // 遥控器挡位左下右上
  else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP) {
    gimbalChassisStartup();
    chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
    const bool rc_spin_enabled = fabs(rc.channel_.dial_wheel) > 20;
    if (rc.channel_.dial_wheel > 50 && last_rc_channel.dial_wheel < 50) {
      chassis.SpinOn(WheelLeggedChassis::SpinMode::NORMAL);
    } else if (rc.channel_.dial_wheel < -50 && last_rc_channel.dial_wheel > -50) {
      chassis.SpinOff();
    }
    ChassisTargetCalculation(r_col * remote::chassis_speed_rate,
                             -r_row * remote::chassis_speed_rate,
                             rc.channel_.dial_wheel);
    ApplyChassisControl();
    chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
#if ROBOT_NATIONAL_SILVER || ROBOT_NATIONAL_BLACK || ROBOT_NATIONAL_GOLD
     chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
     //if (rc.channel_.dial_wheel < -200) {
     //  chassis.JumpStart();
     //} else if (rc.channel_.dial_wheel > 200) {
     //  chassis.ForceNormal();
     //}
#endif
    if (rc.channel_.l_col > 600) {
      // chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::JUMP_STAIR);
      chassis.JumpStart();
    }
    else if (rc.channel_.l_col < -600) {
      chassis.ForceNormal();
    }
    YawPitchCalculation(-l_row * remote::gimbal_rate, -l_col * remote::gimbal_rate);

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
      // STIR.setAngle(STIR.control_data_.target_angle - 1.f);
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

    if (rc.channel_.r_col <= -630) {
      autoaim.setState(true, true);
    } else if (rc.channel_.r_col >= 630 && last_rc_channel.r_col < 630) {
      autoaim.setState(true, true);
    } else {
      autoaim.setState(true, false);
    }
    if (rc.channel_.r_row > 300) {
      autoaim.is_big_energy_ = 1;
    } else if (rc.channel_.r_row < -300) {
      autoaim.is_big_energy_ = 0;
    }
  }
  // 遥控器挡位左下右中(键鼠)
  else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
    // 初始化
    // ------------------------------------------------------------------------
    gimbalChassisStartup();
    // 新切换到键鼠档初始化
    if (last_rc_switch.l != rc.switch_.l || last_rc_switch.r != rc.switch_.r) {
      chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
      chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::NO_CONTROL);
      chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
      chassis.ForceNormal();  // 统一清场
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
        chassis.SafeNormal();
      } else if (IsPressed(KEY_TOP)) {
        chassis.ForceNormal();
        chassis.SpinOn(WheelLeggedChassis::SpinMode::VARIABLE);
        chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::TOP);
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
      } else if (IsPressed(KEY_TOP_FIXED)) {
        chassis.ForceNormal();
        chassis.SpinOn(WheelLeggedChassis::SpinMode::NORMAL);
        chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::TOP);
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
      }
    }

    // 自瞄模式切换
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_ENERGY)) {
        cv_comm.mode_ = CVMode::ENERGY;
        chassis.ForceNormal();  // 退出所有特殊模式
        chassis.CrawlStart();   // 切入两轮车
        // chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
        // chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
        // chassis.ForceNormal();
        // chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
        // chassis.SetDisplacementMode(
        // WheelLeggedChassis::Displacement::NO_CONTROL);
      } else if (/*IsPressed(KEY_DISTURB)*/ false) {
        cv_comm.mode_ = CVMode::ENERGY_DISTURB;
        // chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
        // chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
        chassis.ForceNormal();
        // chassis.SetLegLength(WheelLeggedChassis::LegLengthPreset::LOWEST);
        // chassis.SetDisplacementMode(
        // WheelLeggedChassis::Displacement::NO_CONTROL);
      } else if (IsPressed(KEY_RESET) || IsPressed(KEY_SHIFT) ||
                 IsPressed(KEY_CTRL) || IsPressed(KEY_TOP) ||
                 IsPressed(KEY_TOP_FIXED) || IsPressed(KEY_STEP) ||
                 IsPressed(KEY_JUMP)) {
        cv_comm.mode_ = CVMode::AUTOAIM;
      }
    }

    // 飞坡模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_FLY) && !IsPressed(KEY_SLOPE) &&
          chassis.GetChassisState() != WheelLeggedChassis::ChassisMode::SPIN &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfFlyReady()) {
        chassis.ForceNormal();
        chassis.SetFlyMode(WheelLeggedChassis::FlyMode::ON);
        chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
      } else {
        chassis.SetFlyMode(WheelLeggedChassis::FlyMode::OFF);
      }
    }

    // 爬坡模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsNewPressed(KEY_SLOPE) && !IsPressed(KEY_FLY) &&
          chassis.GetChassisState() != WheelLeggedChassis::ChassisMode::SPIN &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfSlopeReady()) {
        chassis.ForceNormal();
        chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::ON);
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
      } else if (!IsPressed(KEY_SLOPE) || IsPressed(KEY_FLY) ||
                 chassis.GetChassisState() == WheelLeggedChassis::ChassisMode::SPIN ||
                 cv_comm.mode_ != CVMode::AUTOAIM || !chassis.IfSlopeReady()) {
        chassis.SetSlopeMode(WheelLeggedChassis::SlopeMode::OFF);
      }
    }
    // 挡边模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_EDGE) &&
          chassis.GetChassisState() != WheelLeggedChassis::ChassisMode::SPIN &&
          chassis.IfStepReady()) {
        chassis.Step50Start();
        chassis.SetDisplacementMode(
        WheelLeggedChassis::Displacement::NO_CONTROL);
        } else if (IsPressed(KEY_RESET)) {
                chassis.SafeNormal();
        }
    }
    // 台阶模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_STEP) &&
          chassis.GetChassisState() != WheelLeggedChassis::ChassisMode::SPIN &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfStepReady()) {
        chassis.StepStart();
      } else if (IsPressed(KEY_RESET)) {
        chassis.SafeNormal();
      }
    }

    // 跳跃模式
    if (IsPressed(KEY_CHANGE_TARGET)) {
      if (!IsLastPressed(KEY_JUMP_SLOPE) && IsPressed(KEY_JUMP_SLOPE)) {
        chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
      } else if (!IsLastPressed(KEY_JUMP_STAIR) &&
                 IsPressed(KEY_JUMP_STAIR)) {
        chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::JUMP_STAIR);
      }
    } else {
      if (rc.mouse_.z >= 50 && last_mouse_z < 50 &&
          HAL_GetTick() - last_change_time > 250) {
        last_change_time = HAL_GetTick();
        if (chassis.GetJumpTarget() ==
            WheelLeggedChassis::JumpTarget::JUMP_STAIR) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        }
      }
      if (rc.mouse_.z <= -50 && last_mouse_z > -50 &&
          HAL_GetTick() - last_change_time > 250) {
        last_change_time = HAL_GetTick();
        if (chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::SLOPE) {
          chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::JUMP_STAIR);
        }
      }
      if (IsPressed(KEY_JUMP) &&
          chassis.GetChassisState() != WheelLeggedChassis::ChassisMode::SPIN &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfJumpReady()) {
        chassis.JumpStart();
      } else if (IsPressed(KEY_RESET)) {
        chassis.SafeNormal();
      }
    }

    // 站高模式
    /*if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_TALL) && spinning_mode == SpinningTop::OFF &&
          cv_comm.mode_ == CVMode::AUTOAIM && chassis.IfTallReady()) {
        chassis.SetTallMode(WheelLeggedChassis::TallMode::ON);
      } else {
        chassis.SetTallMode(WheelLeggedChassis::TallMode::OFF);
      }
    }*/

    // 定心模式
    if (IsPressed(KEY_CONFIGURE)) {
    } else {
      if (IsPressed(KEY_DISPLACE) &&
          chassis.GetChassisState() != WheelLeggedChassis::ChassisMode::SPIN &&
          chassis.IfDispReady()) {
        chassis.SetDisplacementMode(WheelLeggedChassis::Displacement::CONTROL);
      } else if (IsPressed(KEY_RESET)) {
        chassis.SetDisplacementMode(
            WheelLeggedChassis::Displacement::NO_CONTROL);
      }
    }

    // 腿长设置
    if (IsPressed(KEY_CONFIGURE)) {
      if (!IsLastPressed(KEY_JUMP_SLOPE) && IsPressed(KEY_JUMP_SLOPE)) {
        // if (chassis.GetJumpTarget() ==
        //     WheelLeggedChassis::JumpTarget::STEP200) {
        //   chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        // } else if (chassis.GetJumpTarget() ==
        //            WheelLeggedChassis::JumpTarget::STEP300) {
        //   chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        // } else if (chassis.GetJumpTarget() ==
        //            WheelLeggedChassis::JumpTarget::SLOPE) {
        //   chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP200);
        // }
      } else if (!IsLastPressed(KEY_JUMP_STAIR) &&
                 IsPressed(KEY_JUMP_STAIR)) {
        // if (chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::SLOPE) {
        //   chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP300);
        // } else if (chassis.GetJumpTarget() ==
        //            WheelLeggedChassis::JumpTarget::STEP300) {
        //   chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::STEP200);
        // } else if (chassis.GetJumpTarget() ==
        //            WheelLeggedChassis::JumpTarget::STEP200) {
        //   chassis.SetJumpTarget(WheelLeggedChassis::JumpTarget::SLOPE);
        // }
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
    ChassisTargetCalculation(velocity_x, velocity_y);
    ApplyChassisControl();

    // 云台控制
    // ------------------------------------------------------------------------
    YawPitchCalculation(-(float)rc.mouse_.x * keyboard::gimbal_rate,
                        -(float)rc.mouse_.y * keyboard::gimbal_rate);

    // 发射
    // ------------------------------------------------------------------------
    shoot.fricOn();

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


void playStartUpMusic() {
#if ROBOT_NATIONAL_GOLD
  uint16_t beat_time = 357; // 3/8 84 bpm
  if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 1 * beat_time) {
    buzzer.SetMusicNote(L7);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 2.5 * beat_time) {
    buzzer.SetMusicNote(H3);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 3 * beat_time) {
    buzzer.SetMusicNote(H5);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 4 * beat_time) {
    buzzer.SetMusicNote(H4U);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 6 * beat_time) {
    buzzer.SetMusicNote(H3);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 7 * beat_time) {
    buzzer.SetMusicNote(H7);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 10 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 13 * beat_time) {
    buzzer.SetMusicNote(H4U);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 14.4 * beat_time) {
    buzzer.SetMusicNote(H3);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 15 * beat_time) {
    buzzer.SetMusicNote(H5);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 16 * beat_time) {
    buzzer.SetMusicNote(H4U);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 18 * beat_time) {
    buzzer.SetMusicNote(H2U);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 19 * beat_time) {
    buzzer.SetMusicNote(H4);
  } else if ( HAL_GetTick() - imu_comm.connect_.connect_tick_< 22 * beat_time) {
    buzzer.SetMusicNote(M7);
  }
#elif ROBOT_NATIONAL_BLACK
  uint16_t beat_time = 500; // 4/4 96 bpm
  if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 0.8 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 1 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 1.8 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 2 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 3 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 3.7 * beat_time) {
    buzzer.SetMusicNote(H4);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 4.1 * beat_time) {
    buzzer.SetMusicNote(HH1);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 5.1 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 5.8 * beat_time) {
    buzzer.SetMusicNote(H4);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 6.2 * beat_time) {
    buzzer.SetMusicNote(HH1);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 7.7 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 8.7 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 9.5 * beat_time) {
    buzzer.SetMusicNote(HH3);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 9.7 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 10.5 * beat_time) {
    buzzer.SetMusicNote(HH3);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 10.7 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 11.7 * beat_time) {
    buzzer.SetMusicNote(HH3);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 12.4 * beat_time) {
    buzzer.SetMusicNote(HH4);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 12.8 * beat_time) {
    buzzer.SetMusicNote(HH1);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 13.8 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 14.5 * beat_time) {
    buzzer.SetMusicNote(H4);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 14.9 * beat_time) {
    buzzer.SetMusicNote(HH1);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 16.4 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 17.4 * beat_time) {
    buzzer.Mute();
  }
#elif ROBOT_NATIONAL_SILVER
  uint16_t beat_time = 500; // 4/4 120 bpm
  if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 1 * beat_time) {
    buzzer.SetMusicNote(H2);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 1.8 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 2 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 2.8 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 3 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 3.75 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 4 * beat_time) {
    buzzer.SetMusicNote(H6U);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 6.3 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 6.5 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 7 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 7.5 * beat_time) {
    buzzer.SetMusicNote(H6U);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 8 * beat_time) {
    buzzer.SetMusicNote(HH1);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 9.3 * beat_time) {
    buzzer.SetMusicNote(HH2);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 9.5 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 10 * beat_time) {
    buzzer.SetMusicNote(HH2);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 10.8 * beat_time) {
    buzzer.SetMusicNote(HH1);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 11 * beat_time) {
    buzzer.Mute();
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 12 * beat_time) {
    buzzer.SetMusicNote(HH1);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 16 * beat_time) {
    buzzer.SetMusicNote(H6);
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_< 32 * beat_time) {
    buzzer.Mute();
  }
#endif
  //buzzer.Handle();

}

void boardBuzzerHandle() {
#if ROBOT_NATIONAL_SILVER
  if (HAL_GetTick() - imu_comm.connect_.connect_tick_ < 1000) {
    buzzer.SetBuzzer(8, M3);
    buzzer.Handle();
    return;
  } else if (HAL_GetTick() - imu_comm.connect_.connect_tick_ < 2000) {
    buzzer.SetBuzzer(8, H3);
    buzzer.Handle();
    return;
  }
#elif ROBOT_NATIONAL_BLACK
  if (HAL_GetTick() - imu_comm.connect_.connect_tick_ < 8800) {
    playStartUpMusic();
    buzzer.Handle();
    return;
  }
#elif ROBOT_NATIONAL_GOLD
  if (HAL_GetTick() - imu_comm.connect_.connect_tick_ < 9000) {
    playStartUpMusic();
    buzzer.Handle();
    return;
  }
#endif
  if (!imu_comm.connect_.check()) {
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
