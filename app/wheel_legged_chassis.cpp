/**
******************************************************************************
* @file    balanced_chassis.cpp/h
* @brief   Balanced chassis. 平衡底盘
* @author  Tianzhe Yang
******************************************************************************
* Copyright (c) 2025 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

#include <cmath>

#include "app/_robot_switch.h"
#include "app/chassis_parameter/leg_inertia_table.h"
#include "app/motor_monitor.h"
#include "base/common/math.h"

#include CHASSIS_PARAMETER_PATH

#include "app/chassis_parameter/balanced_version.h"

float LinearMapping(float input, const float in_min, const float in_max,
                    const float out_min, const float out_max) {
  input = math::limit(input, in_min, in_max);
  const float output =
      out_min + (input - in_min) * (out_max - out_min) / (in_max - in_min);
  return math::limit(output, out_min, out_max);
}

WheelLeggedChassis::WheelLeggedChassis(MechanicalDesign mechanical_design,
                                       Motor* wheel_l, Motor* wheel_r,
                                       Motor* hip_l, Motor* hip_r,
                                       Motor* knee_l, Motor* knee_r, IMU* imu,
                                       CapComm* cap_comm, TOFComm* tof_comm,
                                       RefereeComm* referee_comm)
    : p_(chassis_param::parameter),
      spring_type_(mechanical_design.spring_type),
      joint_motor_offset_(mechanical_design.joint_motor_offset),
      wheel_l_(wheel_l),
      wheel_r_(wheel_r),
      hip_l_(hip_l),
      hip_r_(hip_r),
      knee_l_(knee_l),
      knee_r_(knee_r),
      body_imu_(imu),
      cap_comm_(cap_comm),
      referee_comm_(referee_comm),
      tof_comm_(tof_comm) {}

void WheelLeggedChassis::Initialize() {
  // Initialize FSMs
  work_mode_ = WorkMode::STOP;
  last_work_mode_ = WorkMode::STOP;
  startup_state_ = StartupState::ZERO_CALIBRATION;
  stop_state_ = StopState::FINISHED;
  chassis_mode_ = ChassisMode::NORMAL;
  // Initialize modes
  displacement_mode_ = Displacement::NO_CONTROL;
  slope_mode_ = SlopeMode::OFF;
  fly_mode_ = FlyMode::OFF;
  tall_mode_ = TallMode::OFF;
  jump_target_ = JumpTarget::STEP300;
  zero_calibrated = false;
  motor_reset = false;

  // Initialize leg control
  target_height_ = 0.14f;

  // Initialize motor control
  wheel_l_->targetTorque() = 0.f;
  wheel_r_->targetTorque() = 0.f;
  knee_l_->targetTorque() = 0.f;
  knee_r_->targetTorque() = 0.f;
  hip_l_->targetTorque() = 0.f;
  hip_r_->targetTorque() = 0.f;

  // Initialize chassis kinematics target
  reference_.velocity = 0.0f;
  reference_.yaw_velocity = 0.0f;

  // Initialize power limit
  // power_mode_ = PowerMode::ECONOMY;
  power_control_.Init();

  // Initialize PIDs
  //model_adapt_.slip_controller_l.reset();
  //model_adapt_.slip_controller_r.reset();

  leg_length_controller_.reset();
  leg_length_controller_l_.reset();
  leg_length_controller_r_.reset();
  leg_length_controller_balanced_.reset();
  leg_length_controller_balanced_l_.reset();
  leg_length_controller_balanced_r_.reset();
  roll_position_controller_.reset();
  roll_velocity_controller_.reset();
  leg_angle_difference_limit_.reset();

  momentum_observer_l_.m_inertia = momentum_observer_r_.m_inertia =
      p_.m_w + 0.25f * p_.m_l;
  momentum_observer_l_.m_grav = momentum_observer_r_.m_grav =
      p_.m_w + 0.5f * p_.m_l;
  momentum_observer_l_.m_wheel = momentum_observer_r_.m_wheel = p_.m_w;
  momentum_observer_l_.reset();
  momentum_observer_r_.reset();

  crawl_wheel_left_controller_.reset();
  crawl_wheel_right_controller_.reset();
  crawl_hip_left_controller_.reset();
  crawl_hip_right_controller_.reset();

  // Initialize filters
  theta_ll_ddot_ = theta_lr_ddot_ = 0.f;
  s_ddot_ = 0.f;
  a_x_imu_ = a_x_wheel_ = 0.f;
  // Initialize counters
  zero_calibrated_count = 0;
}

void WheelLeggedChassis::ResetControlVector() {
  u_ = {};
}

void WheelLeggedChassis::StartupController() {
  float rotate_speed = 4.f;
  if (race_mode_ == RaceMode::ON) {
    rotate_speed = 4.f;
  }

  if (startup_state_ == StartupState::ZERO_CALIBRATION) {
    F_v_l_ = F_v_r_ = 0.f;  // TODO 加入标定零点时的蹬腿力以及判断腿已伸直的条件
  } else if (startup_state_ == StartupState::ROTATE) {
    F_v_l_ = F_v_r_ = 0.f;

    if (x_.theta_ll > math::deg2rad(50.f) ||
        x_.theta_ll < math::deg2rad(-120.f)) {
      u_.T_hl = RotateLeftLeg(rotate_speed);
    } else {
      u_.T_hl = 0.f;
    }
    if (x_.theta_lr > math::deg2rad(50.f) ||
        x_.theta_lr < math::deg2rad(-120.f)) {
      u_.T_hr = RotateRightLeg(rotate_speed);
    } else {
      u_.T_hr = 0.f;
    }
  } else if (startup_state_ == StartupState::ADJUST_LEG_ANGLE) {
    SupportForce(SupportForceMode::STARTUP);
    if (l_.l_l < 0.20f && l_.l_r < 0.20f) {
      u_.T_hl = math::limit(adjust_leg_angle_l_.calc(0.f, x_.theta_ll) -
                                adjustlegangledamp * x_.theta_ll_dot,
                            -50.f, 50.f);
      u_.T_hr = math::limit(adjust_leg_angle_r_.calc(0.f, x_.theta_lr) -
                                adjustlegangledamp * x_.theta_lr_dot,
                            -50.f, 50.f);
    }
  } else if (startup_state_ == StartupState::ADJUST_LEG_ANGLE_ROTATE) {
    l_d_.l_l = l_.l_l;
    l_d_.l_r = l_.l_r;
    SupportForce(SupportForceMode::STARTUP);
    u_.T_hl = math::limit(
        adjust_leg_angle_l_.calc(kAdjustLegRotateTarget, x_.theta_ll) -
            adjustlegangledamp * x_.theta_ll_dot,
        -50.f, 50.f);
    u_.T_hr = math::limit(
        adjust_leg_angle_r_.calc(kAdjustLegRotateTarget, x_.theta_lr) -
            adjustlegangledamp * x_.theta_lr_dot,
        -50.f, 50.f);
  } else if (startup_state_ == StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG) {
    // BACK_ROTATE_LEG
    F_v_l_ = F_v_r_ = 0.f;

    if (theta_ll_abs_ > math::deg2rad(-1.f) ||
        theta_ll_abs_ < math::deg2rad(rotate_leg_criticality_.pitch_back)) {
      u_.T_hl = RotateLeftLeg(rotate_speed);
    } else {
      u_.T_hl = 0.f;
    }
    if (theta_lr_abs_ > math::deg2rad(-1.f) ||
        theta_lr_abs_ < math::deg2rad(rotate_leg_criticality_.pitch_back)) {
      u_.T_hr = RotateRightLeg(rotate_speed);
    } else {
      u_.T_hr = 0.f;
    }
  } else if (startup_state_ == StartupState::PITCH_OVERTURNED_BACK_TURN_BODY) {
    // BACK_TURN_BODY
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hl = TurnPitch();
    u_.T_hr = TurnPitch();
  } else if (startup_state_ ==
             StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG) {
    // FRONT_ROTATE_LEG
    F_v_l_ = F_v_r_ = 0.f;

    if (theta_ll_abs_ < math::deg2rad(-1.f) ||
        theta_ll_abs_ > math::deg2rad(rotate_leg_criticality_.pitch_front)) {
      u_.T_hl = RotateLeftLeg(-rotate_speed);
    } else {
      u_.T_hl = 0.f;
    }
    if (theta_lr_abs_ < math::deg2rad(-1.f) ||
        theta_lr_abs_ > math::deg2rad(rotate_leg_criticality_.pitch_front)) {
      u_.T_hr = RotateRightLeg(-rotate_speed);
    } else {
      u_.T_hr = 0.f;
    }
  } else if (startup_state_ == StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY) {
    // FRONT_TURN_BODY
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hl = -TurnPitch();
    u_.T_hr = -TurnPitch();
    // roll added
  } else if (startup_state_ ==
             StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG) {
    // BACK_AND_RIGHT_ROTATE_LEG
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hl = 0.f;
    u_.T_hr = RotateRightLeg(rotate_speed);
  } else if (startup_state_ ==
             StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY) {
    // BACK_AND_RIGHT_TURN_BODY
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hl = 0.f;
    u_.T_hr = TurnRoll();
  } else if (startup_state_ ==
             StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG) {
    // BACK_AND_LEFT_ROTATE_LEG
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hr = 0.f;
    u_.T_hl = RotateLeftLeg(rotate_speed);
  } else if (startup_state_ ==
             StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY) {
    // BACK_AND_LEFT_TURN_BODY
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hr = 0.f;
    u_.T_hl = TurnRoll();
  } else if (startup_state_ ==
             StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG) {
    // FRONT_AND_RIGHT_ROTATE_LEG
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hl = 0.f;
    u_.T_hr = RotateRightLeg(-rotate_speed);
  } else if (startup_state_ ==
             StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY) {
    // FRONT_AND_RIGHT_TURN_BODY
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hl = 0.f;
    u_.T_hr = -TurnRoll();
  } else if (startup_state_ ==
             StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG) {
    // FRONT_AND_LEFT_ROTATE_LEG
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hr = 0;
    u_.T_hl = RotateLeftLeg(-rotate_speed);
  } else if (startup_state_ ==
             StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY) {
    // FRONT_AND_LEFT_TURN_BODY
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hr = 0.f;
    u_.T_hl = -TurnRoll();
  } else {  // if (startup_state_ == StartupState::PITCH_RECOVERED) {
    F_v_l_ = F_v_r_ = 0.f;
    u_.T_hl = 0;
    u_.T_hr = 0;
  }

  VirtualModelControl();
  motor_torque_.wheel_left = 0.f;
  motor_torque_.wheel_right = 0.f;
}

float WheelLeggedChassis::TurnRoll() {
  float k_Th = 1.2;
  float offset_Th = 2.0f;
  if (largest_torque_flag_) {
    k_Th = 2.5f;
    offset_Th = 6.f;
  } else if (larger_torque_flag_) {
    k_Th = 1.5f;
    offset_Th = 4.f;
  }
  if (fabs(absolute_pose_.roll) > recover_criticality_.roll_angle &&
      fabs(x_.theta_lr_dot) < 0.85) {
    return p_.m_b * p_.g * mech_recover_para_.gravity_arm_roll_ *
               cosf(math::deg2rad(90 - fabs(absolute_pose_.roll))) /
               cosf(mech_recover_para_.axis_included_angle_) * k_Th +
           offset_Th;
  } else {
    return 0.f;
  }
}

float WheelLeggedChassis::TurnPitch() {
  float k_Th = 1.5;
  float offset_Th = 5.0f;
  if (largest_torque_flag_) {
    k_Th = 2.5f;
    offset_Th = 11.f;
  } else if (larger_torque_flag_) {
    k_Th = 1.8f;
    offset_Th = 8.f;
  }
  if (fabs(absolute_pose_.pitch) > turn_over_criticality_.pitch_angle &&
      (mech_recover_para_.bottom_arm_angle_ +
           fabs(math::deg2rad(absolute_pose_.pitch)) - PI / 2.0f >
       0) &&
      fabs(x_.theta_ll_dot) < 0.85 && fabs(x_.theta_lr_dot) < 0.85) {
    return p_.m_b * p_.g * mech_recover_para_.gravity_arm_pitch_ *
               sinf(mech_recover_para_.bottom_arm_angle_ +
                    fabs(math::deg2rad(absolute_pose_.pitch)) - PI / 2.0f) /
               2.0f * k_Th +
           offset_Th;
  } else {
    return 0;
  }
}

float WheelLeggedChassis::RotateLeftLeg(const float& rotate_speed) const {
  return math::limit(-7.f * (x_.theta_ll_dot - rotate_speed), -40.f, 40.f);
}

float WheelLeggedChassis::RotateRightLeg(const float& rotate_speed) const {
  return math::limit(-7.f * (x_.theta_lr_dot - rotate_speed), -40.f, 40.f);
}

void WheelLeggedChassis::Handle() {
  // Main loop frequency check
  if (loop_count_ == 0) {
    loop_count_start_tick_ = HAL_GetTick();
  }
  loop_count_++;
  if (HAL_GetTick() - loop_count_start_tick_ >= 499) {
    last_500ms_count_ = loop_count_;
    loop_count_ = 0;
  }
  ResetControlVector();

  // 电机角度约束在[-pi, pi]
  MotorOffset();

  // 观测器
  Observer();

  // 计算地面支持力
  GroundSupportForce();

  // 设置目标值
  Reference();
  // 选择控制器
  //   WORKING: 工作状态, 进行起身控制或平衡控制
  //     STARTUP_FINISHED: 起身结束, 正常平衡运动
  //     else: 起身未结束, 进行起身控制
  //   STOP: 停止状态, 进行停止控制
  if (work_mode_ == WorkMode::WORKING) {
    if (startup_state_ == StartupState::STARTUP_FINISHED) {
      spin_.fsm(*this);
      edge_.fsm(*this);
      JumpFSM();
      Controller();
      Predictor();
    } else {
      StartupController();
    }
  } else if (work_mode_ == WorkMode::STOP) {
    // robot
    StopFSM();
    StopController();
  }
  StartupFSM();
  last_work_mode_ = work_mode_;

  ExternalVirtualForce();

  // 最终发送给关节的力矩
  SetMotorTorque();
}

void WheelLeggedChassis::MotorOffset() {
  hip_l_->resetFeedbackAngle(math::degNormalize180(
      hip_l_->motor_data_.angle + joint_motor_zero_calibration_.hip_l));
  hip_r_->resetFeedbackAngle(math::degNormalize180(
      hip_r_->motor_data_.angle + joint_motor_zero_calibration_.hip_r));
  knee_l_->resetFeedbackAngle(math::degNormalize180(
      knee_l_->motor_data_.angle + joint_motor_zero_calibration_.knee_l));
  knee_r_->resetFeedbackAngle(math::degNormalize180(
      knee_r_->motor_data_.angle + joint_motor_zero_calibration_.knee_r));
}
void WheelLeggedChassis::MotorReset() {
  Motor* dm_motors[] = {hip_l_, hip_r_, knee_l_, knee_r_};
  constexpr float SpeedThres = 3.f;  // dps
  for (Motor* m : dm_motors) {
    if (m == nullptr) return;
    if (!m->connect_.check()) return;
    if (fabsf(m->motor_data_.rotate_speed) > SpeedThres) return;
  }
  for (Motor* m : dm_motors) {
    float new_angle = math::degNormalize180(m->motor_data_.ecd_angle) / m->ratio_;
    m->reset();
    m->motor_data_.angle = new_angle;
  }
  motor_reset = true;
}


void WheelLeggedChassis::ZeroCalibrate() {
#if ROBOT_NATIONAL_SILVER || ROBOT_NATIONAL_BLACK || ROBOT_NATIONAL_GOLD
  //取消差比，减速比为1，直接用机械角度计算腿角
  joint_motor_zero_calibration_.hip_l = joint_motor_offset_.hip_l;
  joint_motor_zero_calibration_.hip_r = joint_motor_offset_.hip_r;
  joint_motor_zero_calibration_.knee_l = joint_motor_offset_.knee_l;
  joint_motor_zero_calibration_.knee_r = joint_motor_offset_.knee_r;
  zero_calibrated = true;
  return;
#endif
  // 若已完成调零或有电机断连，不执行调零程序
  if (zero_calibrated || !hip_l_->connect_.check() ||
      !hip_r_->connect_.check() || !knee_l_->connect_.check() ||
      !knee_r_->connect_.check()) {
    return;
  }
  constexpr float phi2max = 45.795f; //虚拟摆杆和大腿连杆夹角
  constexpr float Speedthres = 3.f;
  constexpr uint16_t CyclesRequired = 500;
  float normalize_hip_l = math::degNormalize180withratio(
      hip_l_->motor_data_.angle + joint_motor_offset_.hip_l + phi2max,
      hip_l_->ratio_);
  float normalize_knee_l = math::degNormalize180withratio(
      knee_l_->motor_data_.angle + joint_motor_offset_.knee_l - phi2max,
      knee_l_->ratio_);
  float normalize_hip_r = math::degNormalize180withratio(
      hip_r_->motor_data_.angle + joint_motor_offset_.hip_r + phi2max,
      hip_r_->ratio_);
  float normalize_knee_r = math::degNormalize180withratio(
      knee_r_->motor_data_.angle + joint_motor_offset_.knee_r - phi2max,
      knee_r_->ratio_);

  float delta_hip_l = normalize_hip_l - hip_l_->motor_data_.angle - phi2max;
  float delta_knee_l = normalize_knee_l - knee_l_->motor_data_.angle + phi2max;
  float delta_hip_r = normalize_hip_r - hip_r_->motor_data_.angle - phi2max;
  float delta_knee_r = normalize_knee_r - knee_r_->motor_data_.angle + phi2max;

  float delta_l = normalize_hip_l - normalize_knee_l;
  float delta_r = normalize_hip_r - normalize_knee_r;
  constexpr float driven_chain_wheel_l = -21;//从动轮的齿数为21
  constexpr float driven_chain_wheel_r = -21;//hip减速比比knee小，加负号修正调零算法
  float circle_l = math::round(delta_l / 360.f * driven_chain_wheel_l);
  float circle_r = math::round(delta_r / 360.f * driven_chain_wheel_r);
  d_l = delta_l / 360.f * driven_chain_wheel_l;
  d_r = delta_r / 360.f * driven_chain_wheel_r;
  c_l = circle_l;
  c_r = circle_r;
  // 若调零结果不接近整数或电机运动速度不接近零，认为调零结果不可信
  const bool motors_quiet =
    fabs(hip_l_->motor_data_.rotate_speed) < Speedthres &&
    fabs(hip_r_->motor_data_.rotate_speed) < Speedthres &&
    fabs(knee_l_->motor_data_.rotate_speed) < Speedthres &&
    fabs(knee_r_->motor_data_.rotate_speed) < Speedthres;
  if (!motors_quiet) {
    zero_calibrated_count = 0;
    return;
  }
  zero_calibrated_count++;

  joint_motor_zero_calibration_.hip_l =
      circle_l * 360.0f / fabs(hip_l_->ratio_) + delta_hip_l;
  joint_motor_zero_calibration_.hip_r =
      circle_r * 360.0f / fabs(hip_r_->ratio_) + delta_hip_r;
  joint_motor_zero_calibration_.knee_l =
      circle_l * 360.0f / fabs(knee_l_->ratio_) + delta_knee_l;
  joint_motor_zero_calibration_.knee_r =
      circle_r * 360.0f / fabs(knee_r_->ratio_) + delta_knee_r;
  // 调零至少持续一秒
  if (zero_calibrated_count >= CyclesRequired) {
    zero_calibrated_count = 0;
    zero_calibrated = true;
  }
}

void WheelLeggedChassis::Observer() {
  float hip_l_rad = math::deg2rad(hip_l_->realAngle());
  float hip_r_rad = math::deg2rad(hip_r_->realAngle());
  float hip_l_radps = math::dps2radps(hip_l_->realSpeed());
  float hip_r_radps = math::dps2radps(hip_r_->realSpeed());
  float knee_l_rad = math::deg2rad(knee_l_->realAngle());
  float knee_r_rad = math::deg2rad(knee_r_->realAngle());
  float knee_l_radps = math::dps2radps(knee_l_->realSpeed());
  float knee_r_radps = math::dps2radps(knee_r_->realSpeed());
  float wheel_l_rad = math::deg2rad(wheel_l_->realAngle());
  float wheel_r_rad = math::deg2rad(wheel_r_->realAngle());
  float wheel_l_radps = math::dps2radps(wheel_l_->realSpeed());
  float wheel_r_radps = math::dps2radps(wheel_r_->realSpeed());

  // Calculate leg length and its derivative
  // Knee motor angle must lead hip motor angle
  // Or the angular bisector may be in the opposite direction
  float knee_l_rad_use =
      knee_l_rad < hip_l_rad ? knee_l_rad + 2 * PI : knee_l_rad;
  float knee_r_rad_use =
      knee_r_rad < hip_r_rad ? knee_r_rad + 2 * PI : knee_r_rad;
  l_.phi_2_l = (knee_l_rad_use - hip_l_rad) / 2;
  l_.phi_2_r = (knee_r_rad_use - hip_r_rad) / 2;
  l_.phi_2_l_dot = (knee_l_radps - hip_l_radps) / 2;
  l_.phi_2_r_dot = (knee_r_radps - hip_r_radps) / 2;
  l_.l_l = Phi2ToLegLength(l_.phi_2_l);
  l_.l_r = Phi2ToLegLength(l_.phi_2_r);
  l_.l_l_dot = Phi2ToLegLengthDot(l_.phi_2_l, l_.phi_2_l_dot);
  l_.l_r_dot = Phi2ToLegLengthDot(l_.phi_2_r, l_.phi_2_r_dot);

  // Sensor feedback to state vector
  float last_theta_ll_dot = x_.theta_ll_dot;
  float last_theta_lr_dot = x_.theta_lr_dot;
  float last_s_dot = x_.s_dot;
  a_x_imu_ = -body_imu_->axWorld() * cosf(math::deg2rad(body_imu_->yaw())) -
             body_imu_->ayWorld() *
                 cosf(PI / 2 - math::deg2rad(body_imu_->yaw()));
  a_x_wheel_ = a_x_imu_ -
               (BodyAcceleration(l_.l_l, l_.l_l_dot, l_.l_l_ddot, x_.theta_ll,
                                 x_.theta_ll_dot, theta_ll_ddot_) +
                BodyAcceleration(l_.l_r, l_.l_r_dot, l_.l_r_ddot, x_.theta_lr,
                                 x_.theta_lr_dot, theta_lr_ddot_)) /
                   2;
  x_.s = -p_.R_w / 2 * (wheel_l_rad + wheel_r_rad);
  x_.s_dot = data_fusion_observer_.calc_s_dot(
      -p_.R_w / 2 * (wheel_l_radps + wheel_r_radps), a_x_wheel_, 0.f);
  x_.phi = math::deg2rad(body_imu_->yaw());
  x_.phi_dot = math::deg2rad(body_imu_->wzSensor());
  x_.theta_b = math::deg2rad(body_imu_->pitch());
  x_.theta_b_dot = math::deg2rad(body_imu_->wySensor());

  // Knee motor angle must lead hip motor angle
  // Or the angular bisector may be in the opposite direction
  x_.theta_ll =
      math::radNormalizePI((hip_l_rad + knee_l_rad_use) / 2.f + x_.theta_b);
  x_.theta_ll_dot = (hip_l_radps + knee_l_radps) / 2.f + x_.theta_b_dot;
  x_.theta_lr =
      math::radNormalizePI((hip_r_rad + knee_r_rad_use) / 2.f + x_.theta_b);
  x_.theta_lr_dot = (hip_r_radps + knee_r_radps) / 2.f + x_.theta_b_dot;

  absolute_pose_.yaw = body_imu_->yaw();
  if (body_imu_->roll() >= -90.f && body_imu_->roll() <= 90.f) {
    absolute_pose_.roll = body_imu_->roll();
    absolute_pose_.pitch = body_imu_->pitch();
  } else {  // 需要翻转
    absolute_pose_.roll = math::loopLimit(body_imu_->roll(), -90.f, 90.f);
    if (body_imu_->pitch() > 0.f)
      absolute_pose_.pitch = 180.f - body_imu_->pitch();
    else
      absolute_pose_.pitch = -180.f - body_imu_->pitch();
  }

  theta_ll_abs_ = math::radNormalizePI(l_.phi_2_l + hip_l_rad +
                                       math::deg2rad(absolute_pose_.pitch));
  theta_lr_abs_ = math::radNormalizePI(l_.phi_2_r + hip_r_rad +
                                       math::deg2rad(absolute_pose_.pitch));

  l_.l_l_ddot = l_l_ddot_calculator_.update(l_.l_l_dot);
  l_.l_r_ddot = l_r_ddot_calculator_.update(l_.l_r_dot);

  l_.psi = math::deg2rad(body_imu_->roll());
  l_.psi_dot = math::dps2radps(body_imu_->wxSensor());
  l_.height = (l_.l_l * cosf(x_.theta_ll) + l_.l_r * cosf(x_.theta_lr)) / 2.f;

  // Calculate x-axis acceleration of the body
  theta_ll_ddot_ = 0.99f * theta_ll_ddot_ +
                   0.01f * (x_.theta_ll_dot - last_theta_ll_dot) * 1e3f;
  theta_lr_ddot_ = 0.99f * theta_lr_ddot_ +
                   0.01f * (x_.theta_lr_dot - last_theta_lr_dot) * 1e3f;
  s_ddot_ = 0.99f * s_ddot_ + 0.01f * (x_.s_dot - last_s_dot) * 1e3f;

  // 获取功率控制所需数据
  power_control_.Observe(*this);

  // tof data process
  tof_data_.handle(x_.s_dot, x_.phi_dot, tof_comm_, l_.height, x_.theta_b,
                   jump_target_);
  /*if (tof_data_.reset_flag) {
    tof_data_.reset(tof_comm_);
  }*/
}

float WheelLeggedChassis::DataFusionObserver::calc_s_dot(float velocity,
                                                         float accel,
                                                         float force) {
  float x[2];
  float u[1] = {force};
  float z[2] = {velocity, accel};
  kf.updateOffline(x, u, z, K, 2, 1, 2);
  return x[0];
}

void WheelLeggedChassis::JumpFSM() {
  if (chassis_mode_ == ChassisMode::NORMAL) {
    crawl_cd_count_++;
  } else {
    crawl_cd_count_ = 0;
  }
  // 小陀螺用 NORMAL 的自动切 CRAWL 保护
  if (chassis_mode_ == ChassisMode::NORMAL &&
      slope_mode_ != SlopeMode::ON &&
      crawl_cd_count_ > kCrawlCDTime ||
      chassis_mode_ == ChassisMode::SPIN||
      (chassis_mode_ == ChassisMode::STEP_50 &&
        (edge_.get_state() == EdgeState::COOLDOWN ||
        edge_.get_state() == EdgeState::DETECTING))){
    if ((fabs(x_.theta_b) > kFullRecoveryAngle - math::deg2rad(8.f) &&
         fabs(x_.s_dot) > 2.f) ||
        fabs(l_.psi) > math::deg2rad(7.f) ||
        fabs(x_.theta_ll) > math::deg2rad(50.f) ||
        fabs(x_.theta_lr) > math::deg2rad(50.f) ||
        power_control_.two_wheels_mode) {
      chassis_mode_ = ChassisMode::CRAWL;
      auto_crawl_ = true;
      crawl_count_ = 0;
    }
    return;
  }
  if (chassis_mode_ == ChassisMode::STEP_READY_200) {
    step_ready_count_++;
    // if (fabs(x_.theta_b) > (kStartRecoveryAngle + kFullRecoveryAngle) / 2.f
    // &&
    //     step_ready_count_ >= kStepReadyTime) {
    if ((fabs(x_.theta_b) > (kStartRecoveryAngle + kFullRecoveryAngle) / 2.f ||
        fabs(x_.theta_ll + x_.theta_lr) / 2.f > math::deg2rad(23.f)) &&
        step_ready_count_ >= kStepReadyTime) {
      chassis_mode_ = ChassisMode::STEP_ANGLE;
      step_flag_ = true;
      step_angle_count_ = 0;
      step_ready_count_ = 0;
    }
  } else if (chassis_mode_ == ChassisMode::STEP_READY_150) {
    step_ready_count_++;
    if ((fabs(x_.theta_b) > (kStartRecoveryAngle + kFullRecoveryAngle) / 2.f ||
        fabs(x_.theta_ll + x_.theta_lr) / 2.f > math::deg2rad(27.f)) &&
        step_ready_count_ >= kStepReadyShorterTime) {
      chassis_mode_ = ChassisMode::STEP_ANGLE;
      step_flag_ = true;
      step_angle_count_ = 0;
      step_ready_count_ = 0;
        }
  }else if (chassis_mode_ == ChassisMode::STEP_ANGLE) {
    step_angle_count_++;
    if (step_angle_count_ > kStepAngleTime || l_.l_l < 0.2f && l_.l_r < 0.2f) {
      chassis_mode_ = ChassisMode::STEP_LENGTH;
    }
  } else if (chassis_mode_ == ChassisMode::STEP_LENGTH) {
    step_length_count_++;
    if (step_length_count_ > kStepLengthTime) {
      chassis_mode_ = ChassisMode::STEP_RECOVER;
      step_length_count_ = 0;
    }
  } else if (chassis_mode_ == ChassisMode::STEP_RECOVER) {
    if (fabs(x_.theta_ll - x_d_.theta_ll) < math::deg2rad(20) &&
        fabs(x_.theta_lr - x_d_.theta_lr) < math::deg2rad(20)) {
      step_flag_ = false;
      //      if (jump_target_ == JumpTarget::STEP200) {
      //        chassis_mode_ = ChassisMode::NORMAL;
      //        jump_target_ = JumpTarget::STEP300;
      //      } else if (jump_target_ == JumpTarget::STEP300) {
      //        chassis_mode_ = ChassisMode::STEP_READY_150;
      //        jump_target_ = JumpTarget::STEP200;
      //      }
      chassis_mode_ = ChassisMode::NORMAL;
    }
  } else if (chassis_mode_ == ChassisMode::JUMP_READY_HAND) {
    if (l_.height < 0.125f) {
      chassis_mode_ = ChassisMode::JUMP_JUMP;
    }
  } else if (chassis_mode_ == ChassisMode::JUMP_READY) {
    // 车身稳定后, 重置TOF数据
    bool body_pitch_down = false;
#if ROBOT_NATIONAL_SILVER
    body_pitch_down = true || x_.theta_b < math::deg2rad(0);
#elif ROBOT_NATIONAL_BLACK
    body_pitch_down = x_.theta_b < math::deg2rad(-2.f);
#elif ROBOT_NATIONAL_GOLD
    body_pitch_down = x_.theta_b < math::deg2rad(-2.f);
#endif
    //    if (fabs(math::degNormalize180(GMY.motor_data_.angle)) < 2.0f &&
    //        fabs(x_.phi_dot) < 0.05 && body_pitch_down &&
    //        tof_data_.reset_flag) {
    //      tof_data_.reset(tof_comm_);
    //      tof_data_.reset_flag = false;
    //    }
    if (tof_data_.reset_flag) {
      tof_data_.reset(tof_comm_);
    }

    float jump_speed_threshold = 2.f;
    if (jump_target_ == JumpTarget::STEP300) {
      jump_speed_threshold = 2.4f;
    } else if (jump_target_ == JumpTarget::STEP200) {
      jump_speed_threshold = 1.f;
    }else if (jump_target_ == JumpTarget::DOUBLE_STEP){
      jump_speed_threshold = 1.5f;
    } else if (jump_target_ == JumpTarget::SLOPE) {
      jump_speed_threshold = 1.2f;
    } else if (jump_target_ == JumpTarget::JUMP_STAIR) {
      jump_speed_threshold = 2.f;
    }
    // TOF数据重置后, 进行跳跃判断
    if (!tof_data_.reset_flag && tof_comm_->connect_.check() &&
        l_.height < 0.18f && x_.s_dot > jump_speed_threshold) {
      //      if (jump_target_ == JumpTarget::STEP200 &&
      //          tof_data_.closet_dis < jump_target_distance_ + 0.06f) {
      //        chassis_mode_ = ChassisMode::JUMP_JUMP;
      //      } else if (tof_data_.center_dis < jump_target_distance_ + 0.06f) {
      //        chassis_mode_ = ChassisMode::JUMP_JUMP;
      //      }
      if (tof_data_.center_dis < jump_target_distance_ && tof_data_.center_dis > jump_target_distance_ - 0.20f) {
        chassis_mode_ = ChassisMode::JUMP_JUMP;
      }
      // 姿态不稳终止跳跃
      //      if (fabs(math::degNormalize180(GMY.motor_data_.angle)) >
      //              tof_data_.jump_abort_threshold.delta_yaw &&
      //          !tof_data_.reset_flag) {
      //        chassis_mode_ = ChassisMode::NORMAL;
      //      }
    }
  } else if (chassis_mode_ == ChassisMode::JUMP_JUMP) {
    if (fabs(math::degNormalize180(GMY.motor_data_.angle)) >
        tof_data_.jump_abort_threshold.delta_yaw) {
      chassis_mode_ = ChassisMode::NORMAL;
    }
    if (l_.height > 0.34f) {
      chassis_mode_ = ChassisMode::JUMP_HOLD;
      jump_hold_count_ = 0;
    }
  } else if (chassis_mode_ == ChassisMode::JUMP_HOLD) {
    jump_hold_count_++;
    uint32_t jump_hold_time = 0;
    if (jump_target_ == JumpTarget::STEP200) {
      jump_hold_time = kJumpHoldShorterTime;
    } else if (jump_target_ == JumpTarget::SLOPE ||
               jump_target_ == JumpTarget::STEP300 ||
               jump_target_ == JumpTarget::BY_HAND) {
      jump_hold_time = kJumpHoldTime;
    } else if (jump_target_ == JumpTarget::DOUBLE_STEP) {
      jump_hold_time = kJumpDoubleStepHoldTime;
      step_flag_ = true;
    } else if (jump_target_ == JumpTarget::JUMP_STAIR) {
      jump_hold_time = kJumpStairHoldTime;
    }
    if (jump_hold_count_ > jump_hold_time) {
      if (jump_target_ == JumpTarget::JUMP_STAIR) {
        chassis_mode_ = ChassisMode::NORMAL;
      }
      chassis_mode_ = ChassisMode::JUMP_LAND;
      jump_land_count_ = 0;
    }
  } else if (chassis_mode_ == ChassisMode::JUMP_LAND) {
    jump_land_count_++;
    if (jump_land_count_ > kJumpLandTime) {
      if (jump_target_ == JumpTarget::DOUBLE_STEP) {
        chassis_mode_ = ChassisMode::STEP_READY_150;
      } else if (jump_target_ == JumpTarget::JUMP_STAIR){
        chassis_mode_ = ChassisMode::NORMAL;
      } else {
        chassis_mode_ = ChassisMode::JUMP_BRAKE;
        jump_brake_count_ = 0;
      }
    }
  } else if (chassis_mode_ == ChassisMode::JUMP_BRAKE) {
    jump_brake_count_++;
    if (jump_brake_count_ > kJumpBrakeTime) {
        chassis_mode_ = ChassisMode::NORMAL;
    }
  } else if (chassis_mode_ == ChassisMode::CRAWL) {
    crawl_count_++;
    if (auto_crawl_) {
      if (crawl_count_ > kCrawlTime && (fabs(x_.theta_b) < math::deg2rad(8.f) ||
          fabs(x_.s_dot) < 1.f)) {
        auto_crawl_ = false;
        chassis_mode_ = ChassisMode::NORMAL;
        SetLegLength(LegLengthPreset::DEFAULT);
      }
    }
  } else if (chassis_mode_ == ChassisMode::SQUAT) {
    squat_count_++;
    if (squat_count_ > kSquatTime) {
      chassis_mode_ = ChassisMode::NORMAL;
    }
  }
}

bool WheelLeggedChassis::AllMotorsConnected() const {
  return hip_l_->connect_.check() && hip_r_->connect_.check() &&
         knee_l_->connect_.check() && knee_r_->connect_.check() &&
         wheel_l_->connect_.check() && wheel_r_->connect_.check();
}

void WheelLeggedChassis::Reference() {
  CalculateKinematicLimit();

  // 单分派：运行时 step / jump / spin / normal 互斥（chassis_mode_ 单一枚举，
  // 且 control.cpp 保证进入 step/jump 前 spin==OFF）。每个模式 ref 内部先调
  // ReferenceLocomotion() 建立基线，再覆盖自己负责的字段，避免重复覆盖 x_d_。
  if (IsStepMode()) {
    ReferenceStep();
  } else if (IsJumpMode()) {
    ReferenceJump();
  } else if (chassis_mode_ == ChassisMode::SPIN) {
    spin_.reference(*this);
  } else if (chassis_mode_ == ChassisMode::STEP_50) {
    edge_.reference(*this);
  } else {
    ReferenceLocomotion();
  }

  ReferenceLegLength();  // 腿长对所有模式生效（含 stop / 恢复 / incline 腿长）
}

void WheelLeggedChassis::ReferenceLocomotion() {
  float target_velocity = math::limit(
      math::limit(reference_.velocity, -kinematic_limit_.velocity_max,
                  kinematic_limit_.velocity_max),
      x_.s_dot - kinematic_limit_.acceleration_max,
      x_.s_dot + kinematic_limit_.acceleration_max);

  float w_max = 1.5f; // TODO 限制高速转弯防侧倾翻车

  // locomotion
  x_d_.s = (displacement_mode_ == Displacement::CONTROL)
               ? x_d_.s + target_velocity * 1e-3f
               : x_.s;
  x_d_.s_dot = target_velocity;
  x_d_.phi =
      x_.phi + math::limit(reference_.delta_yaw, -w_max, w_max);
  x_d_.phi_dot =
      math::limit(reference_.yaw_velocity, -kinematic_limit_.yaw_velocity_max,
                  kinematic_limit_.yaw_velocity_max);
  if (slope_mode_ == SlopeMode::ON) {
    x_d_.phi_dot = 3.f * reference_.delta_yaw; // 3.f 飞坡档提高响应
  }
  // balance
  x_d_.theta_ll = ReferenceLegAngle(l_.l_l);
  x_d_.theta_ll_dot = 0.f;
  x_d_.theta_lr = ReferenceLegAngle(l_.l_r);
  x_d_.theta_lr_dot = 0.f;
  x_d_.theta_b = math::deg2rad(kPitchAngleOffset);
  x_d_.theta_b_dot = 0.f;

  // if (fly_mode_ == FlyMode::ON) {
  //   x_d_.theta_ll = 0;
  //   x_d_.theta_lr = 0;
  //

  // 非小陀螺时的偏航兜底减速
  if (chassis_mode_ != ChassisMode::SPIN && x_.phi_dot > math::deg2rad(500.f)) {
    x_d_.phi_dot = math::limit(0.f, x_.phi_dot - 8.f, x_.phi_dot + 8.f);
  }
}

void WheelLeggedChassis::ReferenceStep() {
  ReferenceLocomotion();  // 基线

  // reference for step
  // 台阶模式腿角向后打
  if (chassis_mode_ == ChassisMode::STEP_ANGLE ||
      chassis_mode_ == ChassisMode::STEP_LENGTH) {
    x_d_.theta_lr = math::deg2rad(-70.f);
    x_d_.theta_ll = math::deg2rad(-70.f);
  } else if (chassis_mode_ == ChassisMode::STEP_RECOVER) {
    x_d_.theta_lr = math::deg2rad(-5.f);
    x_d_.theta_ll = math::deg2rad(-5.f);
  }
}

void WheelLeggedChassis::ReferenceJump() {
  ReferenceLocomotion();  // 基线

  // reference for jumping
  // tof数据初始化需要倾斜以照射台阶
  if (chassis_mode_ == ChassisMode::JUMP_READY) {
    float delta_theta_b =
        x_.theta_b + tof_data_.r_data_.theta_tof - tof_data_.r_data_.theta_0;
    float k = 0.3f;
#if ROBOT_NATIONAL_SILVER
    if (jump_target_ == JumpTarget::SLOPE) {
      x_d_.theta_b = math::deg2rad(5.f) - k * delta_theta_b;
    } else {
      x_d_.theta_b = math::deg2rad(3.f) - k * delta_theta_b;
    }
#elif ROBOT_NATIONAL_BLACK
    if (jump_target_ == JumpTarget::SLOPE) {
      x_d_.theta_b = math::deg2rad(4.f) - k * delta_theta_b;
    } else {
      x_d_.theta_b = math::deg2rad(3.f) - k * delta_theta_b;
    }
#elif ROBOT_NATIONAL_GOLD
    auto v_max = kinematic_limit_.velocity_max;
    if (jump_target_ == JumpTarget::SLOPE) {
      x_d_.theta_b = math::deg2rad(2.f + 6 * (v_max - x_.s_dot) / v_max);
    } else {
      x_d_.theta_b = math::deg2rad(2.f + 6 * (v_max - x_.s_dot) / v_max);
    }
#endif
  }
  // 目标距离
  // 两级台阶
  if (jump_target_ == JumpTarget::STEP300) {
#if ROBOT_NATIONAL_SILVER
    jump_target_distance_ =
        math::limitMin(x_.s_dot * kJumpTime - 0.2325 + 0.20f, 0);
#elif ROBOT_NATIONAL_BLACK
    jump_target_distance_ =
        math::limitMin(x_.s_dot * kJumpTime - 0.2325 + 0.20f, 0);
#elif ROBOT_NATIONAL_GOLD
    jump_target_distance_ =
        math::limitMin(x_.s_dot * kJumpTime - 0.34f, 0);
#endif
  }
  // 200mm台阶
  else if (jump_target_ == JumpTarget::STEP200) {
#if ROBOT_NATIONAL_SILVER
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.25f, 0);
#elif ROBOT_NATIONAL_BLACK
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.15f, 0);
#elif ROBOT_NATIONAL_GOLD
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.16f, 0);
#endif
  }
  // 小跳加磕上二级台阶
  else if (jump_target_ == JumpTarget::DOUBLE_STEP) {
#if ROBOT_NATIONAL_SILVER
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.25f, 0);
#elif ROBOT_NATIONAL_BLACK
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.06f, 0);
#elif ROBOT_NATIONAL_GOLD
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.19f, 0);
#endif
  }
  // 倒飞坡
  else if (jump_target_ == JumpTarget::SLOPE) {
#if ROBOT_NATIONAL_SILVER
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.20f, 0);
#elif ROBOT_NATIONAL_BLACK
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.28f, 0);
#elif ROBOT_NATIONAL_GOLD
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.28f, 0);
#endif
  }
  // 跳上二级台阶
  else if (jump_target_ == JumpTarget::JUMP_STAIR) {
#if ROBOT_NATIONAL_SILVER
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime + 0.20f, 0);
#elif ROBOT_NATIONAL_BLACK
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime - 0.08f, 0);
#elif ROBOT_NATIONAL_GOLD
    jump_target_distance_ = math::limitMin(x_.s_dot * kJumpTime - 0.08f, 0);
#endif
  }

  // 调整空中姿态, 支持力点靠后则前倾, 靠前则后仰
  if (chassis_mode_ == ChassisMode::JUMP_JUMP ||
      chassis_mode_ == ChassisMode::JUMP_READY_HAND) {
#if ROBOT_NATIONAL_SILVER
    x_d_.theta_ll /= 2.5f;
    x_d_.theta_lr /= 2.5f;
#elif ROBOT_NATIONAL_BLACK
    x_d_.s_dot = 0.f;
    x_d_.theta_b = math::deg2rad(-15.f);
    x_d_.theta_ll = math::deg2rad(0.f);
    x_d_.theta_lr = math::deg2rad(0.f);
#elif ROBOT_NATIONAL_GOLD
    // x_d_.s_dot = 0.f;
    x_d_.theta_b = math::deg2rad(-25.f);
    x_d_.theta_ll /= 1.f;
    x_d_.theta_lr /= 1.f;
#endif
  }
  // 调整落地姿态
  else if (chassis_mode_ == ChassisMode::JUMP_HOLD) {
#if ROBOT_NATIONAL_SILVER
    x_d_.theta_ll = math::deg2rad(8.0f);
    x_d_.theta_lr = math::deg2rad(8.0f);
#elif ROBOT_NATIONAL_BLACK
    x_d_.theta_ll = math::deg2rad(0.0f);
    x_d_.theta_lr = math::deg2rad(0.0f);
#elif ROBOT_NATIONAL_GOLD
    x_d_.theta_ll = math::deg2rad(0.0f);
    x_d_.theta_lr = math::deg2rad(0.0f);
#endif
  } else if (chassis_mode_ == ChassisMode::JUMP_LAND) {
#if ROBOT_NATIONAL_SILVER
    x_d_.theta_ll = math::deg2rad(8.0f);
    x_d_.theta_lr = math::deg2rad(8.0f);
#elif ROBOT_NATIONAL_BLACK
    x_d_.theta_ll = math::deg2rad(0.0f);
    x_d_.theta_lr = math::deg2rad(0.0f);
#elif ROBOT_NATIONAL_GOLD
    x_d_.theta_ll = math::deg2rad(0.0f);
    x_d_.theta_lr = math::deg2rad(0.0f);
#endif
  }
  else if (chassis_mode_ == ChassisMode::JUMP_BRAKE) {
#if ROBOT_NATIONAL_SILVER
    x_d_.theta_ll = math::deg2rad(8.0f);
    x_d_.theta_lr = math::deg2rad(8.0f);
#elif ROBOT_NATIONAL_BLACK
    x_d_.theta_ll = math::deg2rad(0.0f);
    x_d_.theta_lr = math::deg2rad(0.0f);
#elif ROBOT_NATIONAL_GOLD
    x_d_.theta_ll = math::deg2rad(0.0f);
    x_d_.theta_lr = math::deg2rad(0.0f);
#endif
  }
}

void WheelLeggedChassis::ReferenceLegLength() {
  // Leg length
  float l = target_height_;
  if (chassis_mode_ == ChassisMode::STEP_READY_200 &&
      fabs(reference_.delta_yaw) < 1.6f) {
    l = 0.338f;
  } else if (chassis_mode_ == ChassisMode::STEP_READY_150 &&
             fabs(reference_.delta_yaw) < 1.6f) {
    l = 0.338f;
  } else if (chassis_mode_ == ChassisMode::STEP_ANGLE) {
    l = 0.338f;
    if ((l_.l_l+l_.l_r)/2<0.3f) {
      l = 0.26f;
    }
  } else if (chassis_mode_ == ChassisMode::STEP_LENGTH ||
             chassis_mode_ == ChassisMode::STEP_RECOVER) {
    l = 0.05f;
  } else if (chassis_mode_ == ChassisMode::JUMP_READY &&
             fabs(reference_.delta_yaw) < 1.6f) {
    l = 0.118f;
  } else if (chassis_mode_ == ChassisMode::JUMP_READY_HAND) {
    l = 0.07f;
  } else if (chassis_mode_ == ChassisMode::JUMP_HOLD) {
    if (jump_target_ == JumpTarget::DOUBLE_STEP) {
      l = 0.34f;
    }else {
      l = 0.08f;
    }
  } else if (chassis_mode_ == ChassisMode::JUMP_BRAKE) {
    l = 0.25f + (l - 0.25f) * (jump_brake_count_ / kJumpBrakeTime);
  } else if (chassis_mode_ == ChassisMode::CRAWL) {
    l = kLimit_.leg_length_min;
  } else if (chassis_mode_ == ChassisMode::SQUAT) {
    OscillationSquat(1.2f, 0.2f, 0.065f);
  } else if (chassis_mode_ == ChassisMode::SPIN) {
    l = spin_.reference_leg_length(l);
  } else if (chassis_mode_ == ChassisMode::STEP_50) {
    l = edge_.reference_leg_length(l);
  } else if (slope_mode_ == SlopeMode::ON) {
    l = 0.25f;
  } else if (tall_mode_ == TallMode::ON) {
    l = 0.338f;
  }

  // Recover the leg as the angle of the body gets larger
  // Linear recovery between kStartRecoveryAngle and kFullRecoveryAngle
  // 小陀螺沿用 NORMAL 的腿长恢复逻辑（旧模型中小陀螺即 chassis_mode_==NORMAL）
  if (chassis_mode_ == ChassisMode::NORMAL ||
      chassis_mode_ == ChassisMode::SPIN) {
    // Recover the leg only when the robot is on the ground
    // When the robot is in the air, legs need to be extended to prepare for
    // landing
    l -= math::limit((fabs(x_.theta_b) - kStartRecoveryAngle) /
                         (kFullRecoveryAngle - kStartRecoveryAngle),
                     0.f, 1.f) *
         (target_height_ - kLimit_.leg_length_min);
  }

  if (startup_state_ != StartupState::STARTUP_FINISHED) {
    l = 0.05f;
  }

  // StopController 对应腿长目标值
  if (work_mode_ == WorkMode::STOP) {
    if (stop_state_ == StopState::SQUAT || stop_state_ == StopState::ROTATE) {
      l = 0.1f;
    } else if (stop_state_ == StopState::EXTEND) {
      l = LinearMapping(stop_time_count_, extend_start_tick_, kStopTime,
                        extend_start_leg_length_,
                        kLimit_.leg_length_max + 0.05f);
    } else if (stop_state_ == StopState::FINISHED) {
      l = kLimit_.leg_length_max + 0.05f;
    }
  }

  l_d_.l_l = l_d_.l_r = l_d_.height = l;

  l_d_.psi = math::deg2rad(kRollAngleOffset);
}

void WheelLeggedChassis::Controller() {
  if (chassis_mode_ == ChassisMode::CRAWL) {
    CrawlController();
    SupportForce(SupportForceMode::NORMAL);
  } else if (chassis_mode_ == ChassisMode::SPIN) {
    spin_.controller(*this);
  } else if (chassis_mode_ == ChassisMode::STEP_50) {
    edge_.controller(*this);
  } else {
    LocomotionController();
    SupportForce(SupportForceMode::NORMAL);
  }

  VirtualModelControl();
}

void WheelLeggedChassis::LocomotionController() {
  // K is a function of the lengths of legs
  // Calculate K with the result of function fit in MATLAB
  static Matrix_f32<4, 10> K;
  const float l_l = l_.l_l;
  const float l_r = l_.l_r;
  const float ll = l_l * l_l;
  const float lr = l_l * l_r;
  const float rr = l_r * l_r; {
    float32_t* const pK = &K.at(0);
    // 50mm 挡位使用 balanced_version 的 LQR 增益
    const bool balanced = false;
    const float32_t* const p00 = balanced ? &chassis_fit_balanced::K00_data[0][0] : &chassis_fit::K00_data[0][0];
    const float32_t* const p01 = balanced ? &chassis_fit_balanced::K01_data[0][0] : &chassis_fit::K01_data[0][0];
    const float32_t* const p10 = balanced ? &chassis_fit_balanced::K10_data[0][0] : &chassis_fit::K10_data[0][0];
    const float32_t* const p02 = balanced ? &chassis_fit_balanced::K02_data[0][0] : &chassis_fit::K02_data[0][0];
    const float32_t* const p11 = balanced ? &chassis_fit_balanced::K11_data[0][0] : &chassis_fit::K11_data[0][0];
    const float32_t* const p20 = balanced ? &chassis_fit_balanced::K20_data[0][0] : &chassis_fit::K20_data[0][0];
    for (int i = 0; i < 4 * 10; ++i) {
      pK[i] =
          p00[i] + p01[i] * l_r + p10[i] * l_l + p02[i] * rr + p11[i] * lr + p20
          [i] * ll;
    }
  }
  {
    float32_t* const pK = &K.at(0);
    const auto apply = [pK](const float32_t f_row[4][10]) {
      const float32_t* pf = &f_row[0][0];
      for (int i = 0; i < 4 * 10; ++i)
        pK[i] *= pf[i];
    };
    if (chassis_mode_ == ChassisMode::JUMP_JUMP) {
      static const float32_t fd[4][10] = {{0, 0, 0, 0, 1, 1, 1, 1, 3, 3},
                                          {0, 0, 0, 0, 1, 1, 1, 1, 3, 3},
                                          {0, 0, 0, 0, 1, 1, 1, 1, 3, 3},
                                          {0, 0, 0, 0, 1, 1, 1, 1, 3, 3}};
      apply(fd);
    } else if (chassis_mode_ == ChassisMode::JUMP_HOLD ||
               chassis_mode_ == ChassisMode::JUMP_LAND) {
      static const float32_t fd[4][10] = {{0, 0, 0, 0, 1, 1, 1, 1, 0, 0},
                                          {0, 0, 0, 0, 1, 1, 1, 1, 0, 0},
                                          {0, 0, 0, 0, 1, 1, 1, 1, 0, 0},
                                          {0, 0, 0, 0, 1, 1, 1, 1, 0, 0}};
      apply(fd);
    } else if (chassis_mode_ == ChassisMode::STEP_RECOVER ||
               chassis_mode_ == ChassisMode::STEP_ANGLE ||
               chassis_mode_ == ChassisMode::STEP_LENGTH) {
      const float r = 0.0f;
      const float32_t fd[4][10] = {{0, 0, 0, 0, r, r, r, r, 0, 0},
                                   {0, 0, 0, 0, r, r, r, r, 0, 0},
                                   {0, 0, 0, 0, 1, 1, 1, 1, 0, 0},
                                   {0, 0, 0, 0, 1, 1, 1, 1, 0, 0}};
      apply(fd);
    } else {
      const float32_t fd[4][10] = {{1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
                                   {1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
                                   {1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
                                   {1, 1, 1, 1, 1, 1, 1, 1, 1, 1}};
      apply(fd);
    }
  }

  static Matrix_f32<10, 1> x_delta; {
    float32_t* const d = &x_delta.at(0);
    d[0] = x_d_.s - x_.s;
    d[1] = x_d_.s_dot - x_.s_dot;
    d[2] = x_d_.phi - x_.phi;
    d[3] = x_d_.phi_dot - x_.phi_dot;
    d[4] = x_d_.theta_ll - x_.theta_ll;
    d[5] = x_d_.theta_ll_dot - x_.theta_ll_dot;
    d[6] = x_d_.theta_lr - x_.theta_lr;
    d[7] = x_d_.theta_lr_dot - x_.theta_lr_dot;
    d[8] = x_d_.theta_b - x_.theta_b;
    d[9] = x_d_.theta_b_dot - x_.theta_b_dot;
  }

  float u[4] = {0, 0, 0, 0};
  {
    const float32_t* const pK = &K.at(0);
    const float32_t* const pd = &x_delta.at(0);
    for (int row = 0; row < 4; ++row) {
      const float32_t* Krow = pK + row * 10;
      for (int j = 0; j < 10; ++j)
        u[row]+= Krow[j] * pd[j];
    }
  }
  // LQR计算得到的力矩
  u_.T_wl = u[0];
  u_.T_wr = u[1];
  u_.T_hl = u[2];
  u_.T_hr = u[3];

  HipTorqueCompensation();
  WheelTorqueCompensation();
  power_control_.WheelTorqueLimitLqr(*this, K, x_delta);
  // 最终发送给轮电机的力矩
  motor_torque_.wheel_left = u_.T_wl;
  motor_torque_.wheel_right = u_.T_wr;
}

void WheelLeggedChassis::HipTorqueCompensation() {
  const float torque =
      leg_angle_difference_limit_.calc(0.f, x_.theta_ll - x_.theta_lr) *
      math::limit((l_.height - 0.09f) * 30.f, 0, 1);
  u_.T_hl += torque;
  u_.T_hr -= torque;
}
void WheelLeggedChassis::SupportForce(SupportForceMode mode) {
  float F_psi = roll_velocity_controller_.calc(
      roll_position_controller_.calc(l_d_.psi, l_.psi), l_.psi_dot);
  float F_l = leg_length_controller_.calc(l_d_.height, (l_.l_l + l_.l_r) / 2.f);
  float F_l_balanced = leg_length_controller_balanced_.calc(l_d_.height, (l_.l_l + l_.l_r) / 2.f);
  float F_l_balanced_l = leg_length_controller_balanced_l_.calc(l_d_.l_l, l_.l_l);
  float F_l_balanced_r = leg_length_controller_balanced_r_.calc(l_d_.l_r, l_.l_r);
  float F_l_fortress = leg_length_controller_fortress_.calc(l_d_.height, (l_.l_l + l_.l_r) / 2.f);
  float F_l_brake = leg_length_controller_brake_.calc(l_d_.height, (l_.l_l + l_.l_r) / 2.f);
  float F_l_l = leg_length_controller_l_.calc(l_d_.l_l, l_.l_l);
  float F_l_r = leg_length_controller_r_.calc(l_d_.l_r, l_.l_r);
  float F_l_l_jump = leg_length_controller_l_jump_.calc(l_d_.l_l, l_.l_l);
  float F_l_r_jump = leg_length_controller_r_jump_.calc(l_d_.l_r, l_.l_r);
  float F_l_l_land = leg_length_controller_l_land_.calc(l_d_.l_l, l_.l_l);
  float F_l_r_land = leg_length_controller_r_land_.calc(l_d_.l_r, l_.l_r);

  // TODO: eta
  float eta = 0.4f;
  float F_g = (p_.m_b / 2 + eta * p_.m_l) * p_.g;
  float F_I = (p_.m_b * (p_.l_c + l_.height) + eta * p_.m_l * l_.height * 2.f) *
              x_.s_dot * x_.phi_dot / (2 * p_.R_l);
  float startup_force_max = 300.f;
  float step_force_max = 300.f;
  if (mode == SupportForceMode::NORMAL) {
    if (chassis_mode_ == ChassisMode::JUMP_JUMP) {
      float jump_accel = 0.f;
      if (jump_target_ == JumpTarget::STEP200) {
        jump_accel = 3.f;
      } else if (jump_target_ == JumpTarget::DOUBLE_STEP) {
        jump_accel = 4.f;
      } else if (jump_target_ == JumpTarget::BY_HAND) {
        jump_accel = 3.8f;
      } else if (jump_target_ == JumpTarget::STEP300) {
        jump_accel = 5.5f;
      } else if (jump_target_ == JumpTarget::SLOPE) {
        jump_accel = 3.7f;
      } else if (jump_target_ == JumpTarget::JUMP_STAIR) {
        jump_accel = 4.2f;
      }
      F_v_l_ = -F_psi + F_g * jump_accel;
      F_v_r_ = F_psi + F_g * jump_accel;
    } else if (chassis_mode_ == ChassisMode::JUMP_HOLD) {
      F_v_l_ = F_l_l * 1.2f;
      F_v_r_ = F_l_r * 1.2f;
    } else if (chassis_mode_ == ChassisMode::STEP_ANGLE ||
               chassis_mode_ == ChassisMode::STEP_RECOVER ||
               chassis_mode_ == ChassisMode::CRAWL) {
      F_v_l_ = F_l_l;
      F_v_r_ = F_l_r;
    } else if (chassis_mode_ == ChassisMode::STEP_LENGTH) {
       F_v_l_ = math::limit(F_l_l, -step_force_max, step_force_max);
       F_v_r_ = math::limit(F_l_r, -step_force_max, step_force_max);
    } else if (chassis_mode_ == ChassisMode::JUMP_LAND) {
      // 防止伸腿速度不一样
      F_v_l_ = F_l_l_land + F_g * 1.6f;
      F_v_r_ = F_l_r_land + F_g * 1.6f;
    } else if (chassis_mode_ == ChassisMode::JUMP_BRAKE) {
      F_v_l_ = F_l_brake + F_g * 1.0f;
      F_v_r_ = F_l_brake + F_g * 1.0f;
    } else if (chassis_mode_ == ChassisMode::STEP_50 ) {
      if ( edge_.get_state() != EdgeState::COOLDOWN) {
        F_v_l_ = -F_psi + F_l_balanced + F_g;
        F_v_r_ = F_psi + F_l_balanced + F_g;
      } else {
        F_v_l_ = F_l_balanced_l + F_g;
        F_v_r_ = F_l_balanced_r + F_g;
      }
    } else if (chassis_mode_ == ChassisMode::SPIN && spin_.get_mode() == SpinMode::ON_FORTRESS) {
      F_v_l_ = -F_psi + F_l_fortress + F_g - F_I;
      F_v_r_ = F_psi + F_l_fortress + F_g + F_I;
    } else if (chassis_mode_ == ChassisMode::JUMP_READY){
      F_v_l_ = F_l_l_jump + F_g - F_I;
      F_v_r_ = F_l_r_jump + F_g + F_I;
    } else {
      F_v_l_ = -F_psi + F_l + F_g - F_I;
      F_v_r_ = F_psi + F_l + F_g + F_I;
    }
  } else if (mode == SupportForceMode::STARTUP) {
    F_v_l_ = math::limit(F_l_l, -startup_force_max, startup_force_max);
    F_v_r_ = math::limit(F_l_r, -startup_force_max, startup_force_max);
  }

  F_v_l_ -= SpringEquivalentForce(l_.l_l);
  F_v_r_ -= SpringEquivalentForce(l_.l_r);
}

void WheelLeggedChassis::VirtualModelControl() {
  // p = [l, theta_l, theta_w]; q = [alpha_hip, alpha_knee, alpha_wheel].
  // After folding the constant / antisymmetric Jacobian entries (see
  // docs/vmc_3x3_static_folding_report.md), J reduces to
  //     ⎡ a   -a    0 ⎤    a = ∂l/∂α_hip,    det(J) = a
  // J = ⎢ 0.5  0.5  0 ⎥    g = ∂θ_w/∂α_hip   (= -∂θ_w/∂α_knee)
  //     ⎣ g   -g    1 ⎦
  // Forward  T = Jᵀv  →  T_hip   =  a·F + 0.5·T_h + g·T_w
  //                       T_knee  = -a·F + 0.5·T_h - g·T_w
  //                       T_wheel =  T_w
  // Feedback v = (Jᵀ)⁻¹T → F = (T_hip - T_knee - 2g·T_wheel) / (2a)
  //                         T_h = T_hip + T_knee
  // a and g share sqrt(B² - A²·sin²φ₂); evaluate it once per leg.
  const float A = p_.leg.A;
  const float B = p_.leg.B;
  const float A2 = A * A;
  const float B2 = B * B;
  const float halfA = 0.5f * A;

  const float s_l = sinf(l_.phi_2_l);
  const float cs_l = cosf(l_.phi_2_l);
  const float inv_2root_l = 0.5f / sqrtf(B2 - A2 * s_l * s_l);
  const float a_l = halfA * s_l + A2 * s_l * cs_l * inv_2root_l;
  const float g_l = -A * cs_l * inv_2root_l;

  const float s_r = sinf(l_.phi_2_r);
  const float cs_r = cosf(l_.phi_2_r);
  const float inv_2root_r = 0.5f / sqrtf(B2 - A2 * s_r * s_r);
  const float a_r = halfA * s_r + A2 * s_r * cs_r * inv_2root_r;
  const float g_r = -A * cs_r * inv_2root_r;

  motor_torque_.hip_left = a_l * F_v_l_ + 0.5f * u_.T_hl + g_l * u_.T_wl;
  motor_torque_.knee_left = -a_l * F_v_l_ + 0.5f * u_.T_hl - g_l * u_.T_wl;
  motor_torque_.wheel_left = u_.T_wl;
  motor_torque_.hip_right = a_r * F_v_r_ + 0.5f * u_.T_hr + g_r * u_.T_wr;
  motor_torque_.knee_right = -a_r * F_v_r_ + 0.5f * u_.T_hr - g_r * u_.T_wr;
  motor_torque_.wheel_right = u_.T_wr;

  // TODO: should be moved to observer? current to torque?
  // Wheel coupling is now part of J, so SupportForce() no longer needs to
  // pre-subtract WheelTorqueEquivalentForce on the forward path.
  const float T_hip_l_meas = hip_l_->motor_data_.current;
  const float T_knee_l_meas = knee_l_->motor_data_.current;
  const float T_wheel_l_meas = wheel_l_->motor_data_.current;
  const float T_hip_r_meas = hip_r_->motor_data_.current;
  const float T_knee_r_meas = knee_r_->motor_data_.current;
  const float T_wheel_r_meas = wheel_r_->motor_data_.current;

  const float inv_2a_l = 0.5f / a_l;
  const float inv_2a_r = 0.5f / a_r;
  v_l_.F = (T_hip_l_meas - T_knee_l_meas - 2.f * g_l * T_wheel_l_meas) *
           inv_2a_l +
           SpringEquivalentForce(l_.l_l);
  v_l_.T_h = T_hip_l_meas + T_knee_l_meas;
  v_r_.F = (T_hip_r_meas - T_knee_r_meas - 2.f * g_r * T_wheel_r_meas) *
           inv_2a_r +
           SpringEquivalentForce(l_.l_r);
  v_r_.T_h = T_hip_r_meas + T_knee_r_meas;
}

void WheelLeggedChassis::ExternalVirtualForce() {
  // 广义动量观测器 :
  //   在虚拟腿广义坐标 q = [l, theta_l] 上估计外部广义力 tau_ext = [F_ext, T_h_ext]。
  //
  //   动力学:  M(q) q̈ + C(q,q̇) q̇ + G(q) = tau_app + tau_ext
  //   广义动量 p = M(q) q̇, 利用 Ṁ = C + Cᵀ 得
  //            ṗ = tau_app + tau_ext + Cᵀ q̇ − G
  //   观测器:  r = K_O ( p − ∫(tau_app + Cᵀq̇ − G + r) dt )
  //            求导⟹  ṙ = K_O (tau_ext − r)   —— tau_ext 的一阶低通估计, 带宽 K_O。
  //
  //   点质量极坐标模型 —— 腿简化为偏心连杆:
  //     腿质量 m_l 集中于连杆中心(半径 l/2), 轮质量 m_w 于末端(半径 l)。
  //     动能权重 Σmᵢcᵢ² ⟹ 惯量等效质量 m_I = m_w + m_l/4  (径向平动)
  //     势能权重 Σmᵢcᵢ  ⟹ 重力等效质量 m_g = m_w + m_l/2   (偏心故 m_I ≠ m_g)
  //     摆动通道转动惯量 J(l) = I_leg(l)[见 legInertia 表格] + m_w·l²
  //     M = diag(m_I, J(l))
  //     Cᵀq̇ − G = [ ½·J'(l)·θ̇² − m_g·g·cosθ ,  m_g·g·l·sinθ ]ᵀ
  //   q 的共轭广义力恰为 [F(径向力 N), T_h(摆动扭矩 N·m)], 与 VMC 的 v_*_ 对应。
  //
  //   applied 广义力 tau_app 有两档来源 (由 f_app_source_ 切换):
  //     MEASURED_CURRENT: VMC 从"实测电流"反解的 v_l_/v_r_ (真实施加力);
  //     CONTROL_TARGET  : 控制系统下发的目标指令反解值 (期望施加力)。
  //       指令正向映射 T_hip= a·F_v+½·T_h,  T_knee=-a·F_v+½·T_h, 逆解还原为
  //       F = F_v_ (+弹簧等效力, 与档1同惯例),  T_h = u_.T_h。
  //   两档都不做"测量−指令"相减 —— 观测器扣除的是模型(重力+科氏/离心), 而非
  //   伺服指令, 故理想力矩源下仍能检出外力。
  //
  //   自动纠偏: 该腿离地(ground_factor 低)时不存在真实外载, 残差应为 0,
  //     此时把残余偏置缓慢学入 bias_ 并在输出扣除, 消除稳态漂移;
  //     落地时门控关闭, 避免把地面支持力当偏置学掉。
  //   依赖 v_l_/v_r_ 或控制指令, 必须在 VirtualModelControl() 之后调用。
  constexpr float dt = 1e-3f;  // 主循环 1kHz
  // 地面支持力占比低于阈值视为该腿腾空, 允许纠偏
  constexpr float kAirborneGroundFactor = 0.05f;
  const bool airborne_l = ground_factor_l_ < kAirborneGroundFactor;
  const bool airborne_r = ground_factor_r_ < kAirborneGroundFactor;

  // 按档位选择 applied 广义力来源
  VirtualVector f_app_l, f_app_r;
  if (f_app_source_ == AppliedForceSource::CONTROL_TARGET) {
    // 档2: 控制系统目标指令反解 (期望施加力)
    //   F_v_l_ 已在 SupportForce() 末尾减过弹簧等效力, 这里加回以与档1(v_l_.F)
    //   保持同惯例; 摆动扭矩指令为 u_.T_hl/u_.T_hr。
    f_app_l.F = F_v_l_ + SpringEquivalentForce(l_.l_l);
    f_app_l.T_h = u_.T_hl;
    f_app_r.F = F_v_r_ + SpringEquivalentForce(l_.l_r);
    f_app_r.T_h = u_.T_hr;
  } else {
    // 档1: 实测电流经 VMC 逆映射 (真实施加力)
    f_app_l = v_l_;
    f_app_r = v_r_;
  }

  UpdateMomentumObserver(momentum_observer_l_, f_app_l, v_l_ext_, l_.l_l,
                         l_.l_l_dot, x_.theta_ll, x_.theta_ll_dot, airborne_l,
                         dt);
  UpdateMomentumObserver(momentum_observer_r_, f_app_r, v_r_ext_, l_.l_r,
                         l_.l_r_dot, x_.theta_lr, x_.theta_lr_dot, airborne_r,
                         dt);
}

void WheelLeggedChassis::UpdateMomentumObserver(MomentumObserver& obs,
                                                const VirtualVector& v_applied,
                                                VirtualVector& v_ext, float l,
                                                float l_dot, float theta,
                                                float theta_dot,
                                                bool allow_bias_update,
                                                float dt) {
  const float m_I = obs.m_inertia;  // 惯量等效质量 m_w + m_l/4
  const float m_g = obs.m_grav;     // 重力等效质量 m_w + m_l/2
  const float m_w = obs.m_wheel;    // 轮质量 (摆动通道末端点质量)
  const float g = p_.g;

  // 摆动(θ)通道转动惯量 J(l) = I_leg(l)[查表, 腿组件绕髋] + m_w·l² (轮末端点质量)
  const float J = leg_inertia_table::interp(l) + m_w * l * l;
  // dJ/dl = I_leg'(l) + 2·m_w·l, 用于径向离心项 ½·J'·θ̇²
  const float J_prime = leg_inertia_table::interpDeriv(l) + 2.f * m_w * l;

  // 广义动量 p = M q̇ = [ m_I·l̇ , J(l)·θ̇ ]
  const float p_F = m_I * l_dot;
  const float p_Th = J * theta_dot;

  // 首个周期用当前动量初始化积分项, 使残差从 0 起步, 避免上电冲激
  if (!obs.initialized) {
    obs.integral_F = p_F;
    obs.integral_Th = p_Th;
    obs.initialized = true;
    v_ext.F = 0.f;
    v_ext.T_h = 0.f;
    return;
  }

  // 残差 r = K_O (p − integral)  —— 外部广义力 (含模型偏置) 的一阶低通估计
  const float r_F = obs.k_o_F * (p_F - obs.integral_F);
  const float r_Th = obs.k_o_Th * (p_Th - obs.integral_Th);

  // Cᵀq̇ − G (按 M=diag(m_I, J(l)) 由 Christoffel 推得):
  //   径向 = ½·J'(l)·θ̇² − m_g·g·cosθ ;  摆动 = m_g·g·l·sinθ
  const float coriolis_gravity_F =
      0.5f * J_prime * theta_dot * theta_dot - m_g * g * cosf(theta);
  const float coriolis_gravity_Th = m_g * g * l * sinf(theta);

  // integral += (tau_app + (Cᵀq̇ − G) + r) dt
  obs.integral_F += (v_applied.F + coriolis_gravity_F + r_F) * dt;
  obs.integral_Th += (v_applied.T_h + coriolis_gravity_Th + r_Th) * dt;
  constexpr float kBiasQuasiStaticLDot = 0.03f;    // m/s
  constexpr float kBiasQuasiStaticThDot = 0.15f;   // rad/s
  constexpr float kBiasAdaptGain = 1.f;           // rad/s, 偏置学习带宽(时间常数~2s)
  if (allow_bias_update && fabsf(l_dot) < kBiasQuasiStaticLDot &&
      fabsf(theta_dot) < kBiasQuasiStaticThDot) {
    obs.bias_F += kBiasAdaptGain * (r_F - obs.bias_F) * dt;
    obs.bias_Th += kBiasAdaptGain * (r_Th - obs.bias_Th) * dt;
  }

  // 扣除偏置后输出净外部广义力
  v_ext.F = r_F - obs.bias_F;
  v_ext.T_h = r_Th - obs.bias_Th;
}

void WheelLeggedChassis::AddLegLength(float delta) {
  target_height_ = math::limit(target_height_ + delta, kLimit_.leg_length_min,
                               kLimit_.leg_length_max);
}

void WheelLeggedChassis::SetLegLength(
    WheelLeggedChassis::LegLengthPreset leg_length) {
  if (leg_length == LegLengthPreset::DEFAULT) {
    target_height_ = 0.17f;
  } else if (leg_length == LegLengthPreset::HIGHEST) {
    target_height_ = kLimit_.leg_length_max;
  } else if (leg_length == LegLengthPreset::LOWEST) {
    target_height_ = kLimit_.leg_length_min;
  } else if (leg_length == LegLengthPreset::TOP) {
    target_height_ = 0.17f;
  }
}

// 蹲起运动，frequency(Hz)频率,balance_height(m)平衡位置,amplitude(m)振幅
void WheelLeggedChassis::OscillationSquat(const float frequency,
                                          const float balance_height,
                                          const float amplitude) {
  const float cycle_time = 1000.f / frequency;  // ms
  target_height_ =
      amplitude * sinf(2 * PI * HAL_GetTick() / cycle_time) + balance_height;
}

void WheelLeggedChassis::SetTarget(float velocity, float yaw_velocity,
                                   float delta_yaw) {
  reference_.velocity = velocity;
  reference_.yaw_velocity = yaw_velocity;
  reference_.delta_yaw = delta_yaw;
}

void WheelLeggedChassis::SetMotorTorque() {
  if ((work_mode_ == WorkMode::STOP && stop_state_ == StopState::FINISHED) ||
      !AllMotorsConnected() || !GMY.connect_.check() || !zero_calibrated) {
    if (!hip_l_->connect_.check() && !hip_r_->connect_.check() &&
        !knee_l_->connect_.check() && !knee_r_->connect_.check()) {
      zero_calibrated = false;
    }
    all_motor_connection_ = false;
    wheel_l_->targetTorque() = 0.f;
    wheel_r_->targetTorque() = 0.f;
    knee_l_->targetTorque() = 0.f;
    knee_r_->targetTorque() = 0.f;
    hip_l_->targetTorque() = 0.f;
    hip_r_->targetTorque() = 0.f;
  } else {
    all_motor_connection_ = true;
    wheel_l_->targetTorque() = motor_torque_.wheel_left;
    wheel_r_->targetTorque() = motor_torque_.wheel_right;
    knee_l_->targetTorque() = motor_torque_.knee_left;
    knee_r_->targetTorque() = motor_torque_.knee_right;
    hip_l_->targetTorque() = motor_torque_.hip_left;
    hip_r_->targetTorque() = motor_torque_.hip_right;
  }
}

void WheelLeggedChassis::Predictor() {
  //static Matrix_f32<10, 1> x;
  // {
    float32_t x_data[10] = {x_.s,          x_.s_dot,        x_.phi,
                               x_.phi_dot,    x_.theta_ll,     x_.theta_ll_dot,
                               x_.theta_lr,   x_.theta_lr_dot, x_.theta_b,
                               x_.theta_b_dot};
  //   x = Matrix_f32<10, 1>(x_data);
  // }

  //static Matrix_f32<4, 1> u;
  // {
    float32_t u_data[4] = {u_.T_wl, u_.T_wr, u_.T_hl, u_.T_hr};
  //   u = Matrix_f32<4, 1>(u_data);
  // }
  //
  // static Matrix_f32<10, 10> A;
  // A = chassis_fit::A00 + chassis_fit::A10 * l_.l_l + chassis_fit::A01 * l_.l_r +
  //     chassis_fit::A20 * powf(l_.l_l, 2) +
  //     chassis_fit::A11 * (l_.l_l * l_.l_r) + chassis_fit::A02 * powf(l_.l_r, 2);
  float A2[10];
  for (int i = 0;i < 10;i++) {
    A2[i] = chassis_fit::A00_data[1][i] + chassis_fit::A10_data[1][i] * l_.l_l +
      chassis_fit::A01_data[1][i] * l_.l_r + chassis_fit::A20_data[1][i] * powf(l_.l_l, 2) +
      chassis_fit::A11_data[1][i] * (l_.l_l * l_.l_r) + chassis_fit::A02_data[1][i] * powf(l_.l_r, 2);
  }
  float A4[10];
  for (int i = 0;i < 10;i++) {
    A4[i] = chassis_fit::A00_data[3][i] + chassis_fit::A10_data[3][i] * l_.l_l +
      chassis_fit::A01_data[3][i] * l_.l_r + chassis_fit::A20_data[3][i] * powf(l_.l_l, 2) +
      chassis_fit::A11_data[3][i] * (l_.l_l * l_.l_r) + chassis_fit::A02_data[3][i] * powf(l_.l_r, 2);
  }

  // static Matrix_f32<10, 4> B;
  // B = chassis_fit::B00 + chassis_fit::B10 * l_.l_l + chassis_fit::B01 * l_.l_r +
  //     chassis_fit::B20 * powf(l_.l_l, 2) +
  //     chassis_fit::B11 * (l_.l_l * l_.l_r) + chassis_fit::B02 * powf(l_.l_r, 2);
  float B2[4];
  for (int i = 0;i < 4;i++) {
    B2[i] = chassis_fit::B00_data[1][i] + chassis_fit::B10_data[1][i] * l_.l_l +
      chassis_fit::B01_data[1][i] * l_.l_r + chassis_fit::B20_data[1][i] * powf(l_.l_l, 2) +
      chassis_fit::B11_data[1][i] * (l_.l_l * l_.l_r) + chassis_fit::B02_data[1][i] * powf(l_.l_r, 2);
  }
  float B4[4];
  for (int i = 0;i < 4;i++) {
    B4[i] = chassis_fit::B00_data[3][i] + chassis_fit::B10_data[3][i] * l_.l_l +
      chassis_fit::B01_data[3][i] * l_.l_r + chassis_fit::B20_data[3][i] * powf(l_.l_l, 2) +
      chassis_fit::B11_data[3][i] * (l_.l_l * l_.l_r) + chassis_fit::B02_data[3][i] * powf(l_.l_r, 2);
  }

  // static Matrix_f32<10, 1> x_dot;
  // x_dot = A * x + B * u;

  // only calculate s_ddot and phi_ddot 减少算力消耗保证实时性
  // A_row2 * x + B_row2 * u
  float s_ddot = 0;
  for (int i = 0; i < 10; i++) {
    s_ddot += A2[i] * x_data[i];
  }
  for (int i = 0; i < 4; i++) {
    s_ddot += B2[i] * u_data[i];
  }
  x_dot_.s_ddot = s_ddot;
  // A_row4 * x + B_row4 * u
  float phi_ddot = 0;
  for (int i = 0; i < 10; i++) {
    phi_ddot += A4[i] * x_data[i];
  }
  for (int i = 0; i < 4; i++) {
    phi_ddot += B4[i] * u_data[i];
  }
  x_dot_.phi_ddot = phi_ddot;

  // x_dot_.s_dot = x_dot.at(0);
  // x_dot_.s_ddot = x_dot.at(1);
  // x_dot_.phi_dot = x_dot.at(2);
  // x_dot_.phi_ddot = x_dot.at(3);
  // x_dot_.theta_ll_dot = x_dot.at(4);
  // x_dot_.theta_ll_ddot = x_dot.at(5);
  // x_dot_.theta_lr_dot = x_dot.at(6);
  // x_dot_.theta_lr_ddot = x_dot.at(7);
  // x_dot_.theta_b_dot = x_dot.at(8);
  // x_dot_.theta_b_ddot = x_dot.at(9);
  //
  // // x_hat = x + 0.001 * x_dot
  // // Predict the state in the next millisecond
  // x_hat_.s = x_.s + x_dot_.s_dot * 1e-3f;
  x_hat_.s_dot = x_.s_dot + x_dot_.s_ddot * 1e-3f;
  // x_hat_.phi = x_.phi + x_dot_.phi_dot * 1e-3f;
  x_hat_.phi_dot = x_.phi_dot + x_dot_.phi_ddot * 1e-3f;
  // x_hat_.theta_ll = x_.theta_ll + x_dot_.theta_ll_dot * 1e-3f;
  // x_hat_.theta_ll_dot = x_.theta_ll_dot + x_dot_.theta_ll_ddot * 1e-3f;
  // x_hat_.theta_lr = x_.theta_lr + x_dot_.theta_lr_dot * 1e-3f;
  // x_hat_.theta_lr_dot = x_.theta_lr_dot + x_dot_.theta_lr_ddot * 1e-3f;
  // x_hat_.theta_b = x_.theta_b + x_dot_.theta_b_dot * 1e-3f;
  // x_hat_.theta_b_dot = x_.theta_b_dot + x_dot_.theta_b_ddot * 1e-3f;

  predictor_.wheel_speed_l = (x_hat_.phi_dot * p_.R_l - x_hat_.s_dot) / p_.R_w;
  predictor_.wheel_speed_r = -(x_hat_.s_dot + x_hat_.phi_dot * p_.R_l) / p_.R_w;
}

void WheelLeggedChassis::WheelTorqueCompensation() {
  // // 防止轮速过大超功率
  // const float omega_max = kinematic_limit_.velocity_max / p_.R_w * 1.2f;
  // // 两个omega同方向同符号的 减速比一正一负
  // const float omega_l = math::dps2radps(wheel_l_->control_data_.fdb_speed);
  // const float omega_r = math::dps2radps(wheel_r_->control_data_.fdb_speed);
  // // 防止小陀螺误触发
  // if (reference_.yaw_velocity < kinematic_limit_.yaw_velocity_max * 0.4f) {
  //   if (fabs(omega_l) > omega_max) {
  //     u_.T_wl += speed_limit_controller_.calc(omega_max *
  //     math::sign(omega_l),
  //                                             omega_l);
  //   }
  //   if (fabs(omega_r) > omega_max) {
  //     u_.T_wr += speed_limit_controller_.calc(omega_max *
  //     math::sign(omega_r),
  //                                             omega_r);
  //   }
  // }
  // 打滑控制version2 模型自适应力矩补偿
    model_adapt_.wheel_speed_actual_l = math::dps2radps(wheel_l_->realSpeed());
    model_adapt_.wheel_speed_actual_r = math::dps2radps(wheel_r_->realSpeed());
    // 实际上是只有Kp的
    model_adapt_.T_wl_compensate = model_adapt_.k * (predictor_.wheel_speed_l - model_adapt_.wheel_speed_actual_l);
    model_adapt_.T_wr_compensate = model_adapt_.k * (predictor_.wheel_speed_r - model_adapt_.wheel_speed_actual_r);
    //给腿部加补偿力矩，保持腿角不过调
    u_.T_wl += model_adapt_.T_wl_compensate;
    u_.T_wr += model_adapt_.T_wr_compensate;
}

void WheelLeggedChassis::GroundSupportForce() {
  a_z_ = 0.9f * a_z_ + 0.1f * body_imu_->azWorld();
  F_N_l_ = v_l_.F * cosf(x_.theta_ll) - v_l_.T_h * sinf(x_.theta_ll) / l_.l_l +
           p_.m_w * (p_.g + a_z_ - l_.l_l_ddot * cosf(x_.theta_ll)) +
           p_.m_l * (p_.g + a_z_ - l_.l_l_ddot * cosf(x_.theta_ll) * 0.5f);
  F_N_r_ = v_r_.F * cosf(x_.theta_lr) - v_r_.T_h * sinf(x_.theta_lr) / l_.l_r +
           p_.m_w * (p_.g + a_z_ - l_.l_r_ddot * cosf(x_.theta_lr)) +
           p_.m_l * (p_.g + a_z_ - l_.l_r_ddot * cosf(x_.theta_lr) * 0.5f);
  F_N_ = (F_N_l_ + F_N_r_) / 2;

  ground_factor_ = math::limit(
      (F_N_l_ + F_N_r_) / ((p_.m_b + p_.m_l * 2.f) * p_.g), 0.f, 1.f);
  ground_factor_l_ =
      math::limit(F_N_l_ / ((p_.m_b * 0.5f + p_.m_l) * p_.g), 0.f, 1.f);
  ground_factor_r_ =
      math::limit(F_N_r_ / ((p_.m_b * 0.5f + p_.m_l) * p_.g), 0.f, 1.f);
}

float WheelLeggedChassis::Phi1ToLegLength(float phi_1) {
  const float& A = p_.leg.A;
  const float& B = p_.leg.B;
  return sqrtf(powf(A, 2) + powf(B, 2) - 2 * A * B * cosf(phi_1));
}

float WheelLeggedChassis::Phi1ToLegLengthDot(float phi_1, float phi_1_dot) {
  const float& A = p_.leg.A;
  const float& B = p_.leg.B;
  return (A * B * sinf(phi_1) * phi_1_dot) /
         sqrtf(powf(A, 2) + powf(B, 2) - 2 * A * B * cosf(phi_1));
}

float WheelLeggedChassis::Phi2ToLegLength(float phi_2) {
  const float& A = p_.leg.A;
  const float& B = p_.leg.B;
  return A * cosf(phi_2) + sqrtf(powf(B, 2) - powf(A * sinf(phi_2), 2));
}

float WheelLeggedChassis::Phi2ToLegLengthDot(float phi_2, float phi_2_dot) {
  const float& A = p_.leg.A;
  const float& B = p_.leg.B;
  return -A * sinf(phi_2) * phi_2_dot -
         (powf(A, 2) * sinf(2 * phi_2) * phi_2_dot) /
             (2 * sqrtf(powf(B, 2) - powf(A * sinf(phi_2), 2)));
}

float WheelLeggedChassis::LegLengthToPhi2(float l) {
  const float& A = p_.leg.A;
  const float& B = p_.leg.B;
  return acosf((powf(A, 2) + powf(l, 2) - powf(B, 2)) / (2 * A * l));
}

float WheelLeggedChassis::LegLengthToPhi2Dot(float l, float l_dot) {
  const float& A = p_.leg.A;
  const float& B = p_.leg.B;
  return -((powf(l, 2) - powf(A, 2) + powf(B, 2)) * l_dot) /
         (2 * A * powf(l, 2) *
          sqrtf(1 - powf(((powf(A, 2) + powf(l, 2) - powf(B, 2)) / (2 * A * l)),
                         2)));
}

float WheelLeggedChassis::ReferenceLegAngle(float leg_length) {
#if ROBOT_NATIONAL_SILVER
  return -10.825f * powf(leg_length, 4) + 16.196f * powf(leg_length, 3) -
         9.2976 * powf(leg_length, 2) + 2.5441f * leg_length - 0.2817f;
#elif ROBOT_NATIONAL_BLACK
  return -10.825f * powf(leg_length, 4) + 16.196f * powf(leg_length, 3) -
         9.2976 * powf(leg_length, 2) + 2.4441f * leg_length - 0.2600f;
#elif ROBOT_LEAGUE_HERO
  return 0.f;  // todo
#elif ROBOT_NATIONAL_GOLD
  //  return 3.5291f * powf(leg_length, 3) - 3.1888f * powf(leg_length, 2) +
  //         1.0692f * leg_length - 0.2621f;
  return -10.825f * powf(leg_length, 4) + 16.196f * powf(leg_length, 3) -
         8.7976 * powf(leg_length, 2) + 1.9941f * leg_length - 0.1730f;
#endif
}

float WheelLeggedChassis::BodyAcceleration(float l, float l_dot, float l_ddot,
                                           float theta, float theta_dot,
                                           float theta_ddot) {
  return (l_ddot * sinf(theta) + l_dot * cosf(theta) * theta_dot +
          l_dot * cosf(theta) * theta_dot -
          l * sinf(theta) * powf(theta_dot, 2) + l * cosf(theta) * theta_ddot);
}

bool WheelLeggedChassis::IfRotateNeeded() const {
  return x_.theta_ll > math::deg2rad(50.f) ||
         x_.theta_ll < math::deg2rad(-120.f) ||
         x_.theta_lr > math::deg2rad(50.f) ||
         x_.theta_lr < math::deg2rad(-120.f);
}

void WheelLeggedChassis::StartupFSM() {
  if (!zero_calibrated) {
    startup_state_ = StartupState::ZERO_CALIBRATION;
  }
  if (startup_state_ == StartupState::ZERO_CALIBRATION) {
    if (!motor_reset) {
      MotorReset();
    }
    if (motor_reset) {
      ZeroCalibrate();
    }
    if (zero_calibrated) {
      startup_state_ = StartupState::ROTATE;
    }
  } else if (startup_state_ == StartupState::ROTATE) {
    if (!IfRotateNeeded() && fabs(x_.theta_ll_dot) < 0.1f &&
        fabs(x_.theta_lr_dot) < 0.1f ||
        fabs(v_l_ext_.T_h) > kRotateBlockTorque && fabs(v_r_ext_.T_h) > kRotateBlockTorque) {
      startup_state_ = StartupState::ADJUST_LEG_ANGLE;
      adjust_leg_angle_l_.reset();
      adjust_leg_angle_r_.reset();
    }

    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
        }
      }
    }

  } else if (startup_state_ == StartupState::ADJUST_LEG_ANGLE) {
    if (v_l_ext_.F > kAdjustLegBlockForce ||
        v_r_ext_.F > kAdjustLegBlockForce) {
      startup_state_ = StartupState::ADJUST_LEG_ANGLE_ROTATE;
      adjust_leg_angle_l_.reset();
      adjust_leg_angle_r_.reset();}
    if (fabs(x_.theta_ll) < 0.4f && fabs(x_.theta_lr) < 0.4f &&
        l_.l_l < 0.22f && l_.l_r < 0.22f) {
      chassis_start_tick_ = HAL_GetTick();
      startup_state_ = StartupState::STARTUP_FINISHED;
    } else if (IfRotateNeeded()) {
      startup_state_ = StartupState::ROTATE;
    }

    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
        }
      }
    }

  } else if (startup_state_ == StartupState::ADJUST_LEG_ANGLE_ROTATE) {
    if (fabsf(x_.theta_ll - kAdjustLegRotateTarget) < kAdjustLegRotatedTol &&
        fabsf(x_.theta_lr - kAdjustLegRotateTarget) < kAdjustLegRotatedTol) {
      startup_state_ = StartupState::ADJUST_LEG_ANGLE;
      adjust_leg_angle_l_.reset();
      adjust_leg_angle_r_.reset();
    }

  } else if (startup_state_ == StartupState::STARTUP_FINISHED) {
    // If the leg is too far away from balance state, go back to startup mode
    if ((fabs(x_.theta_ll) > kThetaLSafetyThreshold ||
         fabs(x_.theta_lr) > kThetaLSafetyThreshold) &&
        (HAL_GetTick() - chassis_start_tick_) > 500 && !step_flag_) {
      if (IfRotateNeeded()) {
        startup_state_ = StartupState::ROTATE;
      } else {
        startup_state_ = StartupState::ADJUST_LEG_ANGLE;
        adjust_leg_angle_l_.reset();
        adjust_leg_angle_r_.reset();
      }
      { // reset all modes and parameters to default value
        target_height_ = 0.17f;
        displacement_mode_ = Displacement::NO_CONTROL;
        slope_mode_ = SlopeMode::OFF;
        fly_mode_ = FlyMode::OFF;
        tall_mode_ = TallMode::OFF;
        chassis_mode_ = ChassisMode::NORMAL;
      }
    }

    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
        }
      }
    }

  } else if (startup_state_ == StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // BACK: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++rotate_tick_;
        }
        if (rotate_tick_ >= rotate_tick_limit_ ||
            (!IfRotateNeededWhenPitchBack() && fabs(x_.theta_ll_dot) < 0.1f &&
             fabs(x_.theta_lr_dot) < 0.1f)) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          RotateLegReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      RotateLegReset();
    }

  } else if (startup_state_ == StartupState::PITCH_OVERTURNED_BACK_TURN_BODY) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // BACK: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++turnover_tick_;
        }
        if (IfRotateNeededWhenPitchBack() &&
            rotate_tick_ < rotate_tick_limit_) {
          TurnOverReset();
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
        } else if (turnover_tick_ >= largest_torque_tick_ &&
                   race_mode_ == RaceMode::ON) {
          largest_torque_flag_ = true;  // dangerous
          turnover_tick_ = largest_torque_tick_;
        } else if (turnover_tick_ >= larger_torque_tick_) {
          larger_torque_flag_ = true;
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          TurnOverReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      TurnOverReset();
    }
  } else if (startup_state_ ==
             StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++rotate_tick_;
        }
        if (rotate_tick_ >= rotate_tick_limit_ ||
            (!IfRotateNeededWhenPitchBackRightOnGround() &&
             fabs(x_.theta_lr_dot) < 0.1f)) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          RotateLegReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          RotateLegReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      RotateLegReset();
    }

  } else if (startup_state_ ==
             StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll >
                 recover_criticality_.roll_angle) {  // condition is different
        // BACK and RIGHT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++turnover_tick_;
        }
        if (IfRotateNeededWhenPitchBackRightOnGround() &&
            rotate_tick_ < rotate_tick_limit_) {
          TurnOverReset();
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
        } else if (turnover_tick_ >= largest_torque_tick_ &&
                   race_mode_ == RaceMode::ON) {
          largest_torque_flag_ = true;  // dangerous
          turnover_tick_ = largest_torque_tick_;
        } else if (turnover_tick_ >= larger_torque_tick_) {
          larger_torque_flag_ = true;
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          TurnOverReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          TurnOverReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      TurnOverReset();
    }
  } else if (startup_state_ ==
             StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++rotate_tick_;
        }
        if (rotate_tick_ >= rotate_tick_limit_ ||
            (!IfRotateNeededWhenPitchBackLeftOnGround() &&
             fabs(x_.theta_ll_dot) < 0.1f)) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          RotateLegReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          RotateLegReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      RotateLegReset();
    }

  } else if (startup_state_ ==
             StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll <
          -recover_criticality_.roll_angle) {  // condition is different
        // BACK and LEFT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++turnover_tick_;
        }
        if (IfRotateNeededWhenPitchBackLeftOnGround() &&
            rotate_tick_ < rotate_tick_limit_) {
          TurnOverReset();
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
        } else if (turnover_tick_ >= largest_torque_tick_ &&
                   race_mode_ == RaceMode::ON) {
          largest_torque_flag_ = true;  // dangerous
          turnover_tick_ = largest_torque_tick_;
        } else if (turnover_tick_ >= larger_torque_tick_) {
          larger_torque_flag_ = true;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT:
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          TurnOverReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          TurnOverReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      TurnOverReset();
    }
  } else if (startup_state_ ==
             StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          RotateLegReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // FRONT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++rotate_tick_;
        }
        if (rotate_tick_ >= rotate_tick_limit_ ||
            (!IfRotateNeededWhenPitchFront() && fabs(x_.theta_ll_dot) < 0.1f &&
             fabs(x_.theta_lr_dot) < 0.1f)) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      RotateLegReset();
    }

  } else if (startup_state_ == StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          TurnOverReset();
        };
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // FRONT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++turnover_tick_;
        }
        if (IfRotateNeededWhenPitchFront() &&
            rotate_tick_ < rotate_tick_limit_) {
          TurnOverReset();
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
        } else if (turnover_tick_ >= largest_torque_tick_ &&
                   race_mode_ == RaceMode::ON) {
          largest_torque_flag_ = true;  // dangerous
          turnover_tick_ = largest_torque_tick_;
        } else if (turnover_tick_ >= larger_torque_tick_) {
          larger_torque_flag_ = true;
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      TurnOverReset();
    }
  } else if (startup_state_ ==
             StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          RotateLegReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++rotate_tick_;
        }
        if (rotate_tick_ >= rotate_tick_limit_ ||
            (!IfRotateNeededWhenPitchFrontRightOnGround() &&
             fabs(x_.theta_lr_dot) < 0.1f)) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          RotateLegReset();
        }
      }
    }
  } else if (startup_state_ ==
             StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          TurnOverReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT
        if (IfRotateNeededWhenPitchFrontLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll >
                 recover_criticality_.roll_angle) {  // condition is different
        // FRONT and RIGHT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++turnover_tick_;
        }
        if (IfRotateNeededWhenPitchFrontRightOnGround() &&
            rotate_tick_ < rotate_tick_limit_) {
          TurnOverReset();
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
        } else if (turnover_tick_ >= largest_torque_tick_ &&
                   race_mode_ == RaceMode::ON) {
          largest_torque_flag_ = true;  // dangerous
          turnover_tick_ = largest_torque_tick_;
        } else if (turnover_tick_ >= larger_torque_tick_) {
          larger_torque_flag_ = true;
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          TurnOverReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      TurnOverReset();
    }

  } else if (startup_state_ ==
             StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          RotateLegReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // FRONT and LEFT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++rotate_tick_;
        }
        if (rotate_tick_ >= rotate_tick_limit_ ||
            (!IfRotateNeededWhenPitchFrontLeftOnGround() &&
             fabs(x_.theta_ll_dot) < 0.1f)) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          RotateLegReset();
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          RotateLegReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          RotateLegReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      RotateLegReset();
    }

  } else if (startup_state_ ==
             StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY) {
    if (absolute_pose_.pitch > turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll < -turn_over_criticality_.roll_angle) {
        // BACK and LEFT
        if (IfRotateNeededWhenPitchBackLeftOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // BACK and RIGHT
        if (IfRotateNeededWhenPitchBackRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // BACK
        if (IfRotateNeededWhenPitchBack()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_BACK_TURN_BODY;
          TurnOverReset();
        }
      }
    } else if (absolute_pose_.pitch < -turn_over_criticality_.pitch_angle) {
      if (absolute_pose_.roll <
          -recover_criticality_.roll_angle) {  // condition is different
        // FRONT and LEFT: current state
        if (work_mode_ == WorkMode::WORKING) {
          ++turnover_tick_;
        }
        if (IfRotateNeededWhenPitchFrontLeftOnGround() &&
            rotate_tick_ < rotate_tick_limit_) {
          TurnOverReset();
          startup_state_ =
              StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG;
        } else if (turnover_tick_ >= largest_torque_tick_ &&
                   race_mode_ == RaceMode::ON) {
          largest_torque_flag_ = true;  // dangerous
          turnover_tick_ = largest_torque_tick_;
        } else if (turnover_tick_ >= larger_torque_tick_) {
          larger_torque_flag_ = true;
        }
      } else if (absolute_pose_.roll > turn_over_criticality_.roll_angle) {
        // FRONT and RIGHT
        if (IfRotateNeededWhenPitchFrontRightOnGround()) {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ =
              StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
          TurnOverReset();
        }
      } else {
        // FRONT
        if (IfRotateNeededWhenPitchFront()) {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_ROTATE_LEG;
          TurnOverReset();
        } else {
          startup_state_ = StartupState::PITCH_OVERTURNED_FRONT_TURN_BODY;
          TurnOverReset();
        }
      }
    } else {
      startup_state_ = StartupState::PITCH_RECOVERED;
      TurnOverReset();
    }
  } else if (startup_state_ == StartupState::PITCH_RECOVERED) {
    ++pitch_recovered_tick_;
    if (fabs(x_.theta_b_dot) < 0.1 || pitch_recovered_tick_ > 1000) {
      startup_state_ = StartupState::ROTATE;
      pitch_recovered_tick_ = 0;
    }
  } else {
    startup_state_ = StartupState::STARTUP_FINISHED;
  }
}

bool WheelLeggedChassis::IsLegPossiblyInterfereWithGimbal() const {
  return x_.theta_ll > math::deg2rad(120) ||
         x_.theta_ll < math::deg2rad(-100) ||
         x_.theta_lr > math::deg2rad(120) ||
         x_.theta_lr < math::deg2rad(-100);  // TODO: measure accurate para
}

bool WheelLeggedChassis::IsWideRangeStartupState() const {
  return startup_state_ != StartupState::PITCH_RECOVERED &&
         startup_state_ != StartupState::ROTATE &&
         startup_state_ != StartupState::ADJUST_LEG_ANGLE &&
         startup_state_ != StartupState::ADJUST_LEG_ANGLE_ROTATE &&
         startup_state_ != StartupState::STARTUP_FINISHED;
}

bool WheelLeggedChassis::IsChassisForceFrontState() const {
  return chassis_mode_ == ChassisMode::STEP_READY_200 ||
         chassis_mode_ == ChassisMode::STEP_50 ||
         chassis_mode_ == ChassisMode::JUMP_READY ||
         fly_mode_ == FlyMode::ON;
}

bool WheelLeggedChassis::IsChassisForceBackState() const {
  return false;
}

// Unused
bool WheelLeggedChassis::IsLeftLegInterfereState() const {
  return startup_state_ ==
             StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG ||
         startup_state_ ==
             StartupState::PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY ||
         startup_state_ ==
             StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG ||
         startup_state_ ==
             StartupState::PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY;
}
// Unused
bool WheelLeggedChassis::IsRightLegInterfereState() const {
  return startup_state_ ==
             StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG ||
         startup_state_ ==
             StartupState::PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY ||
         startup_state_ ==
             StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG ||
         startup_state_ ==
             StartupState::PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY;
}

bool WheelLeggedChassis::IfRotateNeededWhenPitchBack() const {
  return (theta_ll_abs_ > math::deg2rad(-1.f) ||
          theta_ll_abs_ < math::deg2rad(rotate_leg_criticality_.pitch_back)) &&
         (theta_lr_abs_ > math::deg2rad(-1.f) ||
          theta_lr_abs_ < math::deg2rad(rotate_leg_criticality_.pitch_back));
}

bool WheelLeggedChassis::IfRotateNeededWhenPitchBackLeftOnGround() const {
  return (theta_ll_abs_ > math::deg2rad(-1.f) ||
          theta_ll_abs_ <
              math::deg2rad(rotate_leg_criticality_.pitch_back_left_on_ground));
}

bool WheelLeggedChassis::IfRotateNeededWhenPitchBackRightOnGround() const {
  return (
      theta_lr_abs_ > math::deg2rad(-1.f) ||
      theta_lr_abs_ <
          math::deg2rad(rotate_leg_criticality_.pitch_back_right_on_ground));
}

bool WheelLeggedChassis::IfRotateNeededWhenPitchFront() const {
  return (theta_ll_abs_ < math::deg2rad(1.f) ||
          theta_ll_abs_ > math::deg2rad(rotate_leg_criticality_.pitch_front)) &&
         (theta_lr_abs_ < math::deg2rad(1.f) ||
          theta_lr_abs_ > math::deg2rad(rotate_leg_criticality_.pitch_front));
}

bool WheelLeggedChassis::IfRotateNeededWhenPitchFrontLeftOnGround() const {
  return (
      theta_ll_abs_ >
          math::deg2rad(rotate_leg_criticality_.pitch_front_left_on_ground) ||
      theta_ll_abs_ < math::deg2rad(1.f));
}

bool WheelLeggedChassis::IfRotateNeededWhenPitchFrontRightOnGround() const {
  return (
      theta_lr_abs_ >
          math::deg2rad(rotate_leg_criticality_.pitch_front_right_on_ground) ||
      theta_lr_abs_ < math::deg2rad(1.f));
}

void WheelLeggedChassis::TurnOverReset() {
  RotateLegReset();
  turnover_tick_ = 0;
  larger_torque_flag_ = false;
  largest_torque_flag_ = false;
}

void WheelLeggedChassis::RotateLegReset() {
  rotate_tick_ = 0;
}

float WheelLeggedChassis::SpringEquivalentForce(const float l) const {
  float spring_force = 0.f;
  if (spring_type_ == SpringType::MPA9) {
    spring_force =
        4887.8f * powf(l, 3) - 4723.95f * powf(l, 2) + 1571.45f * l - 125.48f;
  } else if (spring_type_ == SpringType::MPA12) {
    spring_force =
        -674.f * powf(l, 3) - 32.5f * powf(l, 2) + 306.f * l + 15.615f;
  } else if (spring_type_ == SpringType::MPA15) {
    spring_force =
        2094.45f * powf(l, 3) - 3091.28f * powf(l, 2) + 1408.375f * l - 80.91f;
  } else if (spring_type_ == SpringType::MPA15_GOLD) {
    spring_force = 2094.45f * powf(l, 3) - 3091.28f * powf(l, 2) +
                   1408.375f * l - 65.91f - 1000 * powf((l - 0.4f), 3);
  } else if (spring_type_ == SpringType::MPA15_NEW_LEG){
    spring_force = - 3164.8632f * powf(l, 3) + 2324.0738f * powf(l, 2) - 1008.2419f * l + 307.7776f;
  }
  return spring_force;
}

float WheelLeggedChassis::WheelTorqueEquivalentForce(float wheel_torque,
                                                     float phi_2) {
  return wheel_torque * cosf(phi_2) /
         (sinf(phi_2) * Phi2ToLegLength(phi_2));
}

void WheelLeggedChassis::CalculateKinematicLimit() {
  KinematicLimits limit{0, 0, 0};
  power_control_.KinematicLimit(limit);

  if (displacement_mode_ == Displacement::NO_CONTROL) {
    if (power_control_.cap_voltage_low) {
      limit.velocity_max = kLimit_.velocity_max_economy;
      limit.acceleration_max = kLimit_.acceleration_max_economy;
    } else {
      limit.velocity_max = kLimit_.velocity_max_normal;
      limit.acceleration_max = kLimit_.acceleration_max_normal;
    }
  } else {
    limit.velocity_max =
        math::limitMax(limit.velocity_max, kLimit_.velocity_max_displacement);
    limit.acceleration_max = kLimit_.acceleration_max_displacement;
  }

  limit.yaw_velocity_max =
      math::limitMax(limit.yaw_velocity_max,
                     15.f * (1 - math::limitMax(fabs(x_.s_dot) / 2.f, 1.f)));

  if (slope_mode_ == SlopeMode::ON) {
    limit.velocity_max = kLimit_.velocity_max_slope;
    limit.acceleration_max =
        math::limitMax(limit.acceleration_max, kLimit_.acceleration_max_slope);
  }

  if (chassis_mode_ == ChassisMode::JUMP_READY) {
    if (jump_target_ == JumpTarget::STEP300) {
      limit.velocity_max = kLimit_.velocity_max_jump_step300;
      limit.acceleration_max = kLimit_.acceleration_max_jump_step300;
    } else if (jump_target_ == JumpTarget::STEP200) {
      limit.velocity_max = kLimit_.velocity_max_jump_step200;
      limit.acceleration_max = kLimit_.acceleration_max_jump_step200;
      // 相对台阶的角度越大，速度越大
      limit.velocity_max = math::limit(
          kLimit_.velocity_max_step +
              5.f * (fabs(tof_data_.tof_kalman_filter_data.differ_dis)),
          x_.s_dot, kLimit_.velocity_max_jump_step200);
      limit.acceleration_max = kLimit_.acceleration_max_jump_step200;
    } else if (jump_target_ == JumpTarget::DOUBLE_STEP) {
      limit.velocity_max = kLimit_.velocity_max_double_step;
      limit.acceleration_max = kLimit_.acceleration_max_double_step;
    } else if (jump_target_ == JumpTarget::SLOPE) {
      limit.velocity_max = kLimit_.velocity_max_jump_slope;
      limit.acceleration_max = kLimit_.acceleration_max_jump_slope;
    } else if (jump_target_ == JumpTarget::JUMP_STAIR) {
      limit.velocity_max = kLimit_.velocity_max_jump_stair;
      limit.acceleration_max = kLimit_.acceleration_max_jump_stair;
    }
  } else if (chassis_mode_ == ChassisMode::STEP_50) {
    limit.velocity_max = kLimit_.velocity_max_50mm;
    limit.acceleration_max = kLimit_.acceleration_max_50mm;
  }

  if (l_.height > 0.3f && chassis_mode_ == ChassisMode::NORMAL) {
    limit.velocity_max = math::limitMax(limit.velocity_max, 1.f);
  }

  kinematic_limit_.velocity_max = limit.velocity_max;
  kinematic_limit_.yaw_velocity_max = limit.yaw_velocity_max;
  kinematic_limit_.acceleration_max = limit.acceleration_max;
}

void WheelLeggedChassis::StopController() {
  if (stop_state_ == StopState::SQUAT) {
    // 蹲低
    SupportForce(SupportForceMode::NORMAL);
    u_.T_hl = u_.T_hr = 0;
  } else if (stop_state_ == StopState::ROTATE) {
    // 把腿转到身后
    constexpr float rotate_speed = -4.f;  // rad/s
    SupportForce(SupportForceMode::STARTUP);
    u_.T_hl = x_.theta_ll < -0.25 * PI ? 0 : RotateLeftLeg(rotate_speed);
    u_.T_hr = x_.theta_lr < -0.25 * PI ? 0 : RotateRightLeg(rotate_speed);
  } else if (stop_state_ == StopState::EXTEND) {
    // 慢慢伸腿
    SupportForce(SupportForceMode::STARTUP);
    u_.T_hl = u_.T_hr = 0;
  } else if (stop_state_ == StopState::FINISHED) {
    // 停止
    u_.T_hl = u_.T_hr = 0;
    F_v_l_ = F_v_r_ = 0;
    motor_torque_.hip_left = 0;
    motor_torque_.hip_right = 0;
    motor_torque_.knee_left = 0;
    motor_torque_.knee_right = 0;
  }
  VirtualModelControl();
  motor_torque_.wheel_left = 0;
  motor_torque_.wheel_right = 0;
}

void WheelLeggedChassis::StopFSM() {
  if (stop_time_count_ >= kStopTime || IsWideRangeStartupState()) {
    // 停止
    // TODO: 测试各种不希望进入缓停的状态
    stop_state_ = StopState::FINISHED;
  }

  if (stop_state_ == StopState::SQUAT) {
    stop_time_count_++;
    if (l_.height < 0.13f) {
      stop_state_ = StopState::ROTATE;
    }
  } else if (stop_state_ == StopState::ROTATE) {
    stop_time_count_++;
    if (x_.theta_ll < -0.2 * PI && x_.theta_lr < -0.2 * PI) {
      stop_state_ = StopState::EXTEND;
      extend_start_tick_ = stop_time_count_;
      extend_start_leg_length_ = (l_.l_l + l_.l_r) / 2.f;
    }
  } else if (stop_state_ == StopState::EXTEND) {
    stop_time_count_++;
    if ((l_.l_l + l_.l_r) / 2.f > 0.395f) {
      stop_state_ = StopState::FINISHED;
    }
  } else if (stop_state_ == StopState::FINISHED) {
    if (stop_time_count_ < kStopTime) {
      stop_time_count_++;
    }
  }
    if (last_work_mode_ == WorkMode::WORKING) {
      stop_state_ = StopState::SQUAT;
      stop_time_count_ = 0;
    }
}

void WheelLeggedChassis::CrawlController() {
  // 轮速度 spid 控制
  float follow_speed = (x_d_.phi - x_.phi) * 1.f;  // ppid
  u_.T_wl = crawl_wheel_left_controller_.calc(
      (-x_d_.s_dot + follow_speed + x_d_.phi_dot * p_.R_l) / p_.R_w,
      math::dps2radps(wheel_l_->realSpeed()));
  u_.T_wr = crawl_wheel_right_controller_.calc(
      (-x_d_.s_dot - follow_speed - x_d_.phi_dot * p_.R_l) / p_.R_w,
      math::dps2radps(wheel_r_->realSpeed()));

  power_control_.WheelTorqueLimitPid(*this);

  motor_torque_.wheel_left = u_.T_wl;
  motor_torque_.wheel_right = u_.T_wr;
  // 腿摆角 kp 控制腿和机体夹角，不是世界坐标系下的夹角
  float theta_d = math::deg2rad(10.f);
  u_.T_hl = crawl_hip_left_controller_.calc(
                theta_d,
                math::radNormalizePI(x_.theta_ll - x_.theta_b)) +
            (u_.T_wl / p_.R_w * cosf(x_.theta_ll) * l_.l_l);

  u_.T_hr = crawl_hip_right_controller_.calc(
                theta_d,
                math::radNormalizePI(x_.theta_lr - x_.theta_b)) +
            (u_.T_wr / p_.R_w * cosf(x_.theta_lr) * l_.l_r);
}
void WheelLeggedChassis::TofData::handle(float s_dot, float phi_dot,
                                         TOFComm* tof_comm, float height,
                                         float theta_b,
                                         JumpTarget jump_target_) {
  // TOF 实测约 30Hz，本函数运行在 1kHz。无新数据时只做"预测步"(用 s_dot 推算
  // distance)，CAN ISR 置位 has_new_data_ 后再做一次"修正步"。
  bool new_measurement = tof_comm->has_new_data_;
  if (new_measurement) {
    tof_comm->has_new_data_ = false;
  }

  if (new_measurement) {
    uint16_t raw_dis_left = tof_comm->rx_msg_.tof_distance_left,
        raw_dis_right = tof_comm->rx_msg_.tof_distance_right;

    // left and right distance (raw measurements, only refresh on new frame)
    left_dis = raw_dis_left * 0.001f + tof_offset + left_offset;
    right_dis = raw_dis_right * 0.001f + tof_offset + right_offset;
    if (left_dis > tof_error_distance || left_dis < tof_error_distance_min ||
        raw_dis_left == 0) {
      tof_left_working_flag = false;
    } else {
      tof_left_working_flag = true;
    }
    if (right_dis > tof_error_distance || right_dis < tof_error_distance_min ||
        raw_dis_right == 0) {
      tof_right_working_flag = false;
    } else {
      tof_right_working_flag = true;
    }
    if (fabs(right_dis-left_dis) > tof_max_difference) {
      tof_left_working_flag = false;
      tof_right_working_flag = false;
    }
    bool need_reset = false;
    left_data_available_flag = IsTofAvailable(
        left_reject_count, left_dis, tof_left_working_flag, need_reset);
    right_data_available_flag = IsTofAvailable(
        right_reject_count, right_dis, tof_right_working_flag, need_reset);
    if (need_reset) {
      reset_flag = true;
    }
    if (!left_data_available_flag && right_data_available_flag) {
      left_dis = right_dis;
    } else if (left_data_available_flag && !right_data_available_flag) {
      right_dis = left_dis;
    }
    data_available_flag = left_data_available_flag || right_data_available_flag;

    // error distance
    error_dis = left_dis - right_dis;
    // angle —— 两帧 TOF 间隔约 33ms，按此估算最大允许变化量
    float max_angle_change =
        (math::radps2dps(fabs(phi_dot)) + 3.f) * 0.033f * tolerate_k;
    angle = math::limit(
        math::limit(math::rad2deg(atanf(error_dis / tof_spacing)), -45.f, 45.f),
        angle - max_angle_change, angle + max_angle_change);
  }

  // 离线kalman filter，预测步无条件运行
  // 修正步仅在 data_available 成立且有tof新数据时运行。
  bool correction = data_available_flag && new_measurement;
  if (data_available_flag) {
    r_data_.r_calc(tof_kalman_filter_data.center_dis_, theta_b, height,
                   jump_target_);
  }
  tof_kalman_filter_data.kalman_handle(left_dis, right_dis, s_dot, correction);
  // center distance
  center_dis = tof_kalman_filter_data.center_dis_;
  closet_dis = center_dis - 0.5f * tof_kalman_filter_data.differ_dis;
}

bool WheelLeggedChassis::TofData::IsTofAvailable(uint8_t& reject_count,
                                                 float new_dis,
                                                 bool working_flag,
                                                 bool& need_reset) {
  const uint8_t max_abandon_num = 15;
  if (!working_flag) {
    return false;
  }
  const bool is_aligned =
      fabs(new_dis - center_dis) < 0.2f + reject_count * 0.01f;
  if (is_aligned) {
    reject_count = 0;
    return true;
  }
  if (reject_count < max_abandon_num) {
    reject_count++;
  }
  if (left_reject_count >= max_abandon_num && right_reject_count >= max_abandon_num) {
    need_reset = true;
  }
  return false;
}

bool WheelLeggedChassis::TofData::IsResetFrameValid(uint16_t raw_left,
                                                    uint16_t raw_right) const {
  if (raw_left == 0 || raw_right == 0) {
    return false;
  }
  float l = raw_left * 0.001f + tof_offset + left_offset;
  float r = raw_right * 0.001f + tof_offset + right_offset;
  if (fabs(l - r) > tof_max_difference) {
    return false;
  }
  if (l > tof_error_distance || r > tof_error_distance) {
    return false;
  }
  if (l < tof_error_distance_min || r < tof_error_distance_min) {
    return false;
  }
  return true;
}

void WheelLeggedChassis::TofData::reset(TOFComm* tof_comm) {
  const uint16_t raw_dis_left = tof_comm->rx_msg_.tof_distance_left,
                 raw_dis_right = tof_comm->rx_msg_.tof_distance_right;

  if (!IsResetFrameValid(raw_dis_left, raw_dis_right)) {
    reset_flag = true;
    return;
  }
  reset_flag = false;

  // reset left and right distance
  left_dis = raw_dis_left * 0.001f + tof_offset + left_offset;
  right_dis = raw_dis_right * 0.001f + tof_offset + right_offset;

  left_dis = left_dis < tof_distance_maximum + tof_offset + left_offset ? left_dis : tof_distance_maximum + tof_offset + left_offset;
  right_dis = right_dis < tof_distance_maximum + tof_offset + right_offset ? right_dis : tof_distance_maximum + tof_offset + right_offset;
  // reset error distance
  error_dis = fabs(left_dis - right_dis);
  // reset angle
  angle =
      math::limit(math::rad2deg(atanf(error_dis / tof_spacing)), -45.f, 45.f);
  // reset center distance
  tof_kalman_filter_data.left_dis_ = left_dis;
  tof_kalman_filter_data.right_dis_ = right_dis;
  tof_kalman_filter_data.differ_dis = error_dis;
  tof_kalman_filter_data.center_dis_ = (left_dis + right_dis) / 2.f;
  left_reject_count = 0;
  right_reject_count = 0;
  center_dis = (left_dis + right_dis) / 2.f;
  closet_dis = center_dis - 0.5f * error_dis;
}

void WheelLeggedChassis::TofData::TofKalmanFilterData::kalman_handle(
    float left_dis, float right_dis, float s_dot, bool correction) {
  left_dis_ -= 0.001f * s_dot;
  right_dis_ -= 0.001f * s_dot;
  if (correction) {
    left_dis_ = left_dis_ + meas_weight * (left_dis - left_dis_);
    right_dis_ = right_dis_ + meas_weight * (right_dis - right_dis_);
  }

  differ_dis = fabs(left_dis_ - right_dis_);
  center_dis_ = (left_dis_ + right_dis_) / 2.f;
}

void WheelLeggedChassis::TofData::RData::r_calc(float dis, float theta_b,
                                                float height,
                                                JumpTarget jump_target_) {
  if (dis == 0.f) {
    dis = 4.f;
  }
  float ideal_height;
  if (jump_target_ == JumpTarget::SLOPE) {
    ideal_height = 1.2 * 0.35f / 2.f;
    theta_range = 1.2 * 0.35f / dis;
  } else {
    // STEP300 || STEP200
    ideal_height = 0.2f / 2;
    theta_range = 1.5 * 0.2f / dis;
  }
  theta_0 = (ideal_height - (height + height_bias + theta_b * length)) / dis;
  float delta_theta = theta_b + theta_tof - theta_0;
  r_inst = math::limitMax(
      Gain * powf(delta_theta / theta_range, 2) + 10000.f, 20000.f);
  r = 0.9f * r + 0.1f * r_inst;
}

void WheelLeggedChassis::PowerControl::Init() {
  referee_power_limit = 45;
  referee_buffer = 40;
  cap_voltage = 20000;

  power_estimation.wheel_l = 0;
  power_estimation.wheel_r = 0;
  power_estimation.chassis = 0;
  power_estimation.chassis_power_filter.reset();

  extra_power_limit = 0;
  total_power_limit = 0;

  velocity_max_filter.reset(2.7f);
  yaw_velocity_max_filter.reset(5 * PI);
}

void WheelLeggedChassis::PowerControl::Observe(
    const WheelLeggedChassis& chassis) {
  RefereeComm* referee = chassis.referee_comm_;
  CapComm* cap = chassis.cap_comm_;

  // 超电电压
  if (cap->connect_.check()) {
    cap_voltage = cap->cap_voltage_ * 1000;
  } else {
    cap_voltage = 20000;  // 将超电能量闭环功率置零
  }

  if (cap_voltage < 16000) {
    cap_voltage_low = true;
  } else if (cap_voltage > 19000) {
    cap_voltage_low = false;
  }

  // 裁判系统
  if (referee->connect_.check()) {
    if (referee->robot_status_.chassis_power_limit >= 2000) {
      // -1(65535): infinite power (unlimited)
      referee_power_limit = 200;
    } else {
      referee_power_limit = referee->robot_status_.chassis_power_limit;
    }
    referee_buffer = referee->power_heat_data_.buffer_energy;
    power_overflow = referee_buffer == 0;  // 超功率

    if (referee_buffer < buffer_energy_min || cap_voltage < 15500) {
      two_wheels_mode = true;
    } else if (cap_voltage > 17500) {
      two_wheels_mode = false;
    }
  } else {
    referee_power_limit = 60;
    referee_buffer = 10;
  }

  if (chassis.chassis_mode_ != ChassisMode::NORMAL ||
      chassis.slope_mode_ == SlopeMode::ON) {
    two_wheels_mode = false;
  }
}

// 超电电压闭环 + 缓冲能量闭环
float WheelLeggedChassis::PowerControl::ExtraPower(
    const float max, const uint16_t cap_voltage,
    const uint16_t referee_power_limit, const uint16_t referee_buffer) {
  return math::limit((cap_voltage * 1e-3f - 20) * 25.0f, 0, max) +
         math::limit((cap_voltage * 1e-3f - 14) * 6.0f, -12, 0) +
         math::limit((referee_buffer - buffer_energy_target) * 5.0f,
                     -referee_power_limit + 20, 5);
}

float WheelLeggedChassis::PowerControl::MotorPowerEstimate(
    const Motor::Type_e type, const float torque, const float omega) const {
  // 力矩: N*m
  // 角速度: rad/s
  if (type == Motor::M3508) {
    // 3508电机屁股 不带减速箱 注意ratio
    // mechanical_work + current_heat + frictional_work
    return power_model.m3508.k_T_omega * torque * omega +
           power_model.m3508.k_T2 * torque * torque +
           power_model.m3508.k_abs_omega * fabs(omega);
  }
  return 0;
}

float WheelLeggedChassis::PowerControl::ChassisPowerEstimate(
    const float torque_l, const float omega_l, const float torque_r,
    const float omega_r) {
  power_estimation.wheel_l =
      MotorPowerEstimate(Motor::Type_e::M3508, torque_l, omega_l) +
      static_power * 0.5f;
  power_estimation.wheel_r =
      MotorPowerEstimate(Motor::Type_e::M3508, torque_r, omega_r) +
      static_power * 0.5f;
  power_estimation.chassis =
      power_estimation.wheel_l + power_estimation.wheel_r;
  power_estimation.chassis =
      power_estimation.chassis_power_filter.update(power_estimation.chassis);
  return power_estimation.chassis;
}

void WheelLeggedChassis::PowerControl::KinematicLimit(KinematicLimits& limit) {
  extra_power_limit = 150;
  total_power_limit =
      referee_power_limit + ExtraPower(extra_power_limit, cap_voltage,
                                       referee_power_limit, referee_buffer);
  total_power_limit = math::limitMin(total_power_limit, 0);

  if (two_wheels_mode) {
    total_power_limit = math::limitMax(total_power_limit, 30);
  }

  if (custom_power_limit != 0) {
    total_power_limit = math::limitMin(custom_power_limit, 0);
  }

  // 计算最大速度 暂时不用 觉得手感不好
  float velocity_max = power2limit.k_v * sqrtf(total_power_limit);
  velocity_max = velocity_max_filter.update(velocity_max);
  if (two_wheels_mode) {
    limit.velocity_max = math::limitMax(limit.velocity_max, 1.5f);
  }

  float yaw_velocity_max =
      power2limit.k_omega *
      sqrtf(math::limitMin(total_power_limit - static_power, 0));
  yaw_velocity_max = yaw_velocity_max_filter.update(yaw_velocity_max);

  limit.velocity_max = velocity_max;
  limit.yaw_velocity_max = yaw_velocity_max;
}

void WheelLeggedChassis::PowerControl::WheelTorqueLimitLqr(
    WheelLeggedChassis& chassis, Matrix_f32<4, 10>& K,
    Matrix_f32<10, 1>& x_delta) {
  // 估算底盘功率 (3508电机屁股)
  torque_l = chassis.u_.T_wl / chassis.wheel_l_->ratio_;
  torque_r = chassis.u_.T_wr / chassis.wheel_r_->ratio_;
  omega_l = math::dps2radps(chassis.wheel_l_->control_data_.fdb_speed *
                            chassis.wheel_l_->ratio_);
  omega_r = math::dps2radps(chassis.wheel_r_->control_data_.fdb_speed *
                            chassis.wheel_r_->ratio_);
  ChassisPowerEstimate(torque_l, omega_l, torque_r, omega_r);
  // if (power_estimation.chassis < total_power_limit) {
  //   return;
  // }

  // // 限制输出力矩
  // static Matrix_f32<10, 1> restricted_x_delta;
  // static Matrix_f32<4, 1> restricted_u;
  // restricted_x_delta = x_delta;
  // // 二分约束x_delta
  // float left = 0.f, right = 1.f, k = 0.5f;  // 最后x_delta = k * x_delta
  // for (uint8_t i = 0; i < 5; i++) {
  //   // 计算削弱的x_delta前四项
  //   k = (left + right) * 0.5f;
  //   // restricted_x_delta.at(0, 0) = k * x_delta.at(0, 0);
  //   // restricted_x_delta.at(1, 0) = k * x_delta.at(1, 0);
  //   // restricted_x_delta.at(2, 0) = k * x_delta.at(2, 0);
  //   restricted_x_delta.at(3, 0) = k * x_delta.at(3, 0);
  //   // 计算当前输出(过减速箱)的力矩
  //   restricted_u = K * restricted_x_delta;
  //   restricted_torque_l = restricted_u.at(0, 0);
  //   restricted_torque_r = restricted_u.at(1, 0);
  //   // 计算当前功率
  //   restricted_power =
  //       MotorPowerEstimate(Motor::Type_e::M3508,
  //                          restricted_torque_l / chassis.wheel_l_->ratio_,
  //                          omega_l) +
  //       MotorPowerEstimate(Motor::Type_e::M3508,
  //                          restricted_torque_r / chassis.wheel_r_->ratio_,
  //                          omega_r) +
  //       static_power;
  //   // 判断是否超过功率限制 更新left or right
  //   if (restricted_power > total_power_limit) {
  //     right = k;  // 如果超过功率限制，缩小k
  //   } else {
  //     left = k;  // 如果没有超过功率限制，扩大k
  //   }
  // }
  // restricted_rate = k;
  // // Save the result
  // chassis.u_.T_wl = restricted_u.at(0);
  // chassis.u_.T_wr = restricted_u.at(1);
  // chassis.u_.T_hl = restricted_u.at(2);
  // chassis.u_.T_hr = restricted_u.at(3);
  // chassis.WheelTorqueCompensation();
}

void WheelLeggedChassis::PowerControl::WheelTorqueLimitPid(
    WheelLeggedChassis& chassis) {
  // 估算底盘功率 (3508电机屁股)
  torque_l = chassis.u_.T_wl / chassis.wheel_l_->ratio_;
  torque_r = chassis.u_.T_wr / chassis.wheel_r_->ratio_;
  omega_l = math::dps2radps(chassis.wheel_l_->control_data_.fdb_speed *
                            chassis.wheel_l_->ratio_);
  omega_r = math::dps2radps(chassis.wheel_r_->control_data_.fdb_speed *
                            chassis.wheel_r_->ratio_);
  ChassisPowerEstimate(torque_l, omega_l, torque_r, omega_r);
  if (power_estimation.chassis < total_power_limit) {
    return;
  }

  // 缓冲能量15J以下，放弃平衡 当作两轮车开
  float restricted_powers[2] = {
      power_estimation.wheel_l / power_estimation.chassis * total_power_limit,
      power_estimation.wheel_r / power_estimation.chassis *
          total_power_limit};            // (3508电机屁股)的限制后功率 比例分配
  float omegas[2] = {omega_l, omega_r};  // (3508电机屁股)的角速度
  float torques[2] = {torque_l, torque_r};  // (3508电机屁股)的目标力矩
  float restricted_torques[2] = {0, 0};     // (3508电机屁股)限制后的力矩

  for (uint8_t i = 0; i < 2; i++) {
    // 计算(3508电机屁股)限制后的力矩
    float A = power_model.m3508.k_T2;
    float B = omegas[i];
    float C = power_model.m3508.k_abs_omega * omegas[i] + static_power * 0.5f -
              restricted_powers[i];
    float delta = powf(B, 2) - 4 * A * C;

    if (delta < 1e-4f) {
      // 重根/虚根
      restricted_torques[i] = -B / (2 * A);
    } else {
      // 实根 选择方向一致的
      restricted_torques[i] = (torques[i] > 0) ? (-B + sqrtf(delta)) / (2 * A)
                                               : (-B - sqrtf(delta)) / (2 * A);
    }
  }
  restricted_torque_l = restricted_torques[0] * chassis.wheel_l_->ratio_;
  restricted_torque_r = restricted_torques[1] * chassis.wheel_r_->ratio_;

  chassis.u_.T_wl = restricted_torque_l;
  chassis.u_.T_wr = restricted_torque_r;
}

// M3508电机屁股力矩输出
inline float WheelLeggedChassis::PowerControl::C620Intensity2Torque(
    const float intensity) {
  // intensity / 16384.f * 20.f * 0.3f / 19.2f;
  return intensity * 1.907e-5f;
}
