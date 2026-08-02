/**
 ******************************************************************************
 * @file    gimbal.cpp/h
 * @brief   Gimbal control. 云台控制
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/gimbal.h"
#include <cmath>
#include "app/_robot_switch.h"
#include "app/imu_monitor.h"
#include "base/common/math.h"

// Encoder value of zero point. 零点编码器值
#if ROBOT_NATIONAL_SILVER
const float yaw_zero_ecd = 260.46f - 0.f;
const float pitch_zero_ecd = 238.271484f - 25.0f;
#elif ROBOT_NATIONAL_BLACK
const float yaw_zero_ecd = 299.53125f;
const float pitch_zero_ecd = 266.48f - 25.f;
#elif ROBOT_LEAGUE_HERO
const float yaw_zero_ecd = -96.1962891f;
#elif ROBOT_NATIONAL_GOLD
const float yaw_zero_ecd = 166.437f;
const float pitch_zero_ecd = 212.299805f - 24.f;
#endif

// Speed limit for initialization(dps). 云台初始化限速(dps)
const float gimbal_init_speed_max = 180;
const float gimbal_speed_max = 1800;
// Gimbal init finish threshold. 云台初始化完成角度阈值
const float gimbal_init_angle_thres = 10;
// Gimbal block condition. 云台堵转判据
const float gimbal_block_intensity = 29000;  // GM6020
const float gimbal_block_speed_thres = 9;    // dps

// Gimbal angle limit 云台角度限位
// const float yaw_min = -60;
// const float yaw_max = 60;
const float pitch_min = -32.5f;
const float pitch_max = 23.5f;

Gimbal::Gimbal(Motor* gm_yaw, Motor* gm_pitch, IMU* imu)
    : gm_yaw_(gm_yaw),
      gm_pitch_(gm_pitch),
      imu_(imu),
      gimbal_yaw_outmax_(30000),
      gimbal_pitch_outmax_(30000) {
  init_status_.yaw_finish = false;
  init_status_.pitch_finish = false;
  // limit_.yaw_min = yaw_min;
  // limit_.yaw_max = yaw_max;
  limit_.pitch_min = pitch_min;
  limit_.pitch_max = pitch_max;
  setMode(ENCODER_MODE);
}

// Initialize gimbal, reset init flag
// 云台初始化，重置回正标记
void Gimbal::init(void) {
  Reset();

  init_status_.yaw_finish = false;
  init_status_.pitch_finish = false;

  // 初始化过程中设置目标角度为0，反馈角度为编码器单圈角度
  gm_yaw_->motor_data_.angle = math::degNormalize180(
      (gm_yaw_->motor_data_.ecd_angle - yaw_zero_ecd) / gm_yaw_->ratio_);
  gm_yaw_->resetFeedbackAngle(gm_yaw_->motor_data_.angle);
  gm_pitch_->motor_data_.angle = math::degNormalize180(
      (gm_pitch_->motor_data_.ecd_angle - pitch_zero_ecd) / gm_pitch_->ratio_);
  gm_pitch_->resetFeedbackAngle(gm_pitch_->motor_data_.angle);
  // 这里最好要通过imu角度解算世界坐标yaw和当前yaw转轴的关系，但是双板只传wzWorld，而且加个负号也能用
  // pitch转过90度后机身yaw轴正方向与imu世界坐标下yaw轴正方向相反
  if (!need_full_init_) {
    if (!(body_imu.roll() >= -90.f && body_imu.roll() <= 90.f)) {
      gm_yaw_->resetFeedbackSpeed(-imu_->wzWorld());
    }
  }

  if (need_full_init_) {
    ref_.yaw = kYawInitTarget;
    if (math::degNormalize180(gm_yaw_->motor_data_.angle) < 20 &&
        math::degNormalize180(gm_yaw_->motor_data_.angle) > -30) {
      ref_.pitch = 0;
    } else {
      ref_.pitch = -35;
    }
  } else {
    if (math::degNormalize180(gm_yaw_->motor_data_.angle) < 67.5 &&
        math::degNormalize180(gm_yaw_->motor_data_.angle) > -110) {
      ref_.yaw = kYawInitTarget;
    } else {
      ref_.yaw = math::degNormalize180(kYawInitTarget + 180);
    }
    ref_.pitch = limit_.pitch_min;
  }
  // 针对单圈角度下ref和fdb跨180度线的情况
  ref_.yaw = math::loopLimit(ref_.yaw, gm_yaw_->motor_data_.angle - 180,
                             gm_yaw_->motor_data_.angle + 180);
}

// Set gimbal angle and speed
// 设置云台角度&速度(deg, dps)
void Gimbal::setAngleSpeed(const float& yaw, const float& pitch,
                           const float& yaw_speed, const float& pitch_speed) {
  if (math::isNanOrInf(&yaw) || math::isNanOrInf(&pitch) ||
      math::isNanOrInf(&yaw_speed) || math::isNanOrInf(&pitch_speed)) {
    return;
  }
  // 如果没有NaN或Inf，才去设置目标状态
  ref_.yaw = yaw;
  // 将机体坐标系下的机械限位转换到imu的世界系下
  ref_.pitch = math::limit(pitch,
                           gm_pitch_->control_data_.fdb_angle -
                               gm_pitch_->motor_data_.angle + limit_.pitch_min,
                           gm_pitch_->control_data_.fdb_angle -
                               gm_pitch_->motor_data_.angle + limit_.pitch_max);
  ref_.yaw_speed = yaw_speed;
  ref_.pitch_speed = pitch_speed;
}

// Set gimbal angle
// 设置云台角度(deg)
void Gimbal::setAngle(const float& yaw, const float& pitch) {
  setAngleSpeed(yaw, pitch, 0, 0);
}

// Add gimbal angle
// 设置云台角度增量(deg)
void Gimbal::addAngle(const float& d_yaw, const float& d_pitch) {
  // 设置目标状态
  ref_.yaw += d_yaw;
  ref_.pitch = math::limit(ref_.pitch + d_pitch,
                           gm_pitch_->control_data_.fdb_angle -
                               gm_pitch_->motor_data_.angle + limit_.pitch_min,
                           gm_pitch_->control_data_.fdb_angle -
                               gm_pitch_->motor_data_.angle + limit_.pitch_max);
}

// Set gimbal mode(imu)
// 设置云台模式(imu反馈或编码器反馈)
void Gimbal::setMode(GimbalFdbMode_e mode) {
  if (mode_ != mode && mode == IMU_MODE) {
    gm_yaw_->setFdbSrc(&imu_->yaw(), &imu_->wzWorld());
    gm_pitch_->setFdbSrc(&imu_->pitch(), &imu_->wySensor());
  } else if (mode_ != mode && mode == ENCODER_MODE) {
    gm_yaw_->setFdbSrc(&gm_yaw_->motor_data_.angle, &imu_->wzWorld());
    gm_pitch_->setFdbSrc(&gm_pitch_->motor_data_.angle, &imu_->wySensor());
  }
  mode_ = mode;
}

// Send target status to motor and update feedback
// 设置电机目标状态，更新反馈数据
void Gimbal::handle(void) {
  blockHandle();

  // 云台初始化慢速回正
  if (!init_status_.yaw_finish) {  // yaw初始化未完成
                                   // 判断复位是否完成
    init_status_.yaw_finish =
        gm_yaw_->connect_.check() &&
        (fabs(math::degNormalize180(gm_yaw_->motor_data_.angle - ref_.yaw)) <
         gimbal_init_angle_thres) &&
        need_full_init_;
    if (init_status_.yaw_finish) {
      // 检测到初始化完成，速度限制恢复正常
      gm_yaw_->ppid_.out_max_ = gimbal_speed_max;
    } else {
      // 设置初始化速度限制
      gm_yaw_->ppid_.out_max_ = gimbal_init_speed_max;
    }
  }
  if (!init_status_.pitch_finish) {  // pitch初始化未完成
    // 判断复位是否完成
    init_status_.pitch_finish = gm_pitch_->connect_.check() &&
                                (fabs(gm_pitch_->motor_data_.angle -
                                      ref_.pitch) < gimbal_init_angle_thres) &&
                                need_full_init_;
    if (init_status_.pitch_finish) {
      // 检测到初始化完成，速度限制恢复正常
      gm_pitch_->ppid_.out_max_ = gimbal_speed_max;
    } else {
      // 设置初始化速度限制
      gm_pitch_->ppid_.out_max_ = gimbal_init_speed_max;
    }
  }

  uint32_t connect_tick =
      gm_yaw_->connect_.connect_tick_ > gm_pitch_->connect_.connect_tick_
          ? gm_yaw_->connect_.connect_tick_
          : gm_pitch_->connect_.connect_tick_;
  // 云台电机离线处理
  if (HAL_GetTick() - connect_tick < 100) {
    init();
  }

  // 读取电机控制反馈
  fdb_.yaw = gm_yaw_->control_data_.fdb_angle;
  fdb_.pitch = gm_pitch_->control_data_.fdb_angle;
  fdb_.yaw_speed = gm_yaw_->control_data_.fdb_speed;
  fdb_.pitch_speed = gm_pitch_->control_data_.fdb_speed;

  // pitch重力补偿整定
  if (gravity_autotune_enable_) {
    PitchGravityAutotune();
  }
  // yaw摩擦补偿整定
  else if (friction_autotune_enable_) {
    YawFrictionAutotune();
  }

  // 设置电机控制目标角度 & 角速度前馈 & 力矩前馈(补偿)
# if ROBOT_NATIONAL_GOLD
  gm_yaw_->setAngleSpeed(
    ref_.yaw, ref_.yaw_speed,0.f );
#else
  gm_yaw_->setAngleSpeed(
      ref_.yaw, ref_.yaw_speed,
      -15.f * math::deadBand(body_imu.wzSensor(), -2.f, 2.f) +
          YawFrictionCompensate(fdb_.yaw_speed));
#endif
  gm_pitch_->setAngleSpeed(ref_.pitch, ref_.pitch_speed,
                           PitchCompensate(fdb_.pitch));
}

// pitch轴力矩补偿(作为力矩前馈输入)
float Gimbal::PitchCompensate(const float pitch) {
#if ROBOT_NATIONAL_BLACK
  pitch_compensate_ = 0.00647177f * powf(pitch, 4) + 0.190294f * powf(pitch, 3) +
                      -3.13675f * powf(pitch, 2) - 180.075f * pitch - 2129.3f;

#elif ROBOT_NATIONAL_SILVER
  pitch_compensate_ = 0.0261f * powf(pitch, 3) - 0.0576f * powf(pitch, 2) -
                      120.47f * pitch - 459.98f;
#elif ROBOT_NATIONAL_GOLD
  pitch_compensate_ = 0.00036f * powf(pitch, 4) + 0.1597f * powf(pitch, 3) +
                      1.6288f * powf(pitch, 2) - 263.65f * pitch - 988.60f;
#else
  pitch_compensate_ = -81.71f * pitch - 608.6f;
#endif
  // pitch的control_data可能会爆炸，导致重力补偿爆炸，故进行限幅
  return math::limitAbs(pitch_compensate_, 4400);
  return pitch_compensate_;
}

// yaw轴摩擦力补偿(作为力矩前馈输入)
float Gimbal::YawFrictionCompensate(const float yaw_speed) {
  // 分段函数，在[-d, d]以内为正比例函数a*x，之外为b*sign(x) + c*x
#if ROBOT_NATIONAL_BLACK
  constexpr float a = 47.1689f;    // 线性段
  constexpr float b = 1410.6132f;  // 符号系数
  constexpr float c = 0.1485f;
  constexpr float d = 30.f;    // 分段点
  constexpr float e = 2000.f;  // 最大输出限制
  yaw_friction_compensate_ = math::limitAbs(
      fabs(yaw_speed) < d ? a * math::deadBand(yaw_speed, -4.f, 4.f)
                          : b * math::sign(yaw_speed) + c * yaw_speed,
      e);
#else
  yaw_friction_compensate_ = 0;
#endif
  return yaw_friction_compensate_;
}

void Gimbal::blockHandle() {
  if (!block_state_) {
    if ((fabs(gm_yaw_->intensity_float_) > gimbal_block_intensity &&
         fabs(gm_yaw_->motor_data_.rotate_speed) < gimbal_block_speed_thres) ||
        (fabs(gm_pitch_->intensity_float_) > gimbal_block_intensity &&
         fabs(gm_pitch_->motor_data_.rotate_speed) <
             gimbal_block_speed_thres)) {
      ++over_torque_time_;
    } else {
      over_torque_time_ = 0;
    }
    if (over_torque_time_ >= over_torque_time_limit_) {
      over_torque_time_ = over_torque_time_limit_;
      block_state_ = true;
    } else {
      block_state_ = false;
    }
    if (initFinish()) {
      Reset();
    }
  } else {
    Stop();
    over_torque_time_ = 0;
    ++block_time_;
    if (block_time_ >= block_time_limit_) {
      block_time_ = block_time_limit_;
      if (fabs(gm_yaw_->motor_data_.rotate_speed) > gimbal_block_speed_thres ||
          fabs(gm_pitch_->motor_data_.rotate_speed) >
              gimbal_block_speed_thres) {
        block_time_ = 0;
        block_state_ = false;
      }
    }
  }
}

bool Gimbal::inSafeRange() {
  //  return gm_yaw_->connect_.check() &&
  //         (fabs(math::degNormalize180(gm_yaw_->motor_data_.angle - ref_.yaw))
  //         <
  //          yawInitSafeRange);
  return gm_yaw_->connect_.check() &&
         !((math::degNormalize180(gm_yaw_->motor_data_.angle) < 116 &&
            math::degNormalize180(gm_yaw_->motor_data_.angle) > 19) ||
           (math::degNormalize180(gm_yaw_->motor_data_.angle) < -62 &&
            math::degNormalize180(gm_yaw_->motor_data_.angle) > -158));
}

bool Gimbal::isUWBInRightInterfereRange() {
  return gm_yaw_->connect_.check() &&
         math::degNormalize180(gm_yaw_->motor_data_.angle) < 116 &&
         math::degNormalize180(gm_yaw_->motor_data_.angle) > 19;
}

bool Gimbal::isUWBInLeftInterfereRange() {
  return gm_yaw_->connect_.check() &&
         math::degNormalize180(gm_yaw_->motor_data_.angle) < -62 &&
         math::degNormalize180(gm_yaw_->motor_data_.angle) > -158;
}

void Gimbal::Stop() {
  gm_yaw_->spid_.out_max_ = 0;
  gm_pitch_->spid_.out_max_ = 0;
}

void Gimbal::yawStop() {
  gm_yaw_->spid_.out_max_ = 0;
}

void Gimbal::Reset() {
  gm_yaw_->spid_.out_max_ = gimbal_yaw_outmax_;
  gm_pitch_->spid_.out_max_ = gimbal_pitch_outmax_;
}

// 重力补偿 一开始要把云台抬到最高
void Gimbal::PitchGravityAutotune() {
  static bool autotune_begin = true;
  static bool change_direction = false;

  if (autotune_begin) {
    setAngle(fdb_.yaw, limit_.pitch_min);

    autotune_begin = false;
    change_direction = false;
    pitch_is_stable_ = false;
    gravity_autotune_timer_.Reset();
  } else {
    if (change_direction) {
      if (fdb_.pitch <= limit_.pitch_min + 2.5f) {
        //gravity_autotune_enable_ = false;
        pitch_is_stable_ = false;
        change_direction = false;
      }
    } else {
      if (fdb_.pitch >= limit_.pitch_max - 1.5f) {
        change_direction = true;
        pitch_is_stable_ = false;
      }
    }

    // 逐渐增加目标角度，记录电流值
    if (pitch_is_stable_) {
      if (gravity_autotune_timer_.Triggered()) {
        // 增加目标角度
        constexpr float pitch_increment = 0.5f;  // 每次增加的角度(deg)
        if (change_direction) {
          addAngle(0, -pitch_increment);
        } else {
          addAngle(0, pitch_increment);
        }
        // 重置定时器 切换状态
        gravity_autotune_timer_.Reset();
        pitch_is_stable_ = false;
      }
    } else {
      // 如果当前角度不稳定，检查是否稳定
      const float stable_speed_threshold = 0.05f;  // 稳定速度阈值(dps)
      const float stable_angle_threshold = 0.1f;  // 稳定角度阈值(deg)
      if (gravity_autotune_timer_.Triggered() &&
          fabs(fdb_.pitch_speed) < stable_speed_threshold &&
          fabs(fdb_.pitch-ref_.pitch)<stable_angle_threshold) {
        // 重置定时器 切换状态
        gravity_autotune_timer_.Reset();
        pitch_is_stable_ = true;
      }
    }
  }
}

// 摩擦力补偿
// 定速正反转 低速的时候多测量一点
void Gimbal::YawFrictionAutotune() {
  static bool autotune_begin = true;
  constexpr float yaw_speed_max = 1000.f;  // 最大速度(dps)
  constexpr float speed_increment = 50.f;  // 每次速度增量(dps)
  static float target_speed = 0;
  static int8_t stage = 0;
  int8_t direction = 1;  // 1: 正转, -1: 反转

  if (autotune_begin) {
    autotune_begin = false;
    yaw_is_stable_ = false;
    friction_autotune_timer_.Reset();
    gm_yaw_->method_ = Motor::ControlMethod_e::SPEED;
  }

  if (stage % 2 == 0) {
    direction = 1;  // 正转
  } else {
    direction = -1;  // 反转
  }

  gm_yaw_->setSpeed(target_speed * direction);
  ref_.pitch = 0;

  if (friction_autotune_timer_.Triggered()) {
    if (yaw_is_stable_) {
      stage++;
      if (stage % 2 == 0) {
        target_speed += speed_increment;
      }
      yaw_is_stable_ = false;
    } else {
      yaw_is_stable_ = true;
    }
    friction_autotune_timer_.Reset();
  }

  if (target_speed > yaw_speed_max) {
    friction_autotune_enable_ = false;
    target_speed = 0;
    gm_yaw_->setSpeed(0);
    gm_yaw_->method_ = Motor::ControlMethod_e::POSITION_SPEED;
  }
}
