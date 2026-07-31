/**
 ******************************************************************************
 * @file    shoot.cpp/h
 * @brief   Shoot control. 发射控制
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/shoot.h"
#include <cmath>
#include "app/_robot_switch.h"
#include "app/motor_monitor.h"
#include "base/common/math.h"
#include "base/referee_comm/referee_comm.h"

extern RefereeComm referee;

const float stir_step_angle = 360.f / 10.f;

// 拨盘电机零点 取值0-36
#if ROBOT_NATIONAL_SILVER
float stir_zero_ecd = 22.f;
#elif ROBOT_NATIONAL_BLACK
float stir_zero_ecd = -18.8f;
#elif ROBOT_LEAGUE_HERO
float stir_zero_ecd = 7.5f;
#elif ROBOT_NATIONAL_GOLD
// + 3.f 为经验值
float stir_zero_ecd = 21.f;
#endif

const float heat_17mm_bullet = 10;

const float stir_block_current = 800;
const float stir_block_angle = 8 * stir_step_angle;
const uint16_t stir_block_time = 400;

Shoot::Shoot(Motor* fric_l, Motor* fric_r, Motor* stir)
    : fric_l_(fric_l),
      fric_r_(fric_r),
      stir_(stir),
      fric_state_(false),
      block_state_(false),
      heat_state_(true),
      speed_limit_(25),
      heat_limit_(200),
      cooling_rate_(10),
      cd_(40) {}

// 发射一发弹丸(发射-true，未发射-false)
bool Shoot::shootOneBullet(void) {
  if (shoot_state_ &&
      fabs(fric_l_->control_data_.fdb_speed) >
          0.8 * fabs(fric_l_->control_data_.target_speed) &&
      fabs(fric_r_->control_data_.fdb_speed) >
          0.8 * fabs(fric_r_->control_data_.target_speed)) {
    stir_->targetAngle() -= stir_step_angle;
    stir_->regulateAngleTo360();
    last_tick_ = HAL_GetTick();
    calc_heat_ += heat_17mm_bullet;
  }
  return shoot_state_;
}

// 重置拨盘角度
void Shoot::initStir(void) {
  stir_->motor_data_.angle =
      math::degNormalize180(stir_->motor_data_.ecd_angle) / stir_->ratio_ -
      stir_zero_ecd;
  stir_->resetFeedbackAngle(stir_->motor_data_.angle);
  stir_->control_data_.last_fdb_angle = stir_->motor_data_.angle;
  stir_->targetAngle() =
      math::loopLimit(0.f, stir_->realAngle() - stir_step_angle * 0.9f,
                      stir_->realAngle() + stir_step_angle * 0.1f);
}

// 发射数据处理
void Shoot::handle(void) {
  if (HAL_GetTick() - stir_->connect_.connect_tick_ < 100) {
    initStir();
  }

  static float last_bullet = 0.f;
  if (fabs(last_bullet - getBulletSpeed()) > 1e-5f) {
    new_bullet_ = true;
    last_bullet = getBulletSpeed();
  }
  if (referee.connect_.check()) {
    // 连接裁判系统(未连接裁判系统可在control中调用setShootParam设置不同模式的射击参数)
    setShootParam(referee.robot_status_.shooter_barrel_heat_limit,
                  referee.robot_status_.shooter_barrel_cooling_value);
  }
  if (referee.game_status_.game_progress == 3) {
    bullet_count_ = 0;
  }
  if (new_bullet_) {
    BulletSpeedHandle();
    new_bullet_ = false;
    bullet_count_++;
  }
  speedHandle();
  if (manual_calibration) {
    block_state_ = false;
    StirCalibrationHandle();
  } else {
    stir_cali_block_count_ = 0;
    blockHandle();
    heatHandle();
  }
  calcShootDelay();
  // 判断是否可发射(摩擦轮开 & 未卡弹 & 下一发不会超热量 & 发射未cd)
  shoot_state_ = fric_state_ && !block_state_ && heat_state_ &&
                 HAL_GetTick() - last_tick_ > cd_ && !manual_calibration;
}

void Shoot::BulletSpeedHandle() {
  if (getBulletSpeed() > speed_limit_ - 8.0f &&
      getBulletSpeed() < speed_limit_ + 8.0f) {
    speed_record_[record_count_++] = getBulletSpeed();
  }
  if (record_count_ == 5) {
    float average_speed =
        (speed_record_[0] + speed_record_[1] + speed_record_[2] +
         speed_record_[3] + speed_record_[4]) /
        5.0f;
    if (average_speed > adaptation_target_) {
      fric_speed_offset_ += math::limit(
          decelerate_kp_ * (adaptation_target_ - average_speed), -800, 0);
    } else {
      fric_speed_offset_ += math::limit(
          accelerate_kp_ * (adaptation_target_ - average_speed), 0, 800);
    }
    record_count_ = 0;
  }
  fric_speed_offset_ = math::limit(fric_speed_offset_, -5000.0f, 5000.0f);
}

// 设置射击参数
void Shoot::setShootParam(const float& heat_limit, const float& cooling_rate) {
  heat_limit_ = heat_limit;
  cooling_rate_ = cooling_rate;
}

// 射击速度
float Shoot::getBulletSpeed(void) {
  if (referee.connect_.check() && referee.shoot_data_.initial_speed != 0) {
    bullet_speed_ =
        math::limitMin(referee.shoot_data_.initial_speed, speed_limit_ * 0.8f);
  } else {
    bullet_speed_ = speed_limit_ - 1.0f;  // todo弹速估计
  }
  return bullet_speed_;
}

// 射速处理
void Shoot::speedHandle(void) {
  if (!fric_state_ || !fric_l_->connect_.check() ||
      !fric_r_->connect_.check() || referee.game_status_.game_progress == 3) {
    // 摩擦轮关闭
    fric_l_->setSpeed(0);
    fric_r_->setSpeed(0);
  } else {
    // 摩擦轮开启
    // 根据射速上限计算摩擦轮转速(dps)
    uint32_t connect_tick =
        (fric_l_->connect_.connect_tick_ > fric_r_->connect_.connect_tick_)
            ? fric_l_->connect_.connect_tick_
            : fric_r_->connect_.connect_tick_;
    fric_speed_ = math::limit(60 * (HAL_GetTick() - connect_tick), 0,
                              max_fric_speed_ + fric_speed_offset_);
    fric_l_->setSpeed(-fric_speed_);
    fric_r_->setSpeed(fric_speed_ + fric_diff_);
  }
}

// 卡弹处理
void Shoot::blockHandle(void) {
  if (!block_state_) {
    if (stir_->motor_data_.current / math::sign(stir_->ratio_) <
        -stir_block_current) {
      over_torque_tick_++;
    } else {
      over_torque_tick_ = 0;
    }

    if ((stir_->motor_data_.current / math::sign(stir_->ratio_) <
             -stir_block_current &&
         (stir_->targetAngle() - stir_->realAngle()) < -stir_block_angle) ||
        over_torque_tick_ > stir_block_time) {
      // 检测到卡弹
      block_state_ = true;
      block_tick_ = HAL_GetTick();
      over_torque_tick_ = 0;
      stir_->targetAngle() =
          math::loopLimit(stir_->targetAngle(), stir_->realAngle(),
                          stir_->realAngle() + stir_step_angle * 1.5f);
    }
  } else if (HAL_GetTick() - block_tick_ > 100) {
    // 从卡弹状态下恢复
    block_state_ = false;
    stir_->targetAngle() -= stir_step_angle * 0.5f;
    stir_->regulateAngleTo360();
    block_count_++;
  }
}

// 热量处理(裁判系统通信热量实时性不够，需自行计算保证不超热量)
void Shoot::heatHandle(void) {
  if (referee.connect_.check() && HAL_GetTick() - last_tick_ > 1000) {
    // 距离上次发射大于200ms，用裁判系统数据更新计算热量 //
    // 裁判系统实际延迟较大，增大更新间隔
    calc_heat_ = referee.power_heat_data_.shooter_17mm_barrel_heat;
  }
  if (referee.connect_.check()) {
    if (referee.power_heat_data_.shooter_17mm_barrel_heat > calc_heat_) {
      calc_heat_ = referee.power_heat_data_.shooter_17mm_barrel_heat;
    }
  }
  calc_heat_ = math::limitMin(calc_heat_ - cooling_rate_ * 1e-3f, 0);
  // 判断下一发是否会超热量
  if (heat_limit_ - calc_heat_ > 2.5f * heat_17mm_bullet) {
    heat_state_ = true;
  } else {
    heat_state_ = false;
  }
}

void Shoot::StirCalibrationHandle() {
  stir_->targetAngle() = stir_->realAngle() + stir_step_angle;
  // 超时退出，不进行校准
  if (HAL_GetTick() - manual_calibration_tick > 3000) {
    manual_calibration = false;
    return;
  }
  // 速度小于阈值、扭矩大于阈值、堵转时间大于阈值
  if (fabs(stir_->realSpeed()) < 50 && stir_->intensity_float_ < -900) {
    stir_cali_block_count_++;
    if (stir_cali_block_count_ > 500) {
      stir_zero_ecd = stir_->motor_data_.ecd_angle;
      initStir();
      manual_calibration = false;
    }
  } else {
    stir_cali_block_count_ = 0;
  }
}

void Shoot::calcShootDelay() {
  const float this_fric_speed =
      (FRICR.control_data_.fdb_speed - FRICL.control_data_.fdb_speed) / 2;
  constexpr float deceleration_threshold = 500.f;
  // 摩擦轮降速
  if (last_fric_speed_ > fric_speed_ - deceleration_threshold &&
      this_fric_speed < fric_speed_ - deceleration_threshold) {
    shoot_delay_ = HAL_GetTick() - last_tick_;
  }
  last_fric_speed_ = this_fric_speed;
}
