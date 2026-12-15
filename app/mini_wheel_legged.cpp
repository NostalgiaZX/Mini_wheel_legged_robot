/**
 ******************************************************************************
 * @file    mini_wheel_legged.cpp
 * @brief   Mini 轮腿小车控制逻辑(Observer -> Controller(RL策略) -> ApplyControlVector)
 ******************************************************************************
 */

#include "app/mini_wheel_legged.h"

#include "app/motor_monitor.h"
#include "app/st3215.h"

MiniWheelLegged::MiniWheelLegged(Motor* wheel_l, Motor* wheel_r,
                                 servo* leg_l_front, servo* leg_l_back,
                                 servo* leg_r_front, servo* leg_r_back,
                                 IMU* imu)
    : wheel_l_(wheel_l),
      wheel_r_(wheel_r),
      leg_l_front_(leg_l_front),
      leg_l_back_(leg_l_back),
      leg_r_front_(leg_r_front),
      leg_r_back_(leg_r_back),
      imu_(imu) {}

void MiniWheelLegged::Init() {
  InitServoOffsets();

  // 4个ST3215舵机: 运行模式=0(位置伺服), 扭矩开(addr 40=1)
  servo* all[4] = {leg_l_front_, leg_l_back_, leg_r_front_, leg_r_back_};
  for (uint8_t i = 0; i < 4; i++) {
    WriteServoRegister(all[i]->id_, 33, 0, 1);  // 运行模式: 位置伺服
    WriteServoRegister(all[i]->id_, 40, 1, 1);  // 扭矩开关: 开
  }
  allMotorsOn();
}

void MiniWheelLegged::Handle(uint32_t tick_ms) {
  // 双轮均连接且仍处于POWEROFF时自动使能: Init()可能先于电机板首个反馈帧执行,
  // 此时allMotorsOn()会因mode==INIT被跳过, 此处兜底重试(含断连重连后重新使能)
  if (wheel_l_->mode_ == Motor::POWEROFF &&
      wheel_r_->mode_ == Motor::POWEROFF && wheel_l_->connect_.check() &&
      wheel_r_->connect_.check()) {
    allMotorsOn();
  }

  Observer();
  Controller(tick_ms);
  ApplyControlVector();
}

void MiniWheelLegged::Observer() {
  obs_.pitch_deg = imu_->pitch();
  obs_.roll_deg = imu_->roll();
  obs_.wy_dps = imu_->wyWorld();
  obs_.wheel_l_speed = wheel_l_->kfSpeed();
  obs_.wheel_r_speed = wheel_r_->kfSpeed();
  obs_.leg_l_front_deg = leg_l_front_->status_.angle;
  obs_.leg_l_back_deg = leg_l_back_->status_.angle;
  obs_.leg_r_front_deg = leg_r_front_->status_.angle;
  obs_.leg_r_back_deg = leg_r_back_->status_.angle;
}

void MiniWheelLegged::Controller(uint32_t tick_ms) {
  // RL策略: 读obs_, 写ctrl_
  RlPolicy(tick_ms);
}

// RL策略推理入口(暂留空): 观测 -> 网络推理 -> 写ctrl_
void MiniWheelLegged::RlPolicy(uint32_t tick_ms) {
  (void)tick_ms;
}

void MiniWheelLegged::ApplyControlVector() {
  //wheel_l_->targetSpeed() = ctrl_.wheel_l_speed_dps;
  //wheel_r_->targetSpeed() = ctrl_.wheel_r_speed_dps;
  //leg_l_front_->target_angle_deg_ = ctrl_.leg_l_front_deg;
  //leg_l_back_->target_angle_deg_ = ctrl_.leg_l_back_deg;
  //leg_r_front_->target_angle_deg_ = ctrl_.leg_r_front_deg;
  //leg_r_back_->target_angle_deg_ = ctrl_.leg_r_back_deg;
}
