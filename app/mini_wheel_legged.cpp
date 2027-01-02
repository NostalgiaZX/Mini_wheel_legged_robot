/**
 ******************************************************************************
 * @file    mini_wheel_legged.cpp
 * @brief   Mini 轮腿小车控制逻辑(Observer -> Controller(RL策略) -> ApplyControlVector)
 * @note    观测/动作的定义、顺序、缩放必须与训练端 rl/mini_wlr/env_cfg.py 一致,
 *          对应关系见各处注释。策略 100Hz, 本文件 Handle() 5ms 调用、内部二分频。
 ******************************************************************************
 */

#include "app/mini_wheel_legged.h"

#include <cmath>

#include "app/cpu_monitor.h"
#include "app/motor_monitor.h"
#include "app/st3215.h"
#include "main.h"
// The identification build always requires an explicit request.
#ifdef D56_SYSID
#include "app/d56_sysid.h"
sysid::Capture d56_capture{};
volatile uint8_t sysid_request = 0;
static volatile uint8_t& debug_balance_enable = sysid_request;
#else
// Single automatic start after readiness checks. Zero latches a stop.
volatile uint8_t debug_balance_enable = 1;
#endif
namespace {
constexpr float kLegHomeDeg = 120.f;
constexpr float kDegToRad = d56::kRad;

uint32_t NowUs() {
  static const uint32_t kDiv = HAL_RCC_GetHCLKFreq() / 1000000u;
  return (uint32_t)(cpuStatsGetCycles() / kDiv);
}

}  // namespace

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
      imu_(imu) {
  // 排成策略的观测/动作顺序: 右前 / 右后 / 左后 / 左前
  legs_[kLegRf] = leg_r_front_;
  legs_[kLegRb] = leg_r_back_;
  legs_[kLegLb] = leg_l_back_;
  legs_[kLegLf] = leg_l_front_;
  wheels_[kWheelR] = wheel_r_;
  wheels_[kWheelL] = wheel_l_;
}

void MiniWheelLegged::Init() {
  InitServoOffsets();

  // Set position mode first. Read actual angles before enabling position commands.
  for (auto leg : legs_) {
    leg->feedback_ms_ = 0;
    WriteServoRegister(leg->id_, 33, 0, 1);
  }
  wheel_l_->targetTorque() = wheel_r_->targetTorque() = 0.f;

  // 上电自检: 手写推理与训练端导出的黄金向量对拍
#ifdef D56_SYSID
  d56_capture.magic = sysid::kMagic;
  d56_capture.period_ms = 10;
  selftest_err_ = 0.f;  // No network linked.
#else
  selftest_err_ = RlPolicySelfTest();
#endif
}

bool MiniWheelLegged::MoveToHome(uint32_t tick_ms) {
  for (auto leg : legs_) {
    const uint32_t stamp = leg->feedback_ms_;
    const float angle = leg->status_.angle;
    if (!stamp || HAL_GetTick() - stamp > 50u || leg->status_.error ||
        !d56::Finite(angle) || angle < 89.9f || angle > 150.1f) return false;
  }
  if (!servo_writes_ready_) {
    // Seed with the measured positions instead of stepping directly to 120 deg.
    for (auto leg : legs_) {
      leg->target_angle_deg_ = leg->status_.angle;
      WriteServoRegister(leg->id_, 42, leg->Encode(leg->target_angle_deg_), 2);
    }
    for (auto leg : legs_) WriteServoRegister(leg->id_, 40, 1, 1);
    servo_writes_ready_ = true;
    home_step_ms_ = tick_ms;
    return false;
  }
  if (tick_ms - home_step_ms_ < 10u) return false;
  home_step_ms_ = tick_ms;
  bool done = true;
  for (auto leg : legs_) {
    float& target = leg->target_angle_deg_;
    const float delta = kLegHomeDeg - target;
    target += d56::Clamp(delta, -d56::kMaxServoStepDeg, d56::kMaxServoStepDeg);
    done &= fabsf(delta) <= d56::kMaxServoStepDeg &&
            fabsf(leg->status_.angle - kLegHomeDeg) < 12.f;
  }
  return done;
}

void MiniWheelLegged::Handle(uint32_t tick_ms) {
  if (!home_ready_) {
    home_ready_ = MoveToHome(tick_ms);
    if (!home_ready_) {
      wheel_l_->targetTorque() = wheel_r_->targetTorque() = 0.f;
      return;
    }
  }
  Observer();
#ifdef D56_SYSID
  auto& log = d56_capture;
  const bool active = log.state == sysid::Recording;
  const bool complete = active && log.count == sysid::kCount && policy_phase_ == false;
  // Check both 5 ms substeps. Decline late arming and never automatically retry.
  const bool bad_timing = active && log.count &&
      tick_ms - log.frames[log.count-1].tick_ms > (policy_phase_ ? 7u : 12u);
  const bool bad_motion = obs_.gravity_b[2] > -.965f ||
      fabsf(obs_.wheel_fwd_rate[0]) > 20.f || fabsf(obs_.wheel_fwd_rate[1]) > 20.f;
  const bool bad_start = !active && (fabsf(obs_.gravity_b[0]) > .12f ||
      fabsf(obs_.gravity_b[1]) > .06f || fabsf(obs_.gyro[1]) > .5f ||
      fabsf(obs_.wheel_fwd_rate[0]) > 1.f || fabsf(obs_.wheel_fwd_rate[1]) > 1.f);
  if (log.state >= sysid::Complete || complete || bad_timing || bad_motion ||
      bad_start || sysid_request != 1) sysid_request = 0;
#endif
  Controller(tick_ms);
  ApplyControlVector();
#ifdef D56_SYSID
  if (active && state_ == kIdle) {
    // Keep the final servo targets on exit. Wheels are already at zero torque.
    log.state = complete && !bad_timing && !bad_motion ? sysid::Complete : sysid::Aborted;
  }
#endif
}

void MiniWheelLegged::Observer() {
  // ---- 姿态: 由四元数算机体系重力方向 ----
  // q = (w, x, y, z) 表示 机体->世界 的旋转; 世界系重力方向为 (0,0,-1),
  // 投影到机体系即 g_b = -R^T[:,2] 的第三行, 展开如下。直立时 g_b=(0,0,-1)。
  const float qw = imu_->quat(0), qx = imu_->quat(1);
  const float qy = imu_->quat(2), qz = imu_->quat(3);
  const float g_imu[3] = {
      -2.f * (qx * qz - qw * qy),
      -2.f * (qy * qz + qw * qx),
      -(1.f - 2.f * (qx * qx + qy * qy)),
  };
  const float gyro[3] = {imu_->wxSensor(), imu_->wySensor(), imu_->wzSensor()};
  for (uint8_t i = 0; i < 3; ++i) {
    obs_.gravity_b[i] = g_imu[i];
    obs_.gyro[i] = gyro[i] * kDegToRad;
  }
  obs_.pitch_deg = imu_->pitch();
  obs_.roll_deg = imu_->roll();

  // ---- 腿: status_.angle 就是五连杆内角(deg), 机械中位对应 120deg ----
  for (uint8_t i = 0; i < kLegNum; i++) {
    obs_.leg_angle_deg[i] = legs_[i]->status_.angle;
    obs_.leg_rate[i] = legs_[i]->status_.speed * (6.f * kDegToRad);
  }

  // ---- 轮: realSpeed() 已由 PID 分支 ratio 统一方向, 单位 dps, 统一换算成"前进为正"的 rad/s ----
  for (uint8_t i = 0; i < kWheelNum; i++) {
    obs_.wheel_fwd_rate[i] =
        wheels_[i]->realSpeed() * kDegToRad;
  }
}

void MiniWheelLegged::Controller(uint32_t tick_ms) {
  // RL策略: 读obs_, 写ctrl_
  RlPolicy(tick_ms);
}

bool MiniWheelLegged::SafetyOk() const {
  if (!d56::Finite(selftest_err_) || selftest_err_ < 0.f || selftest_err_ > 1e-3f ||
      obs_.gravity_b[2] > -.8f) return false;
  const uint32_t imu_ms = imu_->last_update_ms_;
  if (!imu_ms || HAL_GetTick() - imu_ms > 15u) return false;
  for (float rate : obs_.gyro)
    if (!d56::Finite(rate)) return false;
  float norm = 0.f;
  for (int i = 0; i < 4; ++i) norm += imu_->quat(i) * imu_->quat(i);
  if (!d56::Finite(norm) || norm < .95f || norm > 1.05f) return false;
  for (auto leg : legs_) {
    const uint32_t stamp = leg->feedback_ms_;
    if (!stamp || HAL_GetTick() - stamp > 50 || leg->status_.error ||
        !d56::Finite(leg->status_.angle) || !d56::Finite(leg->status_.speed)) return false;
  }
  for (auto wheel : wheels_) {
    if (!wheel->connect_.check() || wheel->mode_ == Motor::INIT ||
        !d56::Finite(wheel->realSpeed()) ||
        (state_ == kRunning && wheel->mode_ != Motor::WORKING)) return false;
  }
  return true;
}

void MiniWheelLegged::RlPolicy(uint32_t tick_ms) {
  const bool healthy = SafetyOk();
#ifndef D56_SYSID
  if (state_ == kIdle) {
    // The IMU starts with an identity quaternion. Check raw gravity as well.
    bool ready = debug_balance_enable && healthy && obs_.gravity_b[2] < -.995f &&
                 fabsf(imu_->axSensor()) < 1.f && fabsf(imu_->aySensor()) < 1.f &&
                 imu_->azSensor() > 8.f && imu_->azSensor() < 11.f;
    for (float rate : obs_.gyro) ready &= fabsf(rate) < .35f;
    for (float speed : obs_.wheel_fwd_rate) ready &= fabsf(speed) < 1.f;
    for (float angle : obs_.leg_angle_deg) ready &= fabsf(angle - kLegHomeDeg) < 12.f;
    if (!ready) {
      stable_since_ms_ = 0;
      return;
    }
    if (!stable_since_ms_ || tick_ms - last_control_ms_ > 15u) stable_since_ms_ = tick_ms;
    last_control_ms_ = tick_ms;
    if (tick_ms - stable_since_ms_ < 500u) return;
    stable_since_ms_ = 0;
  } else if (tick_ms - last_control_ms_ > 15u) {
    debug_balance_enable = 0;
  }
  last_control_ms_ = tick_ms;
#endif
  if (!debug_balance_enable || !healthy) {
    debug_balance_enable = 0;
    state_ = kIdle;
    policy_phase_ = false;
    return;
  }
  if (state_ == kIdle) {
    ctrl_ = ControlVector();
    // Re-arm from the last command. Resetting to 120 deg could cause a jump.
    for (int i = 0; i < kLegNum; ++i)
      ctrl_.leg_angle_deg[i] = legs_[i]->target_angle_deg_;
    allMotorsOn();
    state_ = kRunning;
  }

  // ---- kRunning: 策略 100Hz, 本函数 200Hz 调用, 二分频 ----
  policy_phase_ = !policy_phase_;
  if (!policy_phase_) {
    return;  // 保持上一拍动作(等价训练里的 decimation=2)
  }

  const uint32_t t_begin = NowUs();

  // 观测装配。腿部: 右侧(内角-120deg) 取正, 左侧取负 —— 对应 MJCF 里左腿关节
  // 轴镜像(右 q=+|q|, 左 q=-|q|), 故 obs = sign * (内角 - 120deg)。
  static constexpr float kLegObsSign[kLegNum] = {+1.f, +1.f, -1.f, -1.f};
  float leg_pos[kLegNum];
  for (uint8_t i = 0; i < kLegNum; i++) {
    leg_pos[i] = kLegObsSign[i] * (obs_.leg_angle_deg[i] - kLegHomeDeg) * kDegToRad;
  }

  for (uint8_t i = 0; i < 3; i++) {
    obs_vec_[kRlObsGravity + i] = obs_.gravity_b[i];
  }
  for (int i = 0; i < 3; ++i) {
    obs_vec_[kRlObsGyro + i] = obs_.gyro[i];
    // Uncalibrated platform: assume locked at q=0. No fifth bus write.
    obs_vec_[kRlObsLevelGravity + i] = obs_.gravity_b[i];
  }
  obs_vec_[kRlObsLevelPos] = obs_vec_[kRlObsLevelVel] = 0.f;
  for (uint8_t i = 0; i < kLegNum; i++) {
    obs_vec_[kRlObsLegPos + i] = leg_pos[i];
    obs_vec_[kRlObsLegVel + i] = kLegObsSign[i] * obs_.leg_rate[i];
  }
  for (uint8_t i = 0; i < kWheelNum; i++) {
    obs_vec_[kRlObsWheelVel + i] = obs_.wheel_fwd_rate[i] * .1f;
  }
  obs_vec_[kRlObsCommand + 0] = cmd_.vx;
  obs_vec_[kRlObsCommand + 1] = cmd_.wz;
  obs_vec_[kRlObsCommand + 2] = cmd_.height;

  for (float x : obs_vec_) {
    if (!d56::Finite(x)) {
      debug_balance_enable = 0;
      return;
    }
  }
#ifdef D56_SYSID
  const uint32_t index = d56_capture.count;
  if (index >= sysid::kCount) {
    sysid_request = 0;
    return;
  }
  sysid::Generate(obs_vec_, index, act_);
#else
  RlPolicyInfer(obs_vec_, act_);
#endif
  infer_us_ = (float)(NowUs() - t_begin);
  for (float x : act_) {
    if (!d56::Finite(x)) {
      debug_balance_enable = 0;
      return;
    }
  }
  ctrl_.Update(act_);
#ifdef D56_SYSID
  auto& frame = d56_capture.frames[index];
  frame.tick_ms = tick_ms;
  memcpy(frame.obs, obs_vec_, sizeof(frame.obs));
  ctrl_.Normalized(frame.action);
  d56_capture.count = index + 1;
  d56_capture.state = sysid::Recording;
#endif
}

void MiniWheelLegged::ApplyControlVector() {
  if (state_ != kRunning || !debug_balance_enable) {
    state_ = kIdle;
    policy_phase_ = false;
    for (int i = 0; i < kWheelNum; ++i) {
      speed_pd_[i].valid = false;
      wheels_[i]->targetTorque() = 0.f;
    }
    return;
  }
  for (int i = 0; i < kLegNum; ++i)
    legs_[i]->target_angle_deg_ = ctrl_.leg_angle_deg[i];
  for (int i = 0; i < kWheelNum; ++i)
    wheels_[i]->targetTorque() = speed_pd_[i].Step(ctrl_.wheel_speed[i], obs_.wheel_fwd_rate[i]);
}
