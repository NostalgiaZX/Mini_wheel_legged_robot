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

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kDegToRad = kPi / 180.f;
constexpr float kRadToDeg = 180.f / kPi;
constexpr float kRadsToDps = kRadToDeg;

// ---- 与训练端的常量对应(改训练参数时必须同步) ----
// env_cfg.py: 站姿 |q|=pi/6, 内角 = 90deg + |q|, 故站姿内角 120deg
constexpr float kLegHomeDeg = 120.f;
// env_cfg.py: 腿动作 scale=offset=pi/6 -> 内角(deg) = 120 + 30 * a
constexpr float kLegActScaleDeg = 30.f;
// env_cfg.py: 腿关节限位 |q| ∈ [0, pi/3] -> 内角 ∈ [90, 150] deg
constexpr float kLegMinDeg = 90.f;
constexpr float kLegMaxDeg = 150.f;
// env_cfg.py: WHEEL_MAX_SPEED, 动作 ±1 对应的轮速(rad/s)
constexpr float kWheelActScaleRads = 20.f;
// env_cfg.py: WHEEL_FW_MAX_SPEED, 3V 限压下的最大转速(rad/s)
constexpr float kWheelMaxRads = 122.4f;
// env_cfg.py: wheel_vel 观测缩放
constexpr float kWheelObsScale = 0.1f;

// 控制周期: Handle() 5ms, 策略 10ms(= 训练的 decimation=2 @ 200Hz 物理步)
constexpr float kPolicyDt = 0.01f;

// 起立斜坡速度(deg/s)与超时
constexpr float kStandUpRateDps = 40.f;
constexpr uint32_t kStandUpMaxTicks = 400;  // 2s @5ms

// 安全阈值: 机体系重力 z 分量, 直立为 -1; 倾斜超过约 60deg 判定摔倒
constexpr float kFallGravityZ = -0.5f;

// ---------------------------------------------------------------------------
// 硬件约定(装配相关, 换机或改线序后必须复核)
// ---------------------------------------------------------------------------
// 1) 轮电机正方向: targetSpeed()>0 时该轮是否驱动车体前进。若上电后发现车体
//    朝指令反方向跑, 把对应项取反即可(顺序 右/左)。
constexpr float kWheelFwdSign[MiniWheelLegged::kWheelNum] = {+1.f, -1.f};
//
// 2) IMU 机体系 -> 策略机体系(X前 Y左 Z上)的轴映射。
//    imu_monitor.cpp 的 R_imu 已把传感器系转到机体系, 这里只处理机体系本身与
//    训练用 MJCF base 系的差异。默认认为两者一致(恒等映射)。
//    复核方法: 平放时 obs_.gravity_b 应≈(0,0,-1); 机头下压(低头)时 [0] 变正;
//    车体右倾时 [1] 变正; 绕Z左转(逆时针)时 imu wz 为正。
constexpr uint8_t kImuAxisMap[3] = {0, 1, 2};
constexpr float kImuAxisSign[3] = {+1.f, +1.f, +1.f};

inline float Clamp(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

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

  // 4个ST3215舵机: 运行模式=0(位置伺服), 扭矩开(addr 40=1)
  for (uint8_t i = 0; i < kLegNum; i++) {
    WriteServoRegister(legs_[i]->id_, 33, 0, 1);  // 运行模式: 位置伺服
    WriteServoRegister(legs_[i]->id_, 40, 1, 1);  // 扭矩开关: 开
    legs_[i]->target_angle_deg_ = kLegMaxDeg;     // 初始蹲姿
  }
  allMotorsOn();

  // 上电自检: 手写推理与训练端导出的黄金向量对拍
  selftest_err_ = RlPolicySelfTest();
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
  // 机体系 -> 策略机体系(X前 Y左 Z上)
  for (uint8_t i = 0; i < 3; i++) {
    obs_.gravity_b[i] = kImuAxisSign[i] * g_imu[kImuAxisMap[i]];
  }
  // 俯仰角速度取机体系(训练用的是 root_link_ang_vel_b, 不是世界系!)
  const float w_imu[3] = {imu_->wxSensor(), imu_->wySensor(), imu_->wzSensor()};
  obs_.pitch_rate = kImuAxisSign[1] * w_imu[kImuAxisMap[1]] * kDegToRad;
  obs_.pitch_deg = imu_->pitch();
  obs_.roll_deg = imu_->roll();

  // ---- 腿: status_.angle 就是五连杆内角(deg), 机械中位对应 120deg ----
  for (uint8_t i = 0; i < kLegNum; i++) {
    obs_.leg_angle_deg[i] = legs_[i]->status_.angle;
  }

  // ---- 轮: realSpeed() 为 dps, 统一换算成"前进为正"的 rad/s ----
  for (uint8_t i = 0; i < kWheelNum; i++) {
    obs_.wheel_fwd_rate[i] =
        kWheelFwdSign[i] * wheels_[i]->realSpeed() * kDegToRad;
  }
}

void MiniWheelLegged::Controller(uint32_t tick_ms) {
  // RL策略: 读obs_, 写ctrl_
  RlPolicy(tick_ms);
}

bool MiniWheelLegged::SafetyOk() const {
  if (obs_.gravity_b[2] > kFallGravityZ) {
    return false;  // 倾倒
  }
  if (!wheel_l_->connect_.check() || !wheel_r_->connect_.check()) {
    return false;  // 轮电机掉线
  }
  return true;
}

void MiniWheelLegged::RlPolicy(uint32_t tick_ms) {
  (void)tick_ms;

  // ---- 状态机 ----
  const bool want_run = enable_ && SafetyOk();
  if (!want_run) {
    state_ = kIdle;
  } else if (state_ == kIdle) {
    // 从蹲姿起立: 记录当前角, 斜坡到站姿
    state_ = kStandUp;
    standup_ticks_ = 0;
    for (uint8_t i = 0; i < kLegNum; i++) {
      standup_target_deg_[i] = legs_[i]->target_angle_deg_;
    }
    for (uint8_t i = 0; i < kRlNumAct; i++) {
      act_[i] = 0.f;
    }
    prev_valid_ = false;
  }

  if (state_ == kIdle) {
    for (uint8_t i = 0; i < kWheelNum; i++) {
      ctrl_.wheel_speed_dps[i] = 0.f;
    }
    for (uint8_t i = 0; i < kLegNum; i++) {
      ctrl_.leg_angle_deg[i] = kLegMaxDeg;  // 蹲下
    }
    prev_valid_ = false;
    policy_phase_ = false;
    return;
  }

  if (state_ == kStandUp) {
    // 每 5ms 推进一次斜坡
    bool done = true;
    for (uint8_t i = 0; i < kLegNum; i++) {
      const float step = kStandUpRateDps * 0.005f;
      const float err = kLegHomeDeg - standup_target_deg_[i];
      if (fabsf(err) <= step) {
        standup_target_deg_[i] = kLegHomeDeg;
      } else {
        standup_target_deg_[i] += (err > 0.f ? step : -step);
        done = false;
      }
      ctrl_.leg_angle_deg[i] = standup_target_deg_[i];
    }
    for (uint8_t i = 0; i < kWheelNum; i++) {
      ctrl_.wheel_speed_dps[i] = 0.f;
    }
    if (++standup_ticks_ >= kStandUpMaxTicks) {
      done = true;  // 超时也放行, 避免卡死(舵机读数异常时)
    }
    if (done) {
      state_ = kRunning;
      policy_phase_ = false;
      prev_valid_ = false;
    }
    return;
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
  // 腿速用位置差分(训练时按此注入了 ±0.5rad/s 噪声); 首拍无历史则按 0
  for (uint8_t i = 0; i < kLegNum; i++) {
    obs_.leg_rate[i] =
        prev_valid_ ? (leg_pos[i] - prev_leg_pos_[i]) / kPolicyDt : 0.f;
    prev_leg_pos_[i] = leg_pos[i];
  }
  prev_valid_ = true;

  for (uint8_t i = 0; i < 3; i++) {
    obs_vec_[kRlObsGravity + i] = obs_.gravity_b[i];
  }
  obs_vec_[kRlObsPitchRate] = obs_.pitch_rate;
  for (uint8_t i = 0; i < kLegNum; i++) {
    obs_vec_[kRlObsLegPos + i] = leg_pos[i];
    obs_vec_[kRlObsLegVel + i] = obs_.leg_rate[i];
  }
  for (uint8_t i = 0; i < kWheelNum; i++) {
    obs_vec_[kRlObsWheelVel + i] = obs_.wheel_fwd_rate[i] * kWheelObsScale;
  }
  for (uint8_t i = 0; i < kRlNumAct; i++) {
    obs_vec_[kRlObsAction + i] = act_[i];  // 上一拍原始动作
  }
  obs_vec_[kRlObsCommand + 0] = cmd_.vx;
  obs_vec_[kRlObsCommand + 1] = cmd_.wz;
  obs_vec_[kRlObsCommand + 2] = cmd_.height;

  // 推理
  RlPolicyInfer(obs_vec_, act_);
  infer_us_ = (float)(NowUs() - t_begin);

  // 动作映射(与 env_cfg.py 的 PdVelocityAction / PdPositionAction 等价):
  //  轮: 目标转速 = a * 20 rad/s(前进为正), 再限幅到 ±122.4 rad/s
  //  腿: 目标内角 = 120 + 30 * a (deg), 限幅到 [90, 150]
  // 注: 真机舵机/轮电机自带位置环/速度环, 训练端的 kp/kd 是为了拟合真机响应,
  //     这里不再复算力矩, 直接下发目标值。
  for (uint8_t i = 0; i < kWheelNum; i++) {
    const float rads = Clamp(act_[kRlActWheel + i] * kWheelActScaleRads,
                             -kWheelMaxRads, kWheelMaxRads);
    ctrl_.wheel_speed_dps[i] = rads * kRadsToDps;
  }
  for (uint8_t i = 0; i < kLegNum; i++) {
    ctrl_.leg_angle_deg[i] =
        Clamp(kLegHomeDeg + kLegActScaleDeg * act_[kRlActLeg + i], kLegMinDeg,
              kLegMaxDeg);
  }
}

void MiniWheelLegged::ApplyControlVector() {
  for (uint8_t i = 0; i < kWheelNum; i++) {
    wheels_[i]->targetSpeed() = kWheelFwdSign[i] * ctrl_.wheel_speed_dps[i];
  }
  for (uint8_t i = 0; i < kLegNum; i++) {
    legs_[i]->target_angle_deg_ = ctrl_.leg_angle_deg[i];
  }
}
