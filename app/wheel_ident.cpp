/**
 ******************************************************************************
 * @file    wheel_ident.cpp
 * @brief   G431 单轮速度系统辨识: 阶跃 + 多正弦 + 斜坡, RAM日志供GDB抓取
 * @note    仅 WHEEL_ID_MODE=1 时编译. 默认测G431 motor1(反馈0x201),
 *          若仅收到motor2反馈(0x202)则自动切换到motor2; 电机目标速度保持0;
 *          测试时建议把被测轮悬空或整车置于支架上.
 ******************************************************************************
 */

#include "debug_config.h"

#if WHEEL_ID_MODE

#include "app/wheel_ident.h"

#include <cmath>
#include <cstring>

#include "app/can_monitor.h"
#include "app/cpu_monitor.h"
#include "app/motor_monitor.h"
#include "cmsis_os.h"
#include "main.h"

extern G431MotorDriver g431_motor_driver;

// 日志约49KB，放入64KB CCM RAM，避免挤爆主SRAM
WheelIdLog wheel_id_log
    __attribute__((section(".ARM.__at_0x10000000")));

namespace {

constexpr uint32_t kSamplePeriodUs = 5000;  // 200Hz采样
constexpr uint32_t kCanTxPeriodUs = 2000;   // 500Hz CAN指令, 与canTask一致
constexpr float kPi = 3.14159265358979f;

// 安全限幅与激励参数(deg/s), 按实际测试需求调整
constexpr float kMaxAbsCmdDps = 600.f;
constexpr float kStepAmpDps = 300.f;
constexpr float kToneAmpDps = 60.f;  // 每音幅度, 峰值约220dps
constexpr float kRampAmpDps = 450.f;

// 多正弦激励: 与舵机辨识相同频点/低峰均比相位, 频率为0.5Hz整数倍
constexpr uint8_t kToneCount = 8;
constexpr float kToneFreqHz[kToneCount] = {0.5f, 1.0f, 1.5f, 2.0f,
                                           3.0f, 4.0f, 6.0f, 8.0f};
constexpr float kTonePhase[kToneCount] = {2.5959f, 3.5507f, 5.6023f, 2.1864f,
                                          2.7690f, 2.7524f, 5.4445f, 1.5377f};

uint8_t target_motor_id = kWheelIdMotorId;
uint32_t next_can_us = 0;

Motor* TargetWheel() {
  return (target_motor_id == 1) ? &g431_motor1 : &g431_motor2;
}

uint32_t NowUs() {
  static const uint32_t kDiv = HAL_RCC_GetHCLKFreq() / 1000000u;
  return (uint32_t)(cpuStatsGetCycles() / kDiv);
}

float ClampCmd(float cmd_dps) {
  if (cmd_dps > kMaxAbsCmdDps) return kMaxAbsCmdDps;
  if (cmd_dps < -kMaxAbsCmdDps) return -kMaxAbsCmdDps;
  return cmd_dps;
}

// 按2ms周期发送0x101, 与正常运行canTask节奏一致
void ServiceCan() {
  const uint32_t now = NowUs();
  if ((int32_t)(now - next_can_us) >= 0) {
    g431_motor_driver.canTxMsg(1);
    next_can_us += kCanTxPeriodUs;
    if ((int32_t)(now - next_can_us) >= 0) {
      next_can_us = now + kCanTxPeriodUs;
    }
  }
}

void WaitUntilWithCan(uint32_t t_us) {
  for (;;) {
    ServiceCan();
    if ((int32_t)(NowUs() - t_us) >= 0) {
      break;
    }
  }
}

void DelayWithCan(uint32_t ms) {
  WaitUntilWithCan(NowUs() + ms * 1000u);
}

WheelIdSegment* BeginSegment(uint8_t test_id, float amp_dps) {
  if (wheel_id_log.header.segment_count >= kWheelIdMaxSegments) {
    return nullptr;
  }
  WheelIdSegment* seg =
      &wheel_id_log.segments[wheel_id_log.header.segment_count++];
  seg->motor_id = target_motor_id;
  seg->test_id = test_id;
  seg->count = 0;
  seg->period_ms = (uint16_t)(kSamplePeriodUs / 1000);
  seg->amplitude_0p1dps = (int16_t)std::lroundf(amp_dps * 10.f);
  return seg;
}

// 更新速度指令 -> Motor::handle()换算目标RPM -> 记录指令与反馈
void SampleWheel(float cmd_dps, WheelIdSegment* seg) {
  if (seg == nullptr ||
      wheel_id_log.header.sample_count >= kWheelIdMaxSamples) {
    return;
  }
  Motor* w = TargetWheel();
  if (w->connect_.check() && w->mode_ == Motor::POWEROFF) {
    w->mode_ = Motor::WORKING;
  }
  w->targetSpeed() = ClampCmd(cmd_dps);
  allMotorsHandle();

  WheelIdSample* smp =
      &wheel_id_log.samples[wheel_id_log.header.sample_count];
  smp->t_us = NowUs();
  smp->target_dps = w->targetSpeed();
  smp->speed_dps = w->realSpeed();
  smp->target_rpm = w->targetRpm();

  wheel_id_log.header.sample_count++;
  seg->count++;
}

// 阶跃: 0(0~0.4s) -> +A(0.4~1.2s) -> -A(1.2~2.0s) -> 0(2.0~2.4s)
void RunStep(uint32_t samples, float amp_dps) {
  WheelIdSegment* seg = BeginSegment(0, amp_dps);
  const uint32_t t0 = NowUs();
  for (uint32_t n = 0; n < samples; n++) {
    WaitUntilWithCan(t0 + n * kSamplePeriodUs);
    const float t = (float)n * (kSamplePeriodUs * 1e-6f);
    float cmd = 0.f;
    if (t >= 0.4f && t < 1.2f) {
      cmd = amp_dps;
    } else if (t >= 1.2f && t < 2.0f) {
      cmd = -amp_dps;
    }
    SampleWheel(cmd, seg);
  }
}

// 多正弦: 各音幅度amp_per_tone(dps), 时长samples*5ms(应为2s整数倍)
void RunMultiSine(uint32_t samples, float amp_per_tone) {
  WheelIdSegment* seg = BeginSegment(1, amp_per_tone);
  const uint32_t t0 = NowUs();
  for (uint32_t n = 0; n < samples; n++) {
    WaitUntilWithCan(t0 + n * kSamplePeriodUs);
    const float t = (float)n * (kSamplePeriodUs * 1e-6f);
    float cmd = 0.f;
    for (uint8_t k = 0; k < kToneCount; k++) {
      cmd += amp_per_tone * sinf(2.f * kPi * kToneFreqHz[k] * t + kTonePhase[k]);
    }
    SampleWheel(cmd, seg);
  }
}

// 斜坡: 0 -> +A -> -A -> 0, 6s/1200点, 斜率±300dps/s
void RunRamp(uint32_t samples, float amp_dps) {
  WheelIdSegment* seg = BeginSegment(2, amp_dps);
  const uint32_t t0 = NowUs();
  const float total_s = (float)samples * (kSamplePeriodUs * 1e-6f);
  for (uint32_t n = 0; n < samples; n++) {
    WaitUntilWithCan(t0 + n * kSamplePeriodUs);
    const float t = (float)n * (kSamplePeriodUs * 1e-6f);
    float cmd;
    if (t < 0.25f * total_s) {
      cmd = amp_dps * (t / (0.25f * total_s));
    } else if (t < 0.75f * total_s) {
      cmd = amp_dps * (1.f - 2.f * (t - 0.25f * total_s) / (0.5f * total_s));
    } else {
      cmd = amp_dps * (-1.f + (t - 0.75f * total_s) / (0.25f * total_s));
    }
    SampleWheel(cmd, seg);
  }
}

// 目标归零并保持, 期间继续按500Hz发CAN帧
void HoldZero(uint32_t ms) {
  TargetWheel()->targetSpeed() = 0.f;
  allMotorsHandle();
  DelayWithCan(ms);
}

void WheelIdInit() {
  cpuStatsTimerInit();
  canFilterInit();
  allMotorsInit();
  g431_motor1.targetSpeed() = 0.f;
  g431_motor2.targetSpeed() = 0.f;

  bool connected = false;
  const uint32_t start = HAL_GetTick();
  while (HAL_GetTick() - start < 3000u) {
    ServiceCan();
    allMotorsHandle();
    const bool c1 = g431_motor1.connect_.check();
    const bool c2 = g431_motor2.connect_.check();
    if (c1 || c2) {
      if (c1 && c2) {
        target_motor_id = kWheelIdMotorId;
      } else {
        target_motor_id = c1 ? 1u : 2u;
      }
      connected = true;
      break;
    }
    osDelay(1);
  }
  Motor* w = TargetWheel();
  if (connected) {
    w->mode_ = Motor::WORKING;
  }
  wheel_id_log.header.motor_id = target_motor_id;
  wheel_id_log.header.connected = connected ? 1u : 0u;
  allMotorsHandle();
  DelayWithCan(300);
}

}  // namespace

void wheelIdentifyTask(void const* argument) {
  (void)argument;
  // CCM中的日志区不会被启动代码清零，任务开始时先清零
  std::memset(&wheel_id_log, 0, sizeof(wheel_id_log));
  wheel_id_log.header.magic = kWheelIdMagic;
  wheel_id_log.header.sample_period_us = kSamplePeriodUs;
  wheel_id_log.header.motor_id = kWheelIdMotorId;

  WheelIdInit();

  // 1) 阶跃 ±300dps, 480点/2.4s
  RunStep(480, kStepAmpDps);
  HoldZero(500);

  // 2) 多正弦 0.5~8Hz, 每音60dps(峰值约220dps), 1200点/6s
  RunMultiSine(1200, kToneAmpDps);
  HoldZero(500);

  // 3) 斜坡 0 -> +450 -> -450 -> 0dps, 1200点/6s
  RunRamp(1200, kRampAmpDps);
  HoldZero(300);

  wheel_id_log.header.done = 1;

  Motor* w = TargetWheel();
  for (;;) {
    w->targetSpeed() = 0.f;
    allMotorsHandle();
    g431_motor_driver.canTxMsg(1);
    osDelay(2);
  }
}

#endif  // WHEEL_ID_MODE
