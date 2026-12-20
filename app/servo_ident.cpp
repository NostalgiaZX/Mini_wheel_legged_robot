/**
 ******************************************************************************
 * @file    servo_ident.cpp
 * @brief   ST3215 舵机系统辨识: 阶跃 + 多正弦 + 斜坡, 数据写入RAM日志供GDB抓取
 * @note    仅 SERVO_ID_MODE=1 时编译. 测试时舵机应脱开五连杆或带已知负载.
 *          命令/反馈均在控制数据角度坐标系(舵机target_angle_deg_/status_.angle),
 *          并使用servo自身的direction_/angle_offset_deg_与正常控制链路一致.
 ******************************************************************************
 */

#include "debug_config.h"

#if SERVO_ID_MODE

#include "app/servo_ident.h"

#include <cmath>
#include <cstring>

#include "app/cpu_monitor.h"
#include "app/servo.h"
#include "app/st3215.h"
#include "cmsis_os.h"
#include "main.h"
#include "usart.h"

// 日志约49KB，放入64KB CCM RAM，避免挤爆主SRAM
ServoIdLog servo_id_log
    __attribute__((section(".ARM.__at_0x10000000")));

namespace {

constexpr uint8_t kServoId = 1;                 // 被测舵机ID
constexpr uint32_t kSamplePeriodUs = 5000;      // 200Hz采样
constexpr uint32_t kReadTimeoutUs = 1000;       // 单次读应答超时(1M下应答约0.4ms)
constexpr float kPi = 3.14159265358979f;

// 控制数据角度范围: ID1为90~150deg, 辨识中位120deg
constexpr float kCenterDeg = (float)kServoIdCenterCdeg * 0.01f;
constexpr float kMinDeg = (float)kServoIdMinCdeg * 0.01f;
constexpr float kMaxDeg = (float)kServoIdMaxCdeg * 0.01f;

// 多正弦激励: 频率均为0.5Hz整数倍(周期2s), 整周期FFT无泄漏
// 相位为离线优化的低峰均比相位(crest≈1.84)
constexpr uint8_t kToneCount = 8;
constexpr float kToneFreqHz[kToneCount] = {0.5f, 1.0f, 1.5f, 2.0f,
                                           3.0f, 4.0f, 6.0f, 8.0f};
constexpr float kTonePhase[kToneCount] = {2.5959f, 3.5507f, 5.6023f, 2.1864f,
                                          2.7690f, 2.7524f, 5.4445f, 1.5377f};

servo* TargetServo() {
  for (uint8_t i = 0; i < SERVO_NUM; i++) {
    if (servos[i]->id_ == kServoId) {
      return servos[i];
    }
  }
  return nullptr;
}

uint32_t NowUs() {
  static const uint32_t kDiv = HAL_RCC_GetHCLKFreq() / 1000000u;
  return (uint32_t)(cpuStatsGetCycles() / kDiv);
}

void WaitUntil(uint32_t t_us) {
  while ((int32_t)(NowUs() - t_us) < 0) {
  }
}

void SendReadRequest() {
  uint8_t frame[8] = {0xFF, 0xFF, kServoId, 0x04, 0x02, 0x38, 0x08, 0x00};
  uint16_t sum = 0;
  for (uint8_t i = 2; i < 7; i++) {
    sum += frame[i];
  }
  frame[7] = (uint8_t)(~sum);
  st3215_send_frame(frame, sizeof(frame));
}

void CommandRaw(int16_t raw) {
  WriteServoRegister(kServoId, 0x2A, (uint16_t)raw, 2);
}

// 控制数据角度 -> 协议原始位置, 与st3215.cpp applyintensity()完全一致
int16_t ControlDegToRaw(float control_deg) {
  servo* s = TargetServo();
  if (s == nullptr) {
    return (int16_t)kServoCenterRaw;
  }
  const float raw_deg =
      (float)s->direction_ * control_deg - s->angle_offset_deg_;
  float raw = (float)kServoCenterRaw + raw_deg / kServoDegPerUnit;
  if (raw < 0.f) raw = 0.f;
  if (raw > 4094.f) raw = 4094.f;
  return (int16_t)std::lroundf(raw);
}

float ClampControlDeg(float deg) {
  if (deg < kMinDeg) return kMinDeg;
  if (deg > kMaxDeg) return kMaxDeg;
  return deg;
}

ServoIdSegment* BeginSegment(uint8_t test_id, float amp_deg) {
  if (servo_id_log.header.segment_count >= kServoIdMaxSegments) {
    return nullptr;
  }
  ServoIdSegment* seg =
      &servo_id_log.segments[servo_id_log.header.segment_count++];
  seg->servo_id = kServoId;
  seg->test_id = test_id;
  seg->count = 0;
  seg->period_ms = (uint16_t)(kSamplePeriodUs / 1000);
  seg->amplitude_cdeg = (int16_t)std::lroundf(amp_deg * 100.f);
  return seg;
}

// 下发目标控制角, 读一次反馈, 记录指令/应答时间戳
void SampleOnce(float target_deg, ServoIdSegment* seg) {
  if (seg == nullptr ||
      servo_id_log.header.sample_count >= kServoIdMaxSamples) {
    return;
  }
  target_deg = ClampControlDeg(target_deg);
  ServoIdSample* smp = &servo_id_log.samples[servo_id_log.header.sample_count];
  smp->t_cmd_us = NowUs();
  smp->target_cdeg = (int16_t)std::lroundf(target_deg * 100.f);
  CommandRaw(ControlDegToRaw(target_deg));

  servo* s = TargetServo();
  if (s == nullptr) {
    return;
  }
  s->status_.state = READING;
  SendReadRequest();

  const uint32_t t0 = NowUs();
  bool got = true;
  while (s->status_.state != IDLE) {
    if (NowUs() - t0 > kReadTimeoutUs) {
      servos_read_timeout();
      got = false;
      break;
    }
  }
  smp->t_fdb_us = NowUs();
  // 读超时用0xFFFF标记, 分析脚本会剔除该点
  if (got) {
    // status_.angle已是控制数据角度(与正常控制链路一致)
    int32_t pos = (int32_t)std::lroundf(s->status_.angle * 100.f);
    if (pos < 0) pos = 0;
    if (pos > 65534) pos = 65534;
    smp->pos_cdeg = (uint16_t)pos;
    smp->speed_raw = (int16_t)std::lroundf(
        s->status_.speed * (float)s->direction_ / kServoSpeedRpmPerUnit);
    smp->load_raw = (int16_t)s->status_.load;
  } else {
    smp->pos_cdeg = 0xFFFF;
    smp->speed_raw = 0;
    smp->load_raw = 0;
  }

  servo_id_log.header.sample_count++;
  seg->count++;
}

void SettleAtCenter(uint32_t ms) {
  CommandRaw(ControlDegToRaw(kCenterDeg));
  osDelay(ms);
}

// 阶跃: 中位(0~0.4s) -> +A(0.4~1.2s) -> -A(1.2~2.0s) -> 中位(2.0~2.4s)
void RunStep(uint32_t samples, float amp_deg) {
  ServoIdSegment* seg = BeginSegment(0, amp_deg);
  const uint32_t t0 = NowUs();
  for (uint32_t n = 0; n < samples; n++) {
    WaitUntil(t0 + n * kSamplePeriodUs);
    const float t = (float)n * (kSamplePeriodUs * 1e-6f);
    float cmd = 0.f;
    if (t >= 0.4f && t < 1.2f) {
      cmd = amp_deg;
    } else if (t >= 1.2f && t < 2.0f) {
      cmd = -amp_deg;
    }
    SampleOnce(kCenterDeg + cmd, seg);
  }
}

// 多正弦: 各音幅度amp_per_tone(deg), 时长samples*5ms(应为2s整数倍)
void RunMultiSine(uint32_t samples, float amp_per_tone, uint8_t test_id) {
  ServoIdSegment* seg = BeginSegment(test_id, amp_per_tone);
  const uint32_t t0 = NowUs();
  for (uint32_t n = 0; n < samples; n++) {
    WaitUntil(t0 + n * kSamplePeriodUs);
    const float t = (float)n * (kSamplePeriodUs * 1e-6f);
    float cmd = 0.f;
    for (uint8_t k = 0; k < kToneCount; k++) {
      cmd += amp_per_tone * sinf(2.f * kPi * kToneFreqHz[k] * t + kTonePhase[k]);
    }
    SampleOnce(kCenterDeg + cmd, seg);
  }
}

// 斜坡: 中位 -> +A -> -A -> 中位, 三段等斜率, 覆盖center±A范围
void RunRamp(uint32_t samples, float amp_deg) {
  ServoIdSegment* seg = BeginSegment(3, amp_deg);
  const uint32_t t0 = NowUs();
  for (uint32_t n = 0; n < samples; n++) {
    WaitUntil(t0 + n * kSamplePeriodUs);
    const float phase = (float)n / (float)samples;
    float rel;
    if (phase < 0.25f) {
      rel = amp_deg * (phase / 0.25f);
    } else if (phase < 0.75f) {
      rel = amp_deg * (1.f - 2.f * (phase - 0.25f) / 0.5f);
    } else {
      rel = amp_deg * (-1.f + (phase - 0.75f) / 0.25f);
    }
    SampleOnce(kCenterDeg + rel, seg);
  }
}

void ServoIdInit() {
  InitServoOffsets();
  HAL_UART_Receive_IT(&huart6, &ptrread, 1);
  cpuStatsTimerInit();
  osDelay(50);

  servo* s = TargetServo();
  if (s != nullptr) {
    servo_id_log.header.direction = s->direction_;
    servo_id_log.header.servo_id = s->id_;
    servo_id_log.header.offset_cdeg =
        (int32_t)std::lroundf(s->angle_offset_deg_ * 100.f);
  }

  // 应答级别0: 只有读/PING应答, 写目标位置不再回ACK, 避免污染逐点读
  WriteServoRegister(kServoId, 8, 0, 1);
  WriteServoRegister(kServoId, 33, 0, 1);  // 运行模式: 0=位置伺服
  WriteServoRegister(kServoId, 40, 1, 1);  // 扭矩使能
  CommandRaw(ControlDegToRaw(kCenterDeg));
  osDelay(300);
}

}  // namespace

void servoIdentifyTask(void const* argument) {
  (void)argument;
  // CCM中的日志区不会被启动代码清零，任务开始时先清零
  std::memset(&servo_id_log, 0, sizeof(servo_id_log));
  servo_id_log.header.magic = kServoIdMagic;
  servo_id_log.header.sample_period_us = kSamplePeriodUs;
  servo_id_log.header.center_cdeg = kServoIdCenterCdeg;
  servo_id_log.header.min_cdeg = kServoIdMinCdeg;
  servo_id_log.header.max_cdeg = kServoIdMaxCdeg;

  ServoIdInit();

  // 1) 阶跃 ±10deg, 480点/2.4s
  RunStep(480, 10.f);
  SettleAtCenter(300);

  // 2) 多正弦 0.5~8Hz, 每音1.5deg(峰值约5.5deg), 1000点/5s
  RunMultiSine(1000, 1.5f, 1);
  SettleAtCenter(300);

  // 3) 多正弦 0.5~8Hz, 每音0.5deg(峰值约1.8deg), 1000点/5s
  RunMultiSine(1000, 0.5f, 2);
  SettleAtCenter(300);

  // 4) 斜坡 中位120 -> 150 -> 90 -> 120deg, 560点/2.8s
  RunRamp(560, 30.f);
  CommandRaw(ControlDegToRaw(kCenterDeg));
  servo_id_log.header.done = 1;

  for (;;) {
    osDelay(1000);
  }
}

#endif  // SERVO_ID_MODE
