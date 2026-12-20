/**
 ******************************************************************************
 * @file    wheel_ident.h
 * @brief   G431 单轮速度系统辨识: 采样日志与测试任务 (仅 WHEEL_ID_MODE=1 时生效)
 ******************************************************************************
 */

#ifndef WHEEL_IDENT_H
#define WHEEL_IDENT_H

#include <stdint.h>

#include "debug_config.h"

#if WHEEL_ID_MODE

// 日志容量: 3072点 x 16B ≈ 48KB RAM
// 阶跃480 + 多正弦1200 + 斜坡1200 = 2880点
constexpr uint32_t kWheelIdMaxSamples = 3072;
constexpr uint32_t kWheelIdMaxSegments = 4;
constexpr uint32_t kWheelIdMagic = 0x57494431u;  // "WID1"
constexpr uint8_t kWheelIdMotorId = 1;           // 默认优先电机1(反馈0x201)，仅检测到电机2(0x202)时自动切换

struct WheelIdSample {
  uint32_t t_us;       // 采样时刻(DWT)
  float target_dps;    // 目标轮速指令, deg/s
  float speed_dps;     // 反馈轮速 realSpeed(), deg/s
  float target_rpm;    // Motor::handle()换算后实际下发CAN的转速, RPM
};

struct WheelIdSegment {
  uint8_t motor_id;
  uint8_t test_id;  // 0=step 1=multisine 2=ramp
  uint16_t count;
  uint16_t period_ms;
  int16_t amplitude_0p1dps;  // 0.1 deg/s
};

struct WheelIdHeader {
  uint32_t magic;
  volatile uint32_t done;
  volatile uint32_t sample_count;
  volatile uint32_t segment_count;
  uint32_t sample_period_us;
  uint32_t motor_id;
  volatile uint32_t connected;  // 测试开始时是否收到轮电机反馈并进入WORKING
  uint32_t reserved;
};

struct WheelIdLog {
  WheelIdHeader header;
  WheelIdSegment segments[kWheelIdMaxSegments];
  WheelIdSample samples[kWheelIdMaxSamples];
};

extern WheelIdLog wheel_id_log;

void wheelIdentifyTask(void const* argument);

#endif  // WHEEL_ID_MODE

#endif  // WHEEL_IDENT_H
