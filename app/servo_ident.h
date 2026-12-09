/**
 ******************************************************************************
 * @file    servo_ident.h
 * @brief   ST3215 舵机系统辨识: 采样日志与测试任务 (仅 SERVO_ID_MODE=1 时生效)
 ******************************************************************************
 */

#ifndef SERVO_IDENT_H
#define SERVO_IDENT_H

#include <stdint.h>

#include "debug_config.h"

#if SERVO_ID_MODE

// 日志容量: 3072点 x 16B ≈ 48KB RAM (阶跃480 + 两段多正弦各1200)
constexpr uint32_t kServoIdMaxSamples = 3072;
constexpr uint32_t kServoIdMaxSegments = 4;
constexpr uint32_t kServoIdMagic = 0x53494431u;  // "SID1"

struct ServoIdSample {
  uint32_t t_cmd_us;  // 下发指令时刻(DWT)
  uint32_t t_fdb_us;  // 收到应答时刻(DWT)
  int16_t target_raw;
  uint16_t pos_raw;
  int16_t speed_raw;
  int16_t load_raw;
};

struct ServoIdSegment {
  uint8_t servo_id;
  uint8_t test_id;  // 0=step 1=chirp-large 2=chirp-small
  uint16_t count;
  uint16_t period_ms;
  int16_t amplitude_cdeg;  // 0.01deg
};

struct ServoIdHeader {
  uint32_t magic;
  volatile uint32_t done;
  volatile uint32_t sample_count;
  volatile uint32_t segment_count;
  uint32_t sample_period_us;
  uint32_t center_raw;
};

struct ServoIdLog {
  ServoIdHeader header;
  ServoIdSegment segments[kServoIdMaxSegments];
  ServoIdSample samples[kServoIdMaxSamples];
};

extern ServoIdLog servo_id_log;

void servoIdentifyTask(void const* argument);

#endif  // SERVO_ID_MODE

#endif  // SERVO_IDENT_H
