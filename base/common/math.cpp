/**
 ******************************************************************************
 * @file    math.cpp/h
 * @brief   General math utils. 常用数学工具函数
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "math.h"

#include <cmath>

namespace {
constexpr float kPi = 3.14159265358979323846f;
}

// [min, max]
float math::limit(const float val, const float min, const float max) {
  if (min > max) {
    return val;
  }
  if (val < min) {
    return min;
  }
  if (val > max) {
    return max;
  }
  return val;
}

// [min, +infinity)
float math::limitMin(const float val, const float min) {
  if (val < min) {
    return min;
  }
  return val;
}

// (+infinity, max]
float math::limitMax(const float val, const float max) {
  if (val > max) {
    return max;
  }
  return val;
}

// [-max, max]
float math::limitAbs(const float val, const float max) {
  return limit(val, -max, max);
}

// [mid-range, mid+range]
float math::limitAround(const float val, const float mid, const float range) {
  return limit(val, mid - range, mid + range);
}

// Get sign of value
// 符号
float math::sign(const float& val) {
  if (val > 0)
    return 1;
  else if (val < 0)
    return -1;
  return 0;
}

// Voop limitation
// 循环限幅
float math::loopLimit(float val, const float& min, const float& max) {
  if (min >= max)
    return val;
  if (val > max) {
    while (val > max)
      val -= (max - min);
  } else if (val < min) {
    while (val < min)
      val += (max - min);
  }
  return val;
}

// Dead band
// 死区
float math::deadBand(float val, const float& min, const float& max) {
  if (val < max && val > min) {
    val = 0;
  }
  return val;
}

// Angle unit conversion
// 角度单位换算
float math::rad2deg(const float& angle) {
  return angle * 57.2957795f;
}

float math::deg2rad(const float& angle) {
  return angle * 0.01745329f;
}

float math::ecd2deg(const float& ecd, const float& ecd_range) {
  return ecd * 360.f / ecd_range;
}

float math::ecd2rad(const float& ecd, const float& ecd_range) {
  return ecd * 2.f * kPi / ecd_range;
}

// Rotational speed unit conversion(rpm-revolution/min, radps-rad/s, dps-°/s)
// 角速度单位换算(rpm-转/min, radps-rad/s, dps-°/s)
float math::rpm2radps(const float& w) {
  return w * 0.10471976f;
}

float math::radps2rpm(const float& w) {
  return w * 9.54929658f;
}

float math::radps2dps(const float& w) {
  return w * 57.2957795f;
}

float math::dps2radps(const float& w) {
  return w * 0.01745329f;
}

float math::rpm2dps(const float& w) {
  return w * 6.f;
}

float math::dps2rpm(const float& w) {
  return w * 0.16666667f;
}

// Angle normalization(rad->[-PI,PI], deg->[-180,180])
// 角度规范化(rad->[-PI,PI], deg->[-180,180])
float math::radNormalizePI(const float& angle) {
  return math::loopLimit(angle, -kPi, kPi);
}

float math::degNormalize180(const float& angle) {
  return math::loopLimit(angle, -180.f, 180.f);
}

float math::degNormalize180withratio(const float& angle,const float& ratio) {
  return math::loopLimit(angle, -180.f/fabs(ratio), 180.f/fabs(ratio));
}
// 检查float是否为NaN或Inf
// ref: "Armv7-M Architecture Reference Manual", version: E.e, page: A2-40.
//
// | 31 | 30...23 | 22...0 |
// |  s |   exp   |  frac  |
//
// if exponent == 0xFF
//     if fraction == 0
//         if s == 0
//             return +inf;
//         if s == 1
//             return -inf;
//     if fraction != 0:
//          return NaN;
bool math::isNanOrInf(const float* ptr) {
  uint32_t val = *((uint32_t*)ptr);
  uint32_t exponent = (val >> 23) & 0xFF;
  return exponent == 0xFF;
}

float math::round(const float& val){
  float remainder = val;
  while (remainder > 0.5f||remainder <= -0.5f) {
    if (remainder > 0.5f) {remainder = remainder - 1.0f;}
    else if (remainder <= -0.5f) {remainder = remainder + 1.0f;}
  }
  return val - remainder;
}
