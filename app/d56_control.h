#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include "app/rl_policy.h"

namespace d56 {
constexpr float kRad = 0.01745329252f;
inline bool Finite(float value) {
  // The firmware Release build uses -Ofast.
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}
inline float Clamp(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}
inline float LegDeg(float a) {
  return Clamp(120.f + 30.f * a, 90.f, 90.f + 1.047f / kRad);
}
inline float LevelDeg(float a) {
  return Clamp(.463035850554f * a, -.442615498306f, .463035850554f) / kRad;
}
inline float WheelTarget(float a) {
  return 20.f * Clamp(a, -1.f, 1.f);
}
inline void Filter(float& state, float target, float alpha) {
  state += alpha * (target - state);
}
// Saturate first, then update exactly once per 100 Hz inference.
struct Targets {
  float leg_angle_deg[4] = {120.f, 120.f, 120.f, 120.f};
  float level_angle_deg = 0.f;
  float wheel_speed[2] = {};
  void Update(const float* a) {
    for (int i = 0; i < 4; ++i)
      Filter(leg_angle_deg[i], LegDeg(a[kRlActLeg + i]), .35f);
    Filter(level_angle_deg, LevelDeg(a[kRlActLevel]), .35f);
    for (int i = 0; i < 2; ++i)
      Filter(wheel_speed[i], WheelTarget(a[kRlActWheel + i]), .85f);
  }
};
struct SpeedPD {
  float previous = 0.f;
  bool valid = false;
  float Step(float target, float measured) {
    const float accel = valid ? (measured - previous) / .005f : 0.f;
    previous = measured;
    valid = true;
    return Clamp(.004f * (target - measured) - .000005f * accel, -.1562f, .1562f);
  }
};
}  // namespace d56
