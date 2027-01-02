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
// Apply once at 100 Hz. Keep the velocity loop independent of the servo slew rate.
constexpr float kMaxServoStepDeg = .95f;
inline void FilterPosition(float& state, float target) {
  state += Clamp(.35f * (target - state), -kMaxServoStepDeg, kMaxServoStepDeg);
}
struct Targets {
  float leg_angle_deg[4] = {120.f, 120.f, 120.f, 120.f};
  float level_angle_deg = 0.f;
  float wheel_speed[2] = {};
  // World model v4 consumes normalized setpoints after saturation, EMA and slew.
  void Normalized(float* out) const {
    for (int i = 0; i < 4; ++i) out[kRlActLeg + i] = (leg_angle_deg[i] - 120.f) / 30.f;
    out[kRlActLevel] = level_angle_deg * kRad / .463035850554f;
    for (int i = 0; i < 2; ++i) out[kRlActWheel + i] = wheel_speed[i] / 20.f;
  }
  void Update(const float* a) {
    for (int i = 0; i < 4; ++i)
      FilterPosition(leg_angle_deg[i], LegDeg(a[kRlActLeg + i]));
    FilterPosition(level_angle_deg, LevelDeg(a[kRlActLevel]));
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
