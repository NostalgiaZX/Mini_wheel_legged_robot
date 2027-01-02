#pragma once
#include <cstdint>

// D56 single-frame actor, ELU 24-64-48-7, 100 Hz. Angles and rates in radians and rad/s.
// Legs RF, RB, LB, LF. Wheels R, L, positive forward.
constexpr uint8_t kRlNumObs = 24, kRlNumAct = 7;
enum RlObsOffset : uint8_t {
  kRlObsGravity = 0, kRlObsGyro = 3, kRlObsLegPos = 6, kRlObsLegVel = 10,
  kRlObsWheelVel = 14, kRlObsLevelGravity = 16, kRlObsLevelPos = 19,
  kRlObsLevelVel = 20, kRlObsCommand = 21
};
enum RlActOffset : uint8_t { kRlActLeg = 0, kRlActLevel = 4, kRlActWheel = 5 };

void RlPolicyInfer(const float obs[kRlNumObs], float act[kRlNumAct]);
float RlPolicySelfTest();
