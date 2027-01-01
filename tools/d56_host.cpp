// Host-only wrapper for MuJoCo replay of the exported STM32 policy.
#include "app/rl_policy.h"
#include "app/servo.h"
#include "app/d56_control.h"

namespace {
servo* const policy_legs[] = {servos[2], servos[3], servos[1], servos[0]};
d56::Targets targets;
d56::SpeedPD pd[2];
}

extern "C" float reset_policy() {
  InitServoOffsets();
  targets = d56::Targets();
  for (auto& x : pd) x.valid = false;
  return RlPolicySelfTest();
}

extern "C" void step_policy(const float* obs, int infer, float* out) {
  if (infer) {
    float a[kRlNumAct];
    RlPolicyInfer(obs, a);
    targets.Update(a);
  }
  for (int i = 0; i < 4; ++i) out[i] = policy_legs[i]->Decode(policy_legs[i]->Encode(targets.leg_angle_deg[i]));
  for (int i = 0; i < 2; ++i)
    out[4+i] = pd[i].Step(targets.wheel_speed[i], obs[kRlObsWheelVel+i]*10.f);
}

extern "C" void quantize_legs(float* deg) {
  for (int i = 0; i < 4; ++i)
    deg[i] = policy_legs[i]->Decode(policy_legs[i]->Encode(deg[i]));
}
