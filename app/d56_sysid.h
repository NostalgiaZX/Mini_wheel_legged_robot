#pragma once
// Separate CMake build. No policy weights or inference in this mode.
#include "app/d56_control.h"

namespace sysid {
constexpr uint32_t kCount = 400;
constexpr uint32_t kMagic = 0x34444957;  // WID4, little endian
enum State : uint32_t { Waiting, Recording, Complete, Aborted };
struct Frame {
  uint32_t tick_ms;
  float obs[21];
  float action[7];
};
struct Capture {
  uint32_t magic;
  volatile uint32_t state;
  volatile uint32_t count;
  uint32_t period_ms;
  Frame frames[kCount];
};
static_assert(sizeof(Frame) == 116 && sizeof(Capture) == 46416, "WID4 layout");

// Experimental pitch/velocity feedback with two small multisine probes.
// Generate before filtering. Log normalized filtered commands. No platform bus writes.
inline void Generate(const float* obs, uint32_t index, float* a) {
  const float phase = 6.283185307f * .01f * index;
  const float common = 109.f + 2.f * sinf(.85f * phase);
  const float diff = sinf(1.5f * phase);
  for (int i = 0; i < 4; ++i)
    a[i] = (common + (i < 2 ? diff : -diff) - 120.f) / 30.f;
  a[4] = 0.f;
  const float mean_speed = 5.f * (obs[14] + obs[15]);
  const float feedback = 100.f * (obs[0] - .08f) + 12.f * obs[4] + 1.2f * mean_speed;
  const float probe = .75f * sinf(1.7f * phase) + .45f * sinf(3.1f * phase);
  a[5] = a[6] = d56::Clamp(feedback + probe, -18.f, 18.f) / 20.f;
}
}  // namespace sysid
