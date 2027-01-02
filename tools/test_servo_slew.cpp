// Host test: g++ -std=c++11 -I. tools/test_servo_slew.cpp app/servo.cpp -o /tmp/test_slew
#include "app/d56_control.h"
#include "app/servo.h"
#include <cassert>
#include <cstdlib>
#include <cstdio>

int main() {
  InitServoOffsets();
  servo* legs[] = {servos[2], servos[3], servos[1], servos[0]};
  d56::Targets targets;
  int largest = 0;
  for (int step = 0; step < 3000; ++step) {
    const float v = (step / 75) % 2 ? -2.f : 2.f;
    const float action[] = {v, -v, v, -v, v, v, -v};
    const auto last = targets;
    targets.Update(action);
    float normalized[7];
    targets.Normalized(normalized);
    for (int j = 0; j < 4; ++j) {
      const float angle = targets.leg_angle_deg[j];
      assert(fabsf(angle - last.leg_angle_deg[j]) <= .95002f);
      assert(angle >= 90 && angle <= 150);
      assert(fabsf(120 + 30 * normalized[j] - angle) < .0001f);
      const int delta = abs(legs[j]->Encode(angle)-legs[j]->Encode(last.leg_angle_deg[j]));
      if (delta > largest) largest = delta;
      assert(delta <= 11);
    }
    assert(fabsf(targets.level_angle_deg-last.level_angle_deg) <= .95002f);
    if (!step) {
      assert(fabsf(targets.leg_angle_deg[0]-120.95f) < .0001f);
      assert(targets.wheel_speed[0] == 17.f && targets.wheel_speed[1] == -17.f);
    }
  }
  printf("3000 steps OK, max encoder change %d counts\n", largest);
}
