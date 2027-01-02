/**
 ******************************************************************************
 * @file    rl_policy.cpp
 * @brief   RL 策略前向推理实现
 ******************************************************************************
 */

#include "app/rl_policy.h"

#include <cmath>
#include "app/d56_control.h"

#include "app/policy_weights.h"

#ifndef RL_POLICY_SELFTEST
#define RL_POLICY_SELFTEST 1
#endif

#if RL_POLICY_SELFTEST
#include "app/policy_golden.h"
#endif

static_assert(D56_POLICY_LAYOUT == 3, "Expected D56 servo-first smooth PD");
static_assert(POLICY_N_H1 == 64 && POLICY_N_H2 == 48, "Expected compact actor");
static_assert(POLICY_N_OBS == kRlNumObs, "权重头文件与 rl_policy.h 的观测维度不一致");
static_assert(POLICY_N_ACT == kRlNumAct, "权重头文件与 rl_policy.h 的动作维度不一致");

namespace {

// ELU(alpha=1): x>0 ? x : e^x - 1。用 expm1f 保证 x 接近 0 时的精度。
inline float Elu(float x) {
  return x > 0.f ? x : expm1f(x);
}

// y = W @ x + b, W 为行优先的 [n_out][n_in]
template <uint16_t kNumIn, uint16_t kNumOut>
void Dense(const float (&w)[kNumOut][kNumIn], const float (&b)[kNumOut],
           const float* x, float* y, bool activate) {
  for (uint16_t i = 0; i < kNumOut; i++) {
    const float* row = w[i];
    float acc = b[i];
    for (uint16_t j = 0; j < kNumIn; j++) {
      acc += row[j] * x[j];
    }
    y[i] = activate ? Elu(acc) : acc;
  }
}

}  // namespace

void RlPolicyInfer(const float obs[kRlNumObs], float act[kRlNumAct]) {
  // 1) 观测归一化: (x - mean) * inv_std, inv_std 已含 rsl_rl 的 eps=1e-2
  float x[POLICY_N_OBS];
  for (uint8_t i = 0; i < POLICY_N_OBS; i++) {
    x[i] = (obs[i] - kPolicyObsMean[i]) * kPolicyObsInvStd[i];
  }

  // 2) 两层隐藏层 + 线性输出层
  float h1[POLICY_N_H1];
  float h2[POLICY_N_H2];
  Dense(kPolicyW1, kPolicyB1, x, h1, true);
  Dense(kPolicyW2, kPolicyB2, h1, h2, true);
  Dense(kPolicyW3, kPolicyB3, h2, act, false);
}

float RlPolicySelfTest(void) {
#if RL_POLICY_SELFTEST
  float max_err = 0.f;
  for (uint8_t k = 0; k < POLICY_N_GOLDEN; k++) {
    float act[kRlNumAct];
    RlPolicyInfer(kGoldenObs[k], act);
    for (uint8_t i = 0; i < kRlNumAct; i++) {
      const float err = fabsf(act[i] - kGoldenAct[k][i]);
      if (!d56::Finite(err)) return 1.f;
      if (err > max_err) {
        max_err = err;
      }
    }
  }
  return max_err;
#else
  return -1.f;
#endif
}
