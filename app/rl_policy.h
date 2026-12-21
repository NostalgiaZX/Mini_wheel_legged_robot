/**
 ******************************************************************************
 * @file    rl_policy.h
 * @brief   RL 策略前向推理(手写 MLP, 权重见 policy_weights.h)
 * @note    网络: obs(23) -> 归一化 -> 128 -> ELU -> 128 -> ELU -> act(6)
 *          与 mjlab 训练端 rsl_rl 的 actor 完全等价(含观测归一化)。
 *          策略训练频率 100Hz, 调用方必须按 10ms 周期调用, 不能按 5ms。
 ******************************************************************************
 */

#ifndef RL_POLICY_H
#define RL_POLICY_H

#include <cstdint>

constexpr uint8_t kRlNumObs = 23;
constexpr uint8_t kRlNumAct = 6;

/**
 * 观测向量布局, 必须与 rl/mini_wlr/env_cfg.py 的 actor 观测组逐项对齐:
 *  [0 : 3)  projected_gravity  机体系下的重力方向单位向量, 直立时≈(0,0,-1)
 *  [3 : 4)  pitch_rate         机体系绕 Y(指向左) 轴角速度, rad/s
 *  [4 : 8)  leg_pos            (五连杆内角 - 120°) 换算成 rad, 左侧取负
 *  [8 :12)  leg_vel            leg_pos 的时间导数, rad/s
 *  [12:14)  wheel_vel          轮速(前进为正) rad/s, 已乘观测缩放 0.1
 *  [14:20)  actions            上一拍策略原始输出(未经缩放)
 *  [20:23)  command            vx(m/s), wz(rad/s), height(m)
 * 腿相关的 4 元顺序固定为: 右前 / 右后 / 左后 / 左前
 * 轮相关的 2 元顺序固定为: 右 / 左
 */
enum RlObsOffset : uint8_t {
  kRlObsGravity = 0,
  kRlObsPitchRate = 3,
  kRlObsLegPos = 4,
  kRlObsLegVel = 8,
  kRlObsWheelVel = 12,
  kRlObsAction = 14,
  kRlObsCommand = 20,
};

/**
 * 动作向量布局(策略原始输出, 未裁剪):
 *  [0:2)  轮目标转速 / 20.0 (rad/s), 顺序 右 / 左, 正=前进
 *  [2:6)  腿目标内角, 内角(deg) = 120 + 30 * a, 顺序 右前/右后/左后/左前
 */
enum RlActOffset : uint8_t {
  kRlActWheel = 0,
  kRlActLeg = 2,
};

// 前向推理: obs -> act。纯函数, 无状态, 约 2.0 万次乘加。
void RlPolicyInfer(const float obs[kRlNumObs], float act[kRlNumAct]);

// 用导出的黄金向量校验推理数值, 返回最大绝对误差(期望 < 1e-3)。
// 仅在 RL_POLICY_SELFTEST 为 1 时有效, 否则恒返回 -1。
float RlPolicySelfTest(void);

#endif  // RL_POLICY_H
