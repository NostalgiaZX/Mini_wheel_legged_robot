# 广义动量观测器仿真

验证固件 `WheelLeggedChassis::UpdateMomentumObserver()`（`app/wheel_legged_chassis.cpp`）
的广义动量观测器（De Luca & Mattone, sensorless external-force estimation）。

> 本文件夹 `calc/momentum_observation/` 收纳这套算法的全部 MATLAB/Simulink 文件。

## 文件

| 文件 | 用途 |
|---|---|
| `momentum_observer_sim.m` | **纯 MATLAB** 定步长仿真，直接 `run` 即出图。推荐先跑这个。 |
| `build_momentum_observer_slx.m` | 程序化生成 Simulink 模型 `momentum_observer_model.slx` 并自动运行绘图。 |
| `plot_momentum_observer.m` | 绘制 Simulink 结果的辅助函数。 |
| `momentum_observer_model.slx` | 由 build 脚本生成的 Simulink 模型（可重新生成）。 |

> 参数与惯量表（`m_l/m_w`、legInertia）均硬编码在脚本内，与固件
> `national_gold` 参数一致，因此本文件夹可独立运行，不依赖外部 CSV。

## 快速开始

先切到本文件夹（或将其加入 MATLAB 路径）：
```matlab
cd calc/momentum_observation
```

### 方式一：纯 MATLAB（无需 Simulink）
```matlab
momentum_observer_sim
```
出三张图：径向力真值 vs 估计、摆动扭矩真值 vs 估计、腿长/角度跟踪；
命令行打印估计误差（观测器 vs 电机力取反的 RMS 对比）。

### 方式二：Simulink
```matlab
build_momentum_observer_slx        % 生成并打开 momentum_observer_model.slx, 自动运行绘图
sim('momentum_observer_model')     % 如需单独重跑；simout 写入 workspace
```
为最大化跨 MATLAB 版本健壮性，整个 plant+observer 闭环封装进**单个** MATLAB Function
block（`moSim`），用 Clock 驱动，双击可查看全部方程（与固件逐行一致）。

- 输出信号（Demux 6 路，顺序）：`[Fext_true; Fhat; Text_true; That; l; theta]`
- Scope 默认显示前两路（径向力真值 vs 估计）；`simout` 里含全部 6 路可自行绘图。

> 注意：Simulink 模型名为 `momentum_observer_model`，**故意与脚本 `momentum_observer_sim.m` 区分**，
> 否则同名会触发 "model is shadowing another name" 警告。

绘图示例（运行后）：
```matlab
d = simout.Data;  t = simout.Time;
subplot(2,1,1); plot(t,d(:,1),'k--',t,d(:,2),'r'); legend('F_{ext}真值','估计'); ylabel('N');
subplot(2,1,2); plot(t,d(:,3),'k--',t,d(:,4),'r'); legend('T_{ext}真值','估计'); ylabel('N·m'); xlabel('t');
```

## 模型与固件的对应关系

- 广义坐标 `q = [l, θ_l]`，虚拟力 `[F, T_h]`（与 VMC 的 `VirtualVector` 一致）
- 惯量矩阵 `M = diag(m_I, J(l))`
  - `m_I = m_w + m_l/4`（径向平动，偏心连杆）
  - `J(l) = I_leg(l) + m_w·l²`，`I_leg(l)` 查 `param/national_gold_legInertia.csv`
- 重力等效质量 `m_g = m_w + m_l/2`
- 观测器：`p = M q̇`，`r = K_O·(p − ∫(τ_app + Cᵀq̇ − G + r)dt)`，`r` 即外力估计
- 参数取 `national_gold`（`app/chassis_parameter/national_gold.h`）

## 注入的扰动（真值）

- 径向：`t∈[3,4]s` 加 40 N
- 摆动：`t∈[5,6]s` 加 3 N·m

同时腿在做 `l_ref/θ_ref` 正弦运动，用来检验**无外力时估计≈0**（不因自身运动误报）。

## 可调参数

- `obs.k_o_F / k_o_Th`（默认 20 rad/s）：观测带宽，越大越快越吵。改这里对应固件
  `MomentumObserver::k_o_F / k_o_Th`。
- 若要验证质量估计误差的影响：把 Plant 里的 `m_l/m_w` 与 Observer 里的错开，
  观察估计出现的稳态偏置——这正是固件里 `bias_` 自动纠偏要消除的量。

## 注意

`.slx` 是二进制包，无法手写，必须由 `build_momentum_observer_slx.m` 生成。
纯 MATLAB 版 (`momentum_observer_sim.m`) 不依赖 Simulink，是验证算法的最快路径。
