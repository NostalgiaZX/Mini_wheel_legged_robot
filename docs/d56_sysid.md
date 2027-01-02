# D56 实机系统辨识

目标是用同一台车的多段观测和控制记录，估计一组能解释运动的物理参数。**先在电脑上跑示例，再决定是否进行有动力的采集。** 这套固件和采集流程尚未上板验证。下文的命令均从 `mini_wheel_legged_rl` 分支根目录运行。

当前限速版使用 **WID4**，记录平滑和限速后、编码前的目标。第 1 节保留旧 WID3 示例，演示离线工具。新采集请按第 5 节传入 v4 模型，两种格式不可混用。

## 1. 先用仿真日志跑通

电脑只需要 Python、NumPy 和 PyTorch，CPU 即可。仓库附带从 D56 `model_4999.pt` 提取的 [前向模型](../tools/sysid/d56_v3_4999.npz)。没有 Actor、Critic、逆网络、优化器，也不需要安装 mjlab。测试环境为 Python 3.11、NumPy 2.4.6、PyTorch 2.15.0。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install numpy torch
python tools/sysid/test_identify.py
mkdir -p sysid_runs
python tools/sysid/identify.py tools/sysid/examples/sim_A.wid3 \
  tools/sysid/examples/sim_B.wid3 -o sysid_runs/example.json
```

两份示例来自主机上运行的采集控制代码和 MuJoCo D56，起始俯仰分别为 0 和 0.05 rad。板端 HAL、总线和传感器由模拟输入替代。**示例不是真机实测。** 每份 400 帧，第一份拟合，第二份独立验证。默认设置下每段有 383 个窗口。验证集的鲁棒损失应约从 0.000492 降至 0.000262。浮点结果可能略有差异。

| 参数 | 仿真设定 | 示例估计约值 | 怎么解读 |
| --- | ---: | ---: | --- |
| 腿组 Kp | 0.84 | 0.715 | 估计偏低 |
| 腿组 Kd | 0.10 | 0.149 | 靠近上界 |
| 舵机等效延迟 | 70 ms | 71.1 ms | 在这两段数据上接近设定 |
| 轮速 Kp | 0.004 | 0.00362 | 靠近下界 |
| 轮端等效延迟 | 2 ms | 2.97 ms | 靠近上界，短于采样周期 |

这说明即使验证误差变小，多个错误的参数仍可能互相补偿。不要把表中的候选值直接写入固件。

## 2. 采集前先确认控制接口

本仓库采用 **单独的采集构建**。默认的 RL 构建保持原样。采集构建不链接 `rl_policy.cpp`，不调用神经网络。上位机离线拟合才使用前向 World Model。训练权重来自 PPO 采样分布，新的激励轨迹可能超出其经验范围。

原 PID 分支直接输出轮力矩，更新周期和控制律与 D56 v4 训练环境不同。把 PID 的力矩、电流或轮速反馈填入动作列会改变输入的物理含义，不能直接传给这个工具。

采集构建使用[独立的非学习控制器](../app/d56_sysid.h)。它以俯仰重力分量、俯仰角速度和平均轮速做反馈，叠加多正弦激励。它与已在实车跑通的原 PID 分支有区别，需要单独验证。

- 100 Hz 记录动作前状态并产生四个腿位置、零平台动作和两路轮速目标。四腿内角以 109° 为中心，公共激励 ±2°、左右差动 ±1°，频率分别为 0.85、1.5 Hz。轮速叠加 1.7 和 3.1 Hz 的激励，合成目标限幅 ±18 rad/s。
- 与 v4 训练一致，腿目标新值权重 0.35，每 10 ms 最多变化 0.95°。轮速权重仍为 0.85。STM32 每 5 ms 执行一次速度 PD，Kp 为 0.004，Kd 为 0.000005，单轮力矩限制为 ±0.1562 N·m。CAN 和电机任务周期 1 ms，舵机总线 5 ms。
- 默认右轮 ID3、左轮 ID1，若指定 D56_PID_2C7D355=ON 则为右轮 ID1、左轮 ID3，反馈已归一化为前进为正。腿按 RF/RB/LB/LF 排列，舵机 ID 为 4/3/2/1。平台必须相对车身固定在零位，本模式不向平台电机发送指令。

## 3. 编译采集固件

使用 CMake、Ninja 和 ARM GNU 工具链。单独的目录可以避免误用默认平衡版本。

```bash
cmake -S . -B build-sysid -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DD56_SYSID=ON
cmake --build build-sysid
arm-none-eabi-nm -C build-sysid/Wheel-Legged-Robot-2026.elf | grep -E 'sysid_request|d56_capture|RlPolicyInfer'
```

应看到 `sysid_request` 和 `d56_capture`，没有 `RlPolicyInfer`。本次 F407 交叉编译 RAM 114808 B、Flash 152528 B。用同一次构建的 ELF 调试，不能套用别的 ELF 的 RAM 地址。原 Keil 工程没有启用此 CMake 选项。

## 4. 记录两次实机数据

**采集模式会主动驱动车轮和腿，上电先读角度再缓慢回到 120°。采满、取消或故障时轮力矩清零，车会失去主动平衡，腿保持最后的目标。** 使用可在车体倾倒时承重的防跌落保护，留出移动空间，准备独立断电手段。先在无驱动功率条件下核对板卡、反馈方向、急停和日志状态。悬空、夹紧或有人扶着时只做接口检查，此类数据不能用于辨识自由落地模型的质量和摩擦。没有可靠保护时只做第 1 节的离线验证。

1. 用已有的 STM32 烧录流程下载采集版。连接调试器，使用支持运行时内存读写的监视窗口查看 `d56_capture.state`、`d56_capture.count`、`sysid_request`。初始为 0、0、0。不要对正在运动的板子下断点、暂停内核或用 GDB 监视点停机。
2. 确认传感器安装与原固件一致、平台固定、地面平整、角度和轮速反馈有效。起始要求为重力投影 |gx| ≤ 0.12、|gy| ≤ 0.06，|俯仰角速度| ≤ 0.5 rad/s，单轮 |转速| ≤ 1 rad/s。姿态不满足、轮电机未就绪或腿反馈超过 50 ms 等情况会拒绝启动。
3. 具备保护后，运行中将 `sysid_request` 写为 1，单次记录约 4 秒。状态 1 表示采集中。写 0 可请求软件停止。过倾、轮速超过 20 rad/s、控制超时、反馈故障等会中止。软件保护不能替代硬件断电。不要靠反复写 1 强制绕过拒绝条件。
4. 状态 2 且 count 为 400 表示完成，状态 3 表示中止。确认车已被保护装置支撑、执行器动力已隔离并保留 MCU 供电，再停止内核读 RAM。**不要先复位、断 MCU 电或重新烧录。** 中止数据不可用于拟合。
5. 通过现有 GDB server 连接同一块板。下面以已启动的 OpenOCD、本机端口 3333 为例。若已在调试会话中，只需在项目根目录执行 `source tools/sysid/dump.gdb`。脚本只读完成的缓冲区，不负责启动采集。

```bash
mkdir -p sysid_runs
arm-none-eabi-gdb build-sysid/Wheel-Legged-Robot-2026.elf
```

```gdb
target extended-remote localhost:3333
p d56_capture.state
p d56_capture.count
source tools/sysid/dump.gdb
```

确认有本次的 `Wrote d56_capture.bin` 提示，文件为 46416 B。脚本拒绝导出时可能还留有上次文件。保存为独立的运行记录后才能复位。GDB 连接方式随探针而异，参见 [OpenOCD 指令说明](https://openocd.org/doc/html/General-Commands.html)。

```bash
mv d56_capture.bin sysid_runs/run_A.wid4
```

6. 每次复位只采一段。保持同一负载、地面和控制参数重新采集，第二段另存为 `sysid_runs/run_B.wid4`。对有碰撞、手扶、保护绳受力的片段直接弃用，或在 NPZ 中逐帧标记。建议分别记录电压、负载、轮胎状态和版本。不同工况分开拟合。

## 5. 估计与复核

```bash
python tools/sysid/identify.py --model tools/sysid/d56_slew_4999.npz sysid_runs/run_A.wid4 sysid_runs/run_B.wid4 \
  -o sysid_runs/fit.json
```

给两段以上日志时最后一段只做验证，前面的数据按段切窗再合并。只有一段时先按时间切分 80% / 20%，再分别构造窗口，不跨边界。单段只能作初筛。默认只拟合腿组 Kp/Kd、舵机延迟、轮速 Kp 和轮端延迟。其余参数固定在训练区间中点。以下示例固定已知的软件轮速增益，查看对结果的影响。

```bash
python tools/sysid/identify.py --model tools/sysid/d56_slew_4999.npz sysid_runs/run_A.wid4 sysid_runs/run_B.wid4 \
  --fit legs_kp legs_kd servo_delay_ms --fixed wheel_kp=0.004 \
  -o sysid_runs/legs.json
```

质量和质心应优先用称重和装配数据约束。`base_mass_kg` 只代表 base_body，不能填整车总重。要探索载荷变化，可在同一载荷的多次记录上运行以下命令，并在不同已知载荷下复测趋势。

```bash
python tools/sysid/identify.py --model tools/sysid/d56_slew_4999.npz sysid_runs/run_A.wid4 sysid_runs/run_B.wid4 \
  --fit base_mass_kg com_x_m --fixed wheel_kp=0.004 -o sysid_runs/body.json
```

| 可选参数 | 单位或含义 |
| --- | --- |
| base_mass_kg、com_x_m、com_y_m、com_z_m | 底盘质量 kg、机体系质心 m |
| legs_kp、legs_kd | 四腿共享的等效位置环刚度 N·m/rad 和阻尼 N·m·s/rad |
| bias_rf_rad、bias_rb_rad、bias_lb_rad、bias_lf_rad | 关节坐标下零偏 rad |
| wheel_kp | 轮速环等效增益 N·m·s/rad，受实际扭矩常数影响 |
| servo_delay_ms、wheel_delay_ms | 等效延迟 ms，包含模型未分离的动态影响 |
| friction_right、friction_left | 地面接触摩擦系数，需要额外的滑移证据 |

在附带的模拟日志上，单独放开质量和纵向质心时，名义为 1 kg 的底盘会拟合到约 1.21 kg，尽管验证损失仍有改善。这组短激励不能单独替代称重。

平台增益不开放拟合。对每一个拟合参数，查看 `parameters` 下的 `candidate`、`bounds`、`sigma_uncalibrated`、`flags` 和 `coupled`。固定值列在 `fixed`。交换 A、B 再做一次拟合，检查候选值是否稳定。没有标记也不等于准确。

- `validation.fit` 应稳定低于 `validation.midpoint`。没有改善会标记 `no_validation_gain`。对同一工况比较，不能把不同数据集上的绝对损失直接当作参数精度。
- `near_bound` 表示落入训练范围最外侧 5%。`weak_curvature`、`coupled` 分别提示局部曲率弱或参数耦合。减少同时拟合的项目，再用独立信息固定已知项。
- `weak_*_excitation` 和 `weak_*_motion` 提示指令或反馈变化小。默认左右轮激励相同，缺少差动和滑移证据时不要采信独立轮胎摩擦估计。
- `sub_sample_delay` 提示 1–3 ms 小于 10 ms 采样周期。若要标定电流环，需独立高频记录 CAN 指令和实际反馈时刻。不能把脚本结果当成直接测得的电流环延迟。
- 工具不写回控制器、不自动收窄域随机化。若模型对新硬件存在系统偏差，应补采数据并验证或重训前向模型。

## 6. 如何使用其他控制器的日志

以下说明对应 D56 v4 接口的时间序列。用 `numpy.savez` 写入以下字段，传给相同脚本。文件后缀为 `.npz`。

| 字段 | 格式 |
| --- | --- |
| policy_layout、dt_s | 标量 4、0.01 |
| time_s | N 个秒时间戳 |
| obs | N×21，或 N×24 仅使用前 21 维。禁止先做网络归一化 |
| action_applied | N×7，当前观测之后、平滑和限速后的归一化目标 |
| done、disturbed | 可选 N 个布尔值，复位、碰撞、外力或人工干预时为真 |

观测按顺序为机体系重力单位向量 3、三轴角速度 3、相对 120° 的腿角 4、腿角速度 4（当前采集固件读取舵机速度寄存器，旧日志使用差分）、前向轮速乘 0.1 共 2、重复的底盘重力 3、零平台角和角速度 2。腿角公式为 `[+1,+1,-1,-1] × (内角度数−120) × π/180`。速度以 rad/s 计。轮顺序为右、左。用滤波限速后的目标计算，动作前四列为 `(目标内角度数−120)/30`，第 5 列为零，最后两列为前向目标角速度除以 20。还需匹配上述平滑、速度 PD 和执行周期。WID3 旧模型仍读取平滑前的 action_raw，禁止直接改版本号。

板端 WID4 用小端 4 个 uint32 存魔数 0x34444957、状态、帧数和周期 ms。每帧包含 uint32 毫秒时间戳、21 个 float32 观测和 7 个 float32 动作。脚本排除跨越复位、干预、丢帧或周期偏差大于 1 ms 的窗口，丢弃首个差分样本，拒绝未完成日志和静止指令。

## 7. 论文方法与本实现的区别

参考 Chen 等人的 [World-Model-Based System Identification and Adaptive Humanoid Control](https://arxiv.org/abs/2612.25700v1) 第 III 节式 (1)–(4)。冻结模型，重放记录动作，使用有界参数和 Adam 最小化多步预测残差。这里使用已有模型的 12 帧历史和 16 帧动作，直接预测后 5 帧，整窗 17 帧，跨度 160 ms。没有递归展开单步模型。只比较 16 个真实传感器通道，沿用训练缩放，每个预测步的归一化均方误差 e 进入 `0.05 × log(1 + e/0.05)`。

从训练区间中点初始化，在 [0,1] 内用 sigmoid 优化。每隔 17 个有效窗口取样计算残差雅可比和完整 Gauss–Newton 矩阵，按通道残差方差加权，从 `(H/κ² + 12I)⁻¹` 得到局部尺度。默认 `--kappa 1`。论文还用带真值的仿真轨迹校准温度与覆盖率，本项目没有完成这项校准，也没有做固定参考轨迹长度归一化。该尺度仅供诊断，不能解释成置信区间。

需要从另一个可信的同结构 v3 或 v4 检查点重新提取模型时，使用 `python tools/sysid/export_world.py model_4999.pt new_world.npz`，再通过 `--model new_world.npz` 指定。导出程序会反序列化完整训练检查点，只用于自己信任的文件。正常辨识只读取不允许 pickle 的 NPZ 和原始记录。

## 单帧紧凑版模型

`tools/sysid/d56_compact_4999.npz` 单独保存新训练的前向动力学模型。用 `--model tools/sysid/d56_compact_4999.npz` 选择。基础示例默认保留原模型，便于复核旧日志。两个模型的数值范围不同，脚本读取各自的 center 和 radius，避免套用旧边界。

新 Actor 每次仅使用一帧。辨识模型仍保留 12 帧历史、16 帧动作、17 个参数和 5 步预测。训练时实取每个环境的底盘质量、质心、摩擦、等效增益、零偏及延迟，去掉跨复位和外力窗口。每十个环境留出一个，单独计算验证指标。固定零位平台没有独立反馈，不对平台参数做真机估计。

| 参数 | 本轮仿真先验 |
| --- | --- |
| 底盘质量 | 1 kg，乘 exp(−0.12) 至 exp(0.12) |
| 质心 XYZ | (−11.58, −0.046, 28.63) mm，每轴 ±8 mm |
| 两轮摩擦 | 0.65–1.35 |
| 腿组和平台位置 Kp、Kd | 0.84、0.10，各 ±20% |
| 舵机延迟与腿零偏 | 50–90 ms、±0.02 rad |
| 轮速 Kp、Kd | 0.004 ±10%、0.000005 固定 |
| 轮端延迟 | 1–3 ms |

这些数值是几何模型、历史舵机辨识和控制配置给出的初始范围。未根据本轮真机数据校准。新模型的归一化误差不能与旧边界下的数值直接比较。
