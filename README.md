# Mini 轮腿机器人 Wheel-Legged Robot 2026

上海交通大学 RoboMaster 机甲大师队 **JiaoLong** Mini 轮腿控制程序。

当前固件只保留 Mini 轮腿平台：

- 2 个 G431 FOC 轮电机（CAN1）
- 4 个 ST3215 舵机（USART1，位置伺服）
- 板载 BMI088 IMU
- 遥控器接收（USART3，DR16）

云台、发射、视觉/自瞄、MiniPC 通信、裁判系统、超级电容、TOF、雷达以及原大轮腿底盘（LQR + VMC）相关代码均已移除。

---

## 项目结构

```
Wheel-Legged-Robot-2026/
├── app/                        # 应用层
│   ├── mini_wheel_legged.cpp/h # Mini 轮腿控制(观测装配 → RL 策略 → 动作下发)
│   ├── rl_policy.cpp/h         # RL 策略前向推理(手写 MLP)
│   ├── policy_weights.h        # 策略权重(自动生成, 约 80 KiB 常量放 Flash)
│   ├── policy_golden.h         # 推理自检用黄金向量(自动生成)
│   ├── servo_ident.cpp/h       # ST3215 舵机系统辨识(SERVO_ID_MODE)
│   ├── wheel_ident.cpp/h       # 轮电机速度环系统辨识(WHEEL_ID_MODE)
│   ├── servo.cpp/h             # 舵机对象(角度换算/零位标定)
│   ├── st3215.cpp/h            # ST3215 总线协议(同步写/同步读/接收解析)
│   ├── imu_monitor.cpp/h       # BMI088 初始化与姿态解算
│   ├── motor_monitor.cpp/h     # 电机统一管理(仅 G431 轮电机)
│   ├── can_monitor.cpp/h       # CAN1 滤波与发送调度
│   ├── cmsis_view.cpp/h        # CMSIS-View 调试(Keil)
│   ├── cpu_monitor.cpp/h       # 各任务 CPU 占用统计
│   ├── rtt_view.cpp/h          # SEGGER RTT 调试终端
│   └── _robot_switch.h         # IMU 安装方向/零漂参数选择
│
├── base/                       # 硬件抽象层
│   ├── motor/                  # Motor 抽象 + G431 FOC 驱动
│   ├── imu/                    # Mahony 姿态解算 + BMI088 驱动
│   ├── common/                 # PID、矩阵、滤波、数学等通用算法
│   └── remote/                 # 遥控器接收(DR16)
│
├── interface/                  # 程序入口与中断回调
│   ├── robot.cpp/h             # 全局对象、RTOS 任务
│   └── callback.cpp/h          # CAN/UART/SPI 中断回调
│
├── mcu/stm32f407/              # STM32CubeMX 生成的外设与 HAL
│   ├── stm32f407.ioc           # 设备配置
│   ├── Src/ Inc/ Drivers/ Middlewares/
│   └── MDK-ARM/                # Keil uVision 工程
│
├── lib/                        # 第三方库(RTT / CmsisView)
├── CMakeLists.txt
└── jdebug.jdebug               # Ozone 调试配置
```

---

## 硬件依赖

| 类别     | 型号 / 规格                                             |
|--------|-----------------------------------------------------|
| 主控 MCU | STM32F407IGHx（Cortex-M4F，168 MHz，1 MB Flash，192 KB RAM） |
| 轮电机    | 2 × G431 FOC 驱动板（CAN1，`0x101` 电流指令 / `0x201~0x202` 反馈） |
| 腿部舵机   | 4 × ST3215（USART1，1 Mbps，8N1，TTL 单总线，位置伺服，ID 1~4） |
| IMU    | BMI088（SPI1）                                        |
| 遥控器    | DR16 接收机（USART3）                                    |
| 调试器    | ST-Link / CMSIS-DAP / J-Link（RTT）                    |

### 接线与 ID

| 设备 | 接口 | 说明 |
|------|------|------|
| G431 轮电机 1/2 | CAN1 | 电机板 `CAN_MOTOR_ID=1/2`，共用 `0x101` 控制帧 |
| ST3215 舵机 | USART1 | 1 Mbps 8N1 TTL 单总线；`servos[0..3]` = ID1(左前)/ID2(左后)/ID3(右前)/ID4(右后) |
| BMI088 | SPI1 + 加热 TIM10_CH1 | 板载 IMU |
| DR16 | USART3 | 遥控器 |

---

## 构建与烧录

### Keil MDK

1. 打开 `mcu/stm32f407/MDK-ARM/stm32f407.uvprojx`
2. 安装 STM32F4xx_DFP、CMSIS、CMSIS-View Pack，ARM 编译器选择 v6
3. 选择调试器后 Rebuild / Download

### CMake

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
```

产物为 `build/Wheel-Legged-Robot-2026.elf/.hex/.bin`。

---

## 控制逻辑（强化学习策略）

平衡与速度跟踪由一个在 mjlab 里训练出来的 MLP 策略直接给出，固件不再有手写的 PID 环。

```
IMU(四元数/机体角速度) + G431(轮速 dps) + ST3215(五连杆内角 deg)
                    ↓  Observer()           5 ms
            23 维观测向量(物理单位)
                    ↓  RlPolicyInfer()      10 ms = 100 Hz(与训练一致)
      归一化 → 128 → ELU → 128 → ELU → 6 维动作
                    ↓  动作映射 + 限幅
   轮目标转速(dps, CAN 0x101) / 4 个舵机目标内角(deg, USART1 同步写)
```

### 观测与动作的约定

训练端定义在 `rl/mini_wlr/env_cfg.py`（见轮腿 RL 仿真仓库），固件侧必须逐项对齐，
顺序写死为 **腿：右前 / 右后 / 左后 / 左前**，**轮：右 / 左**。

| 段 | 维度 | 含义 |
|---|---|---|
| `[0:3)` | 3 | 机体系重力方向单位向量（直立 ≈ `(0,0,-1)`） |
| `[3:4)` | 1 | 机体系绕 Y（指向左）角速度，rad/s |
| `[4:8)` | 4 | `符号 × (五连杆内角 − 120°)` 换算 rad，左侧取负 |
| `[8:12)` | 4 | 上一项的时间导数（由位置差分得到），rad/s |
| `[12:14)` | 2 | 轮速（前进为正）rad/s × 0.1 |
| `[14:20)` | 6 | 上一拍策略原始输出 |
| `[20:23)` | 3 | 指令 `vx`(m/s) / `wz`(rad/s) / `height`(m) |

动作映射：

- 轮：目标转速 `= a × 20 rad/s`（前进为正），限幅 ±122.4 rad/s（3 V 限压下的最大转速）
- 腿：目标内角 `= 120 + 30 × a` (deg)，限幅 `[90, 150]`

真机舵机/轮电机自带位置环/速度环，训练端拟合出的 `kp/kd` 只用于在仿真里复现真机响应，
固件**不再复算力矩**，直接下发目标值。

### 运行状态机

`kIdle`（舵机蹲姿 150°、轮停） → `kRunning`（策略接管）。

遥控器右拨杆 **UP** 使能，其余挡位或掉线立即回到 `kIdle`；机体系重力 z 分量 > −0.5
（倾斜约 60° 以上）或轮电机掉线同样判定为失效。摇杆映射见 `interface/robot.cpp`
的 `UpdateCommandFromRc()`，量程对应训练时的指令范围 `vx ±0.4`、`wz ±1.0`、`height 0.09~0.14`。

### 更新策略权重

在轮腿 RL 仿真仓库里跑：

```bash
python tools/export_policy.py <checkpoint.pt> <本仓库>/app
```

会重新生成 `app/policy_weights.h` 与 `app/policy_golden.h`，并打印权威的观测/动作顺序与
缩放系数。**改了训练端的观测项、顺序或缩放后，必须同步改 `rl_policy.h` 的布局注释与
`mini_wheel_legged.cpp` 顶部的常量。**

上电时 `Init()` 会调用 `RlPolicySelfTest()`，用黄金向量比对手写推理与训练端输出，
结果存在 `mini_chassis.selftest_err_`，正常应 < 1e-3（PC 实测 3.9e-7）。

### 上板前必须复核的装配约定

`mini_wheel_legged.cpp` 顶部有两组与装配强相关的常量，换机或改线序后要重新确认：

1. `kWheelFwdSign[]`：`targetSpeed() > 0` 时该轮是否驱动车体前进
2. `kImuAxisMap[] / kImuAxisSign[]`：IMU 机体系与策略机体系（X 前 / Y 左 / Z 上）的轴映射。
   复核办法：平放时 `obs_.gravity_b ≈ (0,0,-1)`；低头时 `[0]` 变正；右倾时 `[1]` 变负
   `R_imu` 已按实测标定到机体系（`[[0,-1,0],[1,0,0],[0,0,1]]`），`kImuAxisMap` /
   `kImuAxisSign` 保持恒等映射

另外舵机零位偏移 `app/servo.h` 的 `kServoAngleOffsetDeg[]` 必须已标定，
否则内角读数整体偏移，策略观测会直接跑偏。

---

## 调试

- RTT：`rtt_view`（默认关闭，构造参数置 true 开启）
- CMSIS-View：Keil 下可用 Event Recorder
- CPU 占用：`cpu_monitor`（需 FreeRTOS run-time stats）
- 策略调试：`mini_chassis` 的 `obs_` / `obs_vec_` / `act_` / `ctrl_` / `state_` /
  `infer_us_`（单次推理耗时）/ `selftest_err_` 都是公开成员，可直接在
  Watch 窗口或 RTT 里观察。推理约 2.0 万次乘加，F407 168 MHz 单精度 FPU
  下预期 0.3~0.6 ms，远小于 10 ms 周期
