# Mini 轮腿机器人 Wheel-Legged Robot 2026

上海交通大学 RoboMaster 机甲大师队 **JiaoLong** Mini 轮腿控制程序。

当前固件只保留 Mini 轮腿平台：

- 2 个 DJI M3508 + C620 电调轮电机（CAN1，`0x200` 控制帧）
- 4 个 ST3215 舵机（USART6，1 Mbps，位置伺服，中断收发队列）
- 板载 BMI088 IMU（仅使用 BMI088）
- 遥控器接收（USART3，DR16）

云台、发射、视觉/自瞄、MiniPC 通信、裁判系统、超级电容、TOF、雷达、原大轮腿底盘（LQR + VMC）、旧 G431 FOC 轮驱动、WFLY 遥控、IST8310/MPU6500、BSP 等未使用代码均已移除。

---

## 项目结构

```
Wheel-Legged-Robot-2026/
├── app/                        # 应用层
│   ├── mini_wheel_legged.cpp/h # Mini 轮腿控制(四环 + 跳跃状态机)
│   ├── leg_kinematics.cpp/h    # 五连杆腿部正逆解
│   ├── servo.cpp/h             # 舵机对象(角度换算/零位标定)
│   ├── st3215.cpp/h            # ST3215 总线协议(中断TX队列/同步写读/接收解析)
│   ├── imu_monitor.cpp/h       # BMI088 初始化与姿态解算
│   ├── motor_monitor.cpp/h     # 电机统一管理(DJI 3508轮电机)
│   ├── can_monitor.cpp/h       # CAN1 滤波与发送调度
│   ├── cmsis_view.cpp/h        # CMSIS-View 调试(Keil)
│   ├── cpu_monitor.cpp/h       # 各任务 CPU 占用统计
│   ├── rtt_view.cpp/h          # SEGGER RTT 调试终端
│   ├── servo_ident.cpp/h       # ST3215 系统辨识(SERVO_ID_MODE)
│   └── _robot_switch.h         # IMU 安装方向/零漂参数选择
│
├── base/                       # 硬件抽象层
│   ├── motor/                  # Motor 抽象 + DJI电机驱动(M3508等)
│   ├── imu/                    # Mahony 姿态解算 + BMI088 驱动
│   ├── common/                 # PID、Kalman、矩阵、滤波、数学等通用算法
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
├── lib/                        # 第三方库(RTT / arm_math / CmsisView)
├── calc/ sim/                  # 原大底盘 MATLAB 建模/仿真资料(不参与固件构建)
├── CMakeLists.txt
└── jdebug.jdebug               # Ozone 调试配置
```

---

## 硬件依赖

| 类别     | 型号 / 规格                                             |
|--------|-----------------------------------------------------|
| 主控 MCU | STM32F407IGHx（Cortex-M4F，168 MHz，1 MB Flash，192 KB RAM） |
| 轮电机    | 2 × DJI M3508 + C620 电调（CAN1，`0x200` 控制帧 / `0x201~0x202` 反馈） |
| 腿部舵机   | 4 × ST3215（USART6，1 Mbps，8N1，TTL 单总线，位置伺服，ID 1/2/4/3） |
| IMU    | BMI088（SPI1）                                        |
| 遥控器    | DR16 接收机（USART3）                                    |
| 调试器    | ST-Link / CMSIS-DAP / J-Link（RTT）                    |

### 接线与 ID

| 设备 | 接口 | 说明 |
|------|------|------|
| DJI 3508 轮电机（默认） | CAN1 | 假设 ID1=左轮、ID2=右轮，共用 `0x200` 控制帧；实车需核对电调ID与方向 |
| ST3215 舵机 | USART6 | 1 Mbps 8N1 TTL 单总线；`servos[0..3]` = ID1(左前)/ID2(左后)/ID4(右前)/ID3(右后) |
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

## 控制逻辑

```
IMU(pitch/roll/wy) + 3508(轮速) + ST3215(舵机角度)
                    ↓
   角速度环 1ms  →  轮电机目标力矩(C620 CAN 0x200)
   角度环   5ms  →  角速度环目标扰动
   腿高环   5ms  →  左右腿长差分(roll 平衡)
   速度环   20ms →  腿摆角偏移(限幅 ±20°)
                    ↓
   五连杆逆解 → 4 个 ST3215 目标角度(USART6 同步写)
```

- 轮电机采用 `Motor::TORQUE` 控制方式：`TorqueToC620Intensity` 将 `targetTorque`(N·m) 换算为 C620 控制量并限幅到 ±16384
- 轮速反馈使用 `kfSpeed()`（3508 已启用卡尔曼滤波）
- 跳跃为三阶段状态机：蹬腿爆发 80 ms → 空中准备 200 ms → 落地缓冲 150 ms
- ST3215 使用 USART6 中断发送队列与单字节 RX 中断；上电初始目标角 120°（与 RL 分支/仿真 reset 一致）
- 舵机方向/零位偏移见 `app/servo.cpp` 的 `kServoAngleOffsetDeg[]`（已按 RL 分支实车标定值配置）
- 各环 PID 当前为零占位值，需按实车调试

---

## 调试

- RTT：`rtt_view`（默认关闭，构造参数置 true 开启）
- CMSIS-View：Keil 下可用 Event Recorder
- CPU 占用：`cpu_monitor`（需 FreeRTOS run-time stats）
