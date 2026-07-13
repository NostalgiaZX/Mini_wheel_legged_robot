# 轮腿机器人 Wheel-Legged Robot 2026

上海交通大学 RoboMaster 机甲大师队 **JiaoLong** 轮腿机器人控制程序。

开发人员：Tianzong Cheng, Yanghui Ding, Tianzhe Yang

---

## 项目结构

```
Wheel-Legged-Robot-2025/
├── app/                    # 应用层：控制逻辑、任务调度
│   ├── control.cpp/h       # 主控制循环与状态管理
│   ├── wheel_legged_chassis.cpp/h  # 轮腿底盘运动控制（LQR + VMC）
│   ├── chassis_utility/      # 底盘子功能模块
│   │   └── spin.cpp/h        #   小陀螺模式控制（FSM + 参考生成 + 堡垒检测）
│   ├── gimbal.cpp/h        # 云台双轴控制
│   ├── shoot.cpp/h         # 发射机构控制
│   ├── autoaim.cpp/h       # 视觉辅助自瞄
│   ├── imu_monitor.cpp/h   # IMU 数据融合
│   ├── motor_monitor.cpp/h # 电机状态监测
│   ├── can_monitor.cpp/h   # CAN 总线收发管理
│   ├── client_ui.cpp/h     # 裁判系统 UI
│   ├── _robot_switch.h     # 机器人型号选择（见下文）
│   └── chassis_parameter/  # 各型号机器人机械参数
│
├── base/                   # 硬件抽象层
│   ├── motor/              # 电机驱动（M3508/M2006/GM6020/MIT/LK/DM）
│   ├── imu/                # IMU 驱动与姿态解算（Mahony 滤波器）
│   ├── common/             # 通用算法（PID、LQR、Kalman、矩阵、滤波器）
│   ├── bsp/                # 板级支持（蜂鸣器、LED）
│   ├── cap_comm/           # 超级电容通信
│   ├── cv_comm/            # 视觉系统通信（UART）
│   ├── referee_comm/       # 裁判系统通信
│   ├── tof_comm/           # TOF 测距传感器
│   ├── remote/             # 遥控器接收（WFLY / DT7 & DR16协议 ）
│   └── servo/              # 舵机控制
│
├── interface/              # 程序入口与中断回调
│   ├── robot.cpp/h         # main 函数、RTOS 任务初始化
│   └── callback.cpp/h      # HAL 中断与回调桥接
│
├── mcu/stm32f407/          # MCU 配置层（STM32CubeMX 生成）
│   ├── stm32f407.ioc       # STM32CubeIDE 设备配置
│   ├── Src/                # HAL 初始化代码
│   ├── Inc/                # HAL 头文件
│   ├── Drivers/            # STM32F4xx HAL 库
│   ├── Middlewares/        # FreeRTOS、USB CDC 中间件
│   ├── gcc/                # GCC 启动文件与链接脚本
│   └── MDK-ARM/            # Keil uVision 工程文件
│
├── lib/                    # 第三方库
│   ├── RTT/                # Segger J-Link RTT 调试终端
│   ├── arm_math/           # ARM CMSIS-DSP 数学库（Cortex-M4 优化）
│   └── CmsisView/          # CMSIS Viewer 工具
│
├── calc/                   # MATLAB 仿真与参数生成
│   ├── model_spoon.mlx     # 双腿平衡动力学建模
│   ├── leg_similar_series.mlx  # 腿部机构运动学
│   ├── control.m           # LQR 控制器设计与增益计算
│   └── param/              # 生成的控制参数文件
│
├── sim/                    # 仿真文件
├── CMakeLists.txt          # CMake 构建配置
├── jdebug.jdebug           # Ozone 调试配置
└── .clang-format           # 代码格式化规则
```

---

## 硬件依赖

| 类别     | 型号 / 规格                                                        |
|--------|----------------------------------------------------------------|
| 主控 MCU | STM32F407IGHx（Cortex-M4，168 MHz，1MB Flash，192KB RAM）           |
| 底盘电机   | DJI M3508（轮子）、 DM8009（腿部关节）                                    |
| 云台电机   | DJI GM6020                                                     |
| 发弹电机   | LK MG4005（拨盘）、 M3508 （摩擦轮）                                     |
| IMU    | 六轴 IMU（BMI088)                                                 |
| 测距传感器  | TOF 测距模块（左右各一，用于坡度检测）                                          |
| 调试器    | ST-Link / CMSIS-DAPLink                                        |
| 通信总线   | CAN1 / CAN2（电机指令与反馈），USART1(视控通信) / USART3(遥控器) / USART6(裁判系统) |

---

## 软件依赖

### 工具链

| 工具 | 版本要求                          |
|------|-------------------------------|
| CMake | ≥ 3.16                        |
| arm-none-eabi-gcc | (bundled in STM32CubeCLT)     |
| Ninja / Make |                               |
| STM32CubeMX | 用于修改 MCU 外设配置（可选）             |
| Keil MDK-ARM | IDE（`mcu/stm32f407/MDK-ARM/`） |
| MATLAB | 用于运行 `calc/` 下的仿真脚本（可选）       |
| Ozone / J-Link | 用于烧录与 RTT 调试                  |

### 内置库

- **STM32F4xx HAL** — ST 硬件抽象层（`mcu/stm32f407/Drivers/`）
- **FreeRTOS + CMSIS-RTOS** — 实时操作系统（`mcu/stm32f407/Middlewares/`）
- **ARM CMSIS-DSP** — Cortex-M4 优化数学库（`lib/arm_math/`）
- **Segger RTT** — 实时调试终端（`lib/RTT/`）

---

## 构建与烧录

### 1. 配置机器人型号 (重要！！！)

在 `app/_robot_switch.h` 中修改对应的宏定义为true：

```c
// 选择其中一个：
#define ROBOT_XXX_XXX    true  // 联盟赛哨兵
```

### 2. Keil 构建

1. 使用 Keil 打开 ./mcu/stm32f407/MDK-ARM/stm32f407.uvprojx
2. 配置Keil Software Pack

| Software Pack       | 推荐版本           |
|---------------------|----------------|
| Keil::STM32F4xx_DFP | 2.16.0 (fixed) |
| ARM::CMSIS          | 5.9.0  (fixed) |
| ARM::CMSIS_VIEW     | 1.2.0  (fixed) |

3. Options-Target 界面选择 ARM编译器Version 6.xx
4. 在Options-Debug 界面选择调试器 (ST-Link / CMSIS-DAP)
5. Rebuild - Download

### 3. CMake 构建

加载项目根目录下的Cmake脚本 （.../Wheel-Legged-Robot-2026/CmakeLists.txt）

构建产物位于 `build/` 目录下：
- `Wheel-Legged-Robot-2026.elf` — 可调试固件(可使用ST-Link + OpenOCD烧录)

### 4. 调试

使用 Segger RTT Viewer 连接 J-Link 查看实时日志，或在 Ozone 中直接使用 RTT 终端。

---

## 功能说明

### 控制架构

```
遥控器 / 视觉 → 参考轨迹生成
                    ↓
         IMU + 编码器 + TOF → 状态观测
                    ↓
              LQR + VMC 计算
                    ↓
         CAN 总线 → 电机力矩指令
```

### 小陀螺 (Spin)

小陀螺是 `ChassisMode::SPIN` 下的子模式系统，代码位于 `app/chassis_utility/spin.h/.cpp`，通过 `friend class Spin` 与底盘解耦协作。

| 子模式 | 触发方式 | 行为 |
|--------|----------|------|
| `NORMAL` | 键鼠 `E` / 导航指令 | 匀速旋转，转速根据电容电压和功率限制动态调整（≤15 rad/s） |
| `MANUAL` | 遥控器拨轮 | 手动控制转速，拨轮值 / 660 映射到最大转速 |
| `VARIABLE` | 键鼠 `Q` | 变速模式：低速时加速、高速时减速，循环切换 |
| `INCLINE` | （保留，未映射键位） | 倾斜旋转，车体随旋转方向倾斜 |
| `ON_FORTRESS` | 自动检测 | 堡垒地形锁定：检测到站上堡垒后自动切低速旋转 + 降腿长 |

**堡垒检测**：基于左右腿长的滑窗方差算法（窗口 50 帧，10ms 降采样，连续 15 帧触发确认）。

**架构**：`Spin` 类封装了 FSM、参考生成、控制器和堡垒检测，`WheelLeggedChassis` 通过 `Spin spin_` 成员持有并在 `Handle()` / `Reference()` / `Controller()` 中委托调用。

### 能量管理

- 超级电容动态功率调度
- 基于能量缓冲的速度与加速度限制
- M3508 电机功率模型估算

---

### 遥控器键位说明

> 使用 DT7 遥控器 + DR16 接收机。  
> **右拨杆拨到 DOWN（最下）= 全局停机**，所有电机断电，遥控器断连同样触发停机。

#### 档位总览

| 左拨杆 | 右拨杆 | 模式 |
|:------:|:------:|------|
| UP     | UP     | 遥控底盘跟随 |
| MID    | UP     | 导航控制（视觉 PC 接管） |
| DOWN   | UP     | 小陀螺 |
| UP     | MID    | 发射机构调试 |
| MID    | MID    | 能量机关调试 |
| DOWN   | MID    | 键鼠操作 |
| —      | DOWN   | **停机**（所有电机断电） |

---

#### 左上 / 右上 — 遥控底盘跟随模式

底盘跟随炮管方向行驶，云台由左摇杆控制，摩擦轮关闭。

| 操作              | 功能 |
|-----------------|------|
| 右摇杆 左/右         | 底盘左右平移速度 |
| 右摇杆 上/下         | 底盘前进/后退速度 |
| 左摇杆 左/右         | 云台 Yaw 转动 |
| 左摇杆 上/下         | 云台 Pitch 转动 |
| 拨轮 向上（>200）     | 降低腿长 |
| 拨轮 向下（<−200）    | 增加腿长 |
| 左摇杆 拨到最下（<−630） | 触发台阶跨越（StepStart） |
| 左摇杆 拨到最上（>600）  | 触发手动跳跃（JumpStart） |

---

#### 左中 / 右上 — 导航控制模式

底盘与云台完全由视觉 PC 经 UART 下发的导航指令控制，云台自动搜索目标。  
切换到本档时自动重置底盘状态（腿长恢复默认、退出坡面/跳跃模式）。

| 导航指令（PC 下发） | 效果 |
|---------------------|------|
| STOP | 底盘停止，关闭自瞄 |
| ROTATE | 开启小陀螺，比赛中自动开启自瞄+发射 |
| GAME_WITHOUT_ROTATE | 关闭小陀螺，比赛中自动开启自瞄+发射 |
| GAME_ROTATE | 开启小陀螺，比赛中自动开启自瞄+发射 |
| 底盘状态：SLOPE | 爬坡模式 |
| 底盘状态：TALL | 站高模式 |
| 底盘状态：STEP | 跨越台阶 |
| 底盘状态：JUMP_200 | 跳跃 200 mm 台阶 |
| 底盘状态：JUMP_350 | 跳跃坡面 |

---

#### 左下 / 右上 — 小陀螺模式

底盘开启小陀螺旋转，右摇杆控制平移，拨轮调节陀螺转速，摩擦轮关闭。

| 操作 | 功能 |
|------|------|
| 右摇杆 左/右 | 底盘横向平移（陀螺平移） |
| 右摇杆 上/下 | 底盘纵向平移（陀螺平移） |
| 左摇杆 左/右 | 云台 Yaw 转动 |
| 左摇杆 上/下 | 云台 Pitch 转动 |
| 拨轮（绝对值 >10） | 开启小陀螺，转速 = 最大转速 × 拨轮值 / 660 |
| 拨轮居中（≤10） | 关闭小陀螺 |
| 拨轮 向下（<−500） | **翻倒起身**（配合翻转恢复） |

> 陀螺最大转速根据超级电容电压和功率限制动态调整（≤15 rad/s）。

---

#### 左上 / 右中 — 发射机构调试

底盘停止，摩擦轮开启（CD = 125 ms），用于单独测试发射机构。

| 操作                  | 功能 |
|---------------------|------|
| 左摇杆 左/右             | 云台 Yaw 转动 |
| 左摇杆 上/下             | 云台 Pitch 转动 |
| 右摇杆 拨到最下（≤−630）     | 发射一颗子弹 |
| 右摇杆 拨到最上（≥630，边缘触发） | 发射一颗子弹 |
| 拨轮 拨到顶（>600，边缘触发）   | 手动校准拨弹盘 |

---

#### 左中 / 右中 — 能量机关调试

底盘停止，摩擦轮开启（CD = 50 ms），用于打符 / 反符调试。

| 操作                  | 功能 |
|---------------------|------|
| 左摇杆 左/右             | 云台 Yaw 转动 |
| 左摇杆 上/下             | 云台 Pitch 转动 |
| 拨轮 向上（>300）         | 切换为**反符**模式（ENERGY_DISTURB） |
| 拨轮 向下（<−300）        | 切换为**打符**模式（ENERGY） |
| 右摇杆 向右（>300）        | 选择**大符** |
| 右摇杆 向左（<−300）       | 选择**小符** |
| 右摇杆 拨到最下（≤−630）     | 开启自瞄并发射 |
| 右摇杆 拨到最上（≥630，边缘触发） | 开启自瞄并发射 |

---

#### 左下 / 右中 — 键鼠操作模式

切换到本档时自动重置状态（默认腿长、关闭坡面/飞坡、陀螺关闭），摩擦轮持续开启。

**移动与云台**

| 操作 | 功能 |
|------|------|
| 鼠标 X 轴 | 云台 Yaw |
| 鼠标 Y 轴 | 云台 Pitch |
| W / S | 前进 / 后退 |
| A / D | 左平移 / 右平移 |

**底盘模式**

| 按键 | 功能 |
|------|------|
| Q | 变速小陀螺（腿长升高，电容充足时自动加减速） |
| E | 定速小陀螺（固定 90% 最大转速） |
| F | **复位**（退出陀螺 / 台阶 / 跳跃，腿长恢复默认） |
| Z | 跨越台阶（300 mm） |
| R | 跨越 50 mm 挡边 |
| C | 跳跃（目标由滚轮切换） |
| X | 定心模式（底盘锁定位移） |
| SHIFT（单独） | 爬坡模式 |
| CTRL（单独） | 飞坡模式 |
| V | 打符模式（切换视觉为 ENERGY） |
| B | 翻倒起身 |

**发射与自瞄**

| 操作 | 功能 |
|------|------|
| 右键（按住） | 开启自瞄（装甲板追踪） |
| 右键 + 左键 | 自瞄并发射（CD = 50 ms） |
| 左键（无右键） | 手动发射单颗（CD = 100 ms） |
| 鼠标滚轮上 | 切换跳跃目标为坡面 |
| 鼠标滚轮下 | 切换跳跃目标为 300 mm 台阶 |

**配置键（Ctrl + Shift 同时按住）**

| 按键 | 功能 |
|------|------|
| W / S | 自瞄 Pitch 偏移 −/+ |
| A / D | 自瞄 Yaw 偏移 +/− |
| E | 清除自瞄偏移 |
| G | 手动刷新裁判系统 UI |
| F | 清除腿部零点标定标志 |

---

## 已知问题与待开发

- [ ] 翻转恢复功能代码冗余，需要重构
- [ ] TOF 传感器坡度检测稳定性不足，与传感器硬件性能相关，待评估替代方案
- [ ] 导航模式待优化
- [ ] **代码拆分**：仿照 Spin 将 STEP 逻辑从 `wheel_legged_chassis.cpp` 拆分为独立模块（`StepFSM` / `ReferenceStep` / step 腿长控制等）
- [ ] **代码拆分**：仿照 Spin 将 JUMP 逻辑从 `wheel_legged_chassis.cpp` 拆分为独立模块（`JumpFSM` / `ReferenceJump` / jump 腿长控制等）

---
