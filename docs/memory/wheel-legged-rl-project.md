---
name: wheel-legged-rl-project
description: Mini 轮腿小车 RL 部署项目的目标、决定、路径和当前进度(截至 2026-12-08);与具身智能项目无关
metadata:
  node_type: memory
  type: project
  originSessionId: 1956d7bf-6a46-4769-ab45-9b23656e256a
  modified: 2026-12-08T12:16:40.456Z
---

这是独立项目:Mini 轮腿小车(STM32F407)的 RL 部署。**Why:** 用户明确要求不要和之前的具身智能项目混在一起。**How to apply:** 不沿用那个项目的环境、结论或文件。

**路径**
- 固件:`/root/autodl-tmp/mini-wheellegged-robot/Mini_wheel_legged_robot`(不是 git 仓库)
- 模型:`/root/autodl-tmp/mini-wheellegged-robot/robot_description/{urdf,meshes,mjcf}`,等用户从 SolidWorks 整机装配体导出 URDF 放入
- 仿真环境:`/root/autodl-tmp/envs/mjlab`(mjlab,GPU 物理冒烟测试通过;pip 用清华镜像)

**用户决定**
- 框架 mjlab;策略为 MLP 2×128,权重放 Flash
- 观测:IMU 姿态、关节角和速度、轮编码器(用 realSpeed);动作:舵机目标角度、轮目标速度
- 舵机内部 PID 先假设,后续辨识矫正;舵机反馈读取、轮速度控制以后再做;当前优先搭仿真训练环境
- 关节角 = 五边形内角,增大为正。关节名:leg_l_front/leg_l_back/leg_r_front/leg_r_back(舵机 ID1~4)、wheel_l/wheel_r(CAN ID1/2)
- base link = 机体

**进度**
- 已改 `leg_kinematics.h/.cpp` 用内角做正逆解并修正正解选错交点,`servo.h` 默认目标 90°;PC 互验通过,未交叉编译、未上板
- 12-08 已生成 MJCF:`robot_description/mjcf/robot.xml`(脚本 `tools/gen_mjcf.py`,从 URDF 右侧链镜像出左侧;原 URDF 左侧连杆/关节接反且关节类型错,用户确认左右镜像且轮重约60g;已坐标转 Z 朝上 X 朝前 Y 朝左;五连杆闭环用 connect;(旧,错误)关节 q=0 即内角90°,正向=内角增大,左右同值=镜像;冒烟通过,无执行器/地面,基座 z=0.12)
- 12-08 已搭 mjlab 任务 `rl/mini_wlr`(任务名 MiniWLR-Balance,平地平衡+vx/wz 跟踪;启动 `python rl/train.py MiniWLR-Balance --agent.logger tensorboard`,默认 wandb 会报错;actor MLP 128×128、obs 25 维、动作 6 维=4 腿位置+2 轮速度;腿 q=内角-90°限位[0,60°],站姿内角110°;执行器参数全是假设值见 env_cfg.py;100Hz)。CPU 3 迭代冒烟通过
- (旧,已过时)阻塞:本机驱动 550(CUDA12.4),env 里 torch 2.15+cu132/warp 1.20 要驱动≥13,GPU 起不来;需换 torch cu126(≥2.7)+warp-lang 1.14 左右。安装由用户自己跑(用户对安装/长任务有此偏好),未执行
- GPU 方案(12-08 讨论):驱动在容器里升不了,首选换驱动≥580 的实例(之前 4080S/驱动620 机器 mjlab 能跑),包不用动;备选在本机换 torch cu126+warp 1.14(未验证)。换机后先小规模 GPU 冒烟再正式训练(4096 envs/3000 iter)
- 未做:正式训练(等 GPU 环境)、训练任务调参、舵机执行器模型、训练
- 待确认:各舵机原始值增大时内角是否增大(可能需 ±1 方向系数);零位偏移 `kServoAngleOffsetDeg` 未标定

用户要求用中文交流,见 [[reply-in-chinese]]。

**12-09 更新**
- GPU 已通:本机现为 4080S/驱动 595,mjlab(warp 1.20)GPU 冒烟通过(64/256/4096 envs)。Isaac 才怕 595,mjlab 没事
- env_cfg.py 已按参考项目 Meta-WL-Gym(github.com/hoscy/Meta-WL-Gym,参考文件在 downloads/ref_wlg/wl,仅 api.github.com 能通)重写:actor 23 维=重力投影3+俯仰角速度1+腿角4(含零漂)+腿速4+轮速2+上步动作6+指令(vx,wz,height)3;critic 额外线速度+高度;动作 6 维不变(腿位置 scale 0.3);网络 actor 2×128
- 指令任务名改为 command "cmd";高度指令范围 0.06~0.11m(几何实测:q=0→0.116,20°→0.078,30°→0.053;q>~35° 五连杆奇异,已把 MJCF/gen_mjcf 腿限位改为 0~35°)
- 终止=机体(base)碰地(ContactSensor);奖励仿参考:跟踪 vx/wz(exp)+enhance、高度跟踪、orientation -10 等 16 项
- 随机化:轮摩擦 0.3~1.5(地面压到 0.05)、机体质量 ±~20%、质心 ±1.5cm、腿 Kp/Kd ±10%、腿力矩 ±10%、舵机零漂 ±0.03rad、延迟 舵机 0~30ms/轮 0~10ms(每~20s 重采样)。mjlab 的 pd_gains/effort_limits 不支持速度环轮电机,只对腿随机
- 冒烟通过(256 envs 5 iter);用户要求先别正式训练

**12-09 纠错(重要)**
- 实测 MJCF 几何:内角 = 120° + q(不是 90°+q)。站姿内角110° => q=-10°;舵机 90~150° => q∈[-30°,+30°];q>~35° 五连杆奇异。固件↔仿真换算 q = 内角 - 120°
- MJCF 用 `<compiler angle="degree">`,joint range 单位是度!之前写成弧度(1.047)导致腿限位实际只有 ~1°;已改为 range="-30 30"(gen_mjcf.py 同步)
- mjlab 的 init_state.joint_pos 用 re.match 前缀匹配、先匹配者生效:`leg_[lr]_(front|back)` 会吞掉 *_passive,passive 项必须写在前面;并且必须有 reset_joints_by_offset 事件,否则复位时关节停在 MJCF 零位。这两处之前都没做对,已修
- 站姿 q=-10°(被动 0.3230rad)、基座初始 z=0.133、腿动作 scale 0.45rad、高度指令 0.09~0.14m(q=-28°→0.144, -10°→0.129, 0°→0.116, 28°→0.059)
- 闭环:robot.xml 里 `<equality>` 两条 connect(r/l_back_follower 与 r/l_wheel,锚点=轮心),轮在 body 树里挂在前从动杆下;用户在 XML 里没看到约束关系(已加注释说明),待用户确认是否仍认为连接不对

**12-09 训练与录像**
- 正式训练已跑两次(各 3000 iter,4096 envs,都没摔,episode_length=2000):run1 `rl/logs/rsl_rl/mini_wlr_balance/2026-12-09_00-48-12`(mean_reward 56.76)、run2 `2026-12-09_01-34-52`(54.01);另有 12-08_22-23-16_smoke(3 iter 冒烟,无视频)
- 视频在 `mini-wheellegged-robot/videos/<run时间戳>/`,每个 6 个场景(stand/forward/backward/turn/height_sweep/push);用户要求按"日期+时间"分文件夹,以后新训练的视频照此建目录。run1 视频是按文件时间推断归属的
- 录像脚本 `tools/record_videos.py <ckpt> <输出目录>`(需 `source envs/mjlab/bin/activate`,MUJOCO_GL=egl);`tools/record_videos_disturbed.py` 是加强扰动版,输出在 `videos/2026-12-09_01-34-52/disturbed/`:质量+35%、质心前移2cm上移1cm、舵机 kp×0.75/kd×0.8/力矩×0.8/延迟30~50ms、轮电机力矩×0.8/延迟10~20ms、8个腿关节不同干摩擦0.005~0.04。只改内存里的 cfg,不影响训练;run2 在此扰动下仍不摔,速度误差约 0.07~0.09(原 0.02~0.065)
- 用户关心"录像扰动不要影响训练参数":改 env_cfg.py 前要想清楚;训练用的随机化范围仍是上面 12-09 那组原值
