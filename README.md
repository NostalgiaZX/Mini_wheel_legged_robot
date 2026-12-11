# Mini 轮腿小车 RL (mjlab + rsl_rl PPO)

任务 `MiniWLR-Balance`:平地平衡 + vx / wz / 高度指令跟踪。

## 安装
需要 Python 3.11 和 NVIDIA 显卡(原环境:RTX 4080 SUPER)。驱动太旧时 GPU 起不来(550 驱动失败过)。

    python3.11 -m venv .venv && source .venv/bin/activate
    pip install -r requirements.txt

## 训练与回放(在 rl/ 目录下)

    python train.py MiniWLR-Balance --agent.logger tensorboard
    python play.py MiniWLR-Balance --checkpoint-file logs/rsl_rl/mini_wlr_balance/<时间>/model_2999.pt

小规模试跑:加 `--env.scene.num-envs 64 --agent.max-iterations 2`。

## 目录
- `rl/`            训练入口和任务配置 (`mini_wlr/env_cfg.py`)
- `robot_description/mjcf/`  仿真模型
- `tools/gen_mjcf.py`        由 `robot_description/urdf_extract` 生成模型:
  `python -I tools/gen_mjcf.py robot_description/urdf_extract robot_description/mjcf`
- `tools/record_videos*.py`  录像脚本: `MUJOCO_GL=egl python tools/record_videos.py <ckpt> <输出目录>`
- `docs/memory/`   Claude 的项目记忆。按时间记录,靠前的部分条目已过时,以代码和靠后的更新为准

仓库不含固件、训练日志、模型权重和视频。执行器参数目前是假设值,待实测辨识。
