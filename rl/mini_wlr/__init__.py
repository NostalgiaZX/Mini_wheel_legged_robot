from mini_wlr.env_cfg import balance_env_cfg, balance_ppo_cfg
from mjlab.tasks.registry import register_mjlab_task

register_mjlab_task(
  task_id="MiniWLR-Balance",
  env_cfg=balance_env_cfg(),
  play_env_cfg=balance_env_cfg(play=True),
  rl_cfg=balance_ppo_cfg(),
)
