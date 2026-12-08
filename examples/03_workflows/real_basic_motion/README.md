# Real Basic Motion Workflow

真机基础动作与 `task_robot` 对接模板。首次运行务必保持 `config/agibot_g2_node.yaml` 中 `output_enabled: false` 与 GDK Bridge 不带 `--allow-write`，先验证 50 Hz `tick -> agibot_g2/state -> task_robot/proprio_state` 闭环，再按 [SAFETY.md](../../../SAFETY.md) 逐步放开单关节低速测试。
