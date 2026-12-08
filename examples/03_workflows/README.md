# 03 — Workflows

按《Robot 接入手册》§9.3 提供全部 4 类端到端工作流目录与 Dora `dataflow.yaml`：

| 目录 | 状态 | 内容说明 |
|---|---|---|
| `simulation/mujoco_g2/` | ✅ 已就绪并完成 24 轴仿真验收 | 含 Forge Dora `dataflow.yaml`、`simulator.yaml`、`task_robot.yaml`、`stream_viewer.yaml`、`test_action_source.py` 与独立 `run_mujoco_sim.py` |
| `real_basic_motion/` | ✅ 模板就绪（待上真机实跑） | 真机基础运动与 `task_robot` 接线 `dataflow.yaml` |
| `homomorphic_control/` | ✅ 仿真/真机模板就绪（待现场联调） | 同构主从控制 `dataflow_sim.yaml` 与 `dataflow_real.yaml` |
| `vr_teleoperation/` | ✅ 仿真/真机模板就绪（待现场标定） | VR 遥操 `dataflow_sim.yaml` 与 `dataflow_real.yaml`（配合 `config/vr_calibration.yaml.example`） |
