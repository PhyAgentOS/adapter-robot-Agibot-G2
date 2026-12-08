# MuJoCo Simulation Workflow (`mujoco_g2`)

本目录包含与 `AgibotG2Driver` 对齐的 24 自由度 MuJoCo 配置文件（`simulator.yaml`、`task_robot.yaml`）以及独立可运行的 MuJoCo 仿真验收与 3D 交互脚本 `run_mujoco_sim.py`。

## 1. 运行安全包络全 24 自由度仿真验收（默认启用三层安全防护）

```bash
# 默认 --safety-profile safe：
#   1) 收紧软限位 + 智元 18 条腰/腕耦合不等式 + 躯干倾角守卫 (|q1+q2+q3| <= 0.30 rad)
#   2) 基于官方 SRDF 的真实凸包自碰撞与地面碰撞实时监测（要求 ncon == 0）
#   3) 质心 CoM 实时稳定性校验（±0.14m x ±0.11m）
python examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py \
  --mode sweep \
  --safety-profile safe \
  --record validation_output/g2_mujoco_safe_sweep.mp4 \
  --report validation_output/mujoco_24joint_safe_sweep_report.json
```

如需极端边界测试，也可显式指定 `--safety-profile urdf_full`。

## 2. 启动交互式 MuJoCo 3D 窗口

```bash
# 带安全耦合蹲起 + 双臂/夹爪实时演示动画（后台实时监测自碰撞）
python examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py --mode viewer

# 保持待机姿态，可在右侧 Control 面板手动拖动 24 个关节滑块（自动套用安全包络裁剪与碰撞告警）
python examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py --mode viewer --static
```

## 3. 在 Forge Dora 仿真工作流中运行（`dataflow.yaml`）

```bash
cd examples/03_workflows/simulation/mujoco_g2
export FORGE_RUNTIME_ROOT=/path/to/forge-runtime
export FORGE_RUNTIME_BIN=/path/to/forge-runtime/bin
dora build dataflow.yaml --uv && dora run dataflow.yaml --uv
```

该工作流串联 `test_action_source.py`（安全包络 24 轴扫频）→ `task_robot` → `mujoco`（加载 `scene.xml`）→ `image_viewer` & `stream_viewer`。

## 4. 重新由 URDF 生成 MJCF / 导出 GLB

```bash
python scripts/build_mjcf_from_urdf.py
python scripts/export_glb_from_mjcf.py
```
