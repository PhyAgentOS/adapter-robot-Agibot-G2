# Homomorphic Control Workflow（同构控制）

提供仿真与真机两条同构主从验证链路：主端 `JointState`（24 轴统一弧度顺序）直连从端 `master_state` / `robot_0/master_state`。

## 1. 仿真一致性验证（先执行）

```bash
cd examples/03_workflows/homomorphic_control
export FORGE_RUNTIME_ROOT=/path/to/forge-runtime
export FORGE_RUNTIME_BIN=/path/to/forge-runtime/bin
dora build dataflow_sim.yaml --uv && dora run dataflow_sim.yaml --uv
```

确认主端与 MuJoCo 仿真中腰部、头部、左右 7 轴臂及双侧 OmniPicker 运动方向与零位完全一致。

## 2. 真机主从联动（需先满足 SAFETY.md）

1. 分别准备主端只读配置 `config/agibot_g2_master.yaml`（`is_follower: false`, `output_enabled: false`）和从端配置 `config/agibot_g2_node.yaml`（保持 `safety_profile: safe`、`max_step_rad: 0.05`）。
2. 启动：
   ```bash
   cd examples/03_workflows/homomorphic_control
   dora build dataflow_real.yaml --uv && dora run dataflow_real.yaml --uv
   ```
