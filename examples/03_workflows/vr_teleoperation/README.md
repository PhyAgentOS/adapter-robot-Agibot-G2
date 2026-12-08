# VR Teleoperation Workflow（VR 遥操）

覆盖仿真（`dataflow_sim.yaml`）与真机（`dataflow_real.yaml`）两条 VR 遥操链路，配置文件模板见 [config/vr_calibration.yaml.example](../../../config/vr_calibration.yaml.example)。

## 1. 参数来源与标定步骤

- **MDH 参数（已归档）**：直接提取自 G2 真机 `/data/parameters/hardware/left_arm_dh_params.yaml` 与 `right_arm_dh_params.yaml`（出厂实机 ROKAE `crsB` 标定值）。
- **待现场标定参数**：复制 `config/vr_calibration.yaml.example` 为 `config/vr_calibration.yaml`，按顺序在仿真中确认并标定：
  1. `rotation_controller_to_base`：逐轴移动 VR 手柄前/左/上，确保 G2 末端移动方向与人类直觉一致；
  2. `scale`：调整手柄位移到末端位移的缩放比例（建议从 `0.7` 起步）；
  3. `t_ee`：以 `arm_{l,r}_end_link -> gripper_{l,r}_center_link`（`[0, 0, 0.14308] m`）为基准微调 TCP 偏置。

## 2. 启动命令

```bash
cd examples/03_workflows/vr_teleoperation
export FORGE_RUNTIME_ROOT=/path/to/forge-runtime
export FORGE_RUNTIME_BIN=/path/to/forge-runtime/bin

# 先在 MuJoCo 仿真中验证方向、缩放和夹爪映射
dora build dataflow_sim.yaml --uv && dora run dataflow_sim.yaml --uv

# 仿真验证无误、且真机启用 safety_profile: safe 后，再执行真机遥操
dora build dataflow_real.yaml --uv && dora run dataflow_real.yaml --uv
```
