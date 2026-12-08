# Configuration Guide

| 文件 | 说明 |
|---|---|
| `hardware_manifest.yaml` | 实机核查归档的 `G2A` 精确硬件与传感器清单（URDF、模组、底盘几何、8 路相机）。 |
| `agibot_g2_real.yaml.example` | 真机节点配置模板。默认 `backend: bridge`、`output_enabled: false`、`chassis_output_enabled: false`、`enable_low_latency: false`。 |
| `agibot_g2_mock.yaml.example` | 离线 Mock 配置，用于无硬件开发与 Dora 冒烟测试。 |
| `vr_calibration.yaml.example` | 遥操与 MDH 标定模板（已预填本机左/右臂出厂 ROKAE MDH 参数）。 |

## 配置加载优先级

1. 显式传入的 `dataflow_config`（内联 `config` 或 `config_path`）
2. CLI 参数 `--config <path>`
3. 环境变量 `AGIBOT_G2_NODE_CONFIG`

配置仅在节点启动时读取，修改后需重启节点生效。
