# Agibot G2 Robot Adapter

[English](README.md) | [简体中文](README_zh.md)

面向 **PhysicalAgentOS（Forge 2.x / Dora 1.x）** 的 **Agibot G2A** 轮式双臂人形机器人驱动适配器（`body: t2v2` + ROKAE 7 轴双臂 `crsB` + 双侧 OmniPicker 夹爪 + 5 轴腰部 + 3 轴头部 + 四轮独立转向全向底盘）。

## 节点接口与接线

| 运行入口 | 输入 | 输出 | 常见上游类型 | 常见下游类型 |
|---|---|---|---|---|
| `robots-agibot-g2`（真机桥接 / 直连 / Mock） | `tick`, `action`, `action/<source>`, `master_state`, `locomotion_command` | `state` | 定时器 / 控制器 / `task_robot` / 遥操 | 策略 / `task_robot` / 录制 |
| `bridge_server.py`（G2 机载 py3.10 GDK 桥） | TCP NDJSON（默认 `127.0.0.1:19850`） | TCP NDJSON | `robots-agibot-g2`（py3.12） | `agibot_gdk 3.2.3` |

- 命令定义：[pyproject.toml](pyproject.toml)（`robots-agibot-g2`、`robots_agibot_g2`）
- 端口与驱动实现：[config.py](src/robots_agibot_g2/config.py) · [codec.py](src/robots_agibot_g2/codec.py) · [driver.py](src/robots_agibot_g2/driver.py) · [main.py](src/robots_agibot_g2/main.py)

### Endpoint 注册与 Tool 映射

- 生产 Node 数：`1`（`robots-agibot-g2`）
- 已注册 Forge ToolEndpoint：`0`
- Operation 数：`0`
- Gateway Tool 绑定：`0`

本节点通过 Forge 标准 Dora 端口（`tick`、`action`、`master_state`、`locomotion_command`、`state`）接入。

### 版本适用范围

| 分支 / 版本 | 运行环境 | 依赖基线 |
|---|---|---|
| `main`（`2.0.0`） | Forge 2.x / Dora 1.x | Python `>=3.12`、`dora-rs>=1.0.1,<2`、`forge-common>=2.1.0`、`forge-msgs>=2.1.0`、`forge-robot>=2.0.0` |

> [!WARNING]
> 本项目可向真实 Agibot G2 机器人发送关节伺服、夹爪与底盘速度指令，但**不是**经过功能安全认证的控制系统。开启 `output_enabled: true` 或 `chassis_output_enabled: true` 前，必须先阅读 [SAFETY.md](SAFETY.md) 并确认物理急停可用。

---

## 1. 已核实的 G2 精确硬件构型

以下参数均直接核验自真机 `/data/version/*`、`/data/parameters/*`、URDF 及 `agibot_gdk 3.2.3` 实时只读状态：

- **整机型号**：Agibot `G2A`（AID 示例 `G2A0005C501070`，软件版本 `genie_g02_rb_2.3.1`，GDK `3.2.3`，`aarch64 PREEMPT_RT`）
- **躯干与双臂**：`body: t2v2`（5 轴腰部 `ZY_R120MAX`/`ZY_R120` + 3 轴头部 `ZY_R48`）；双臂为 **ROKAE（珞石）7 轴谐波臂 `crsB`**
- **末端执行器**：左右均为智元 **OmniPicker** 夹爪（`left_end_model=omnipicker`, `right_end_model=omnipicker`）
- **机载权威 URDF**：`/home/agi/app/share/genie_robot_description/urdf/G2_t2v2_crsB/G2_t2v2_crsB_omnipicker.urdf`
- **底盘**：Linkhou 四轮独立转向全向底盘（轮距 `0.23 m`、轴距 `0.21795 m`、轮半径 `0.07 m`），经 `agibot_gdk.Pnc.move_chassis(Twist)` 接收平面速度 `(vx, vy, wz)`
- **视觉与感知**：8 路相机（头前 RGB-D `640x400`、头左右双目 `1920x1536`、头左/右/后鱼眼 `1920x1536`、左/右腕部 RGB-D `1280x1056`）+ 前后双 LiDAR + 底盘 IMU + 8 路超声波。完整硬件清单见 [config/hardware_manifest.yaml](config/hardware_manifest.yaml)。

## 2. 24 自由度关节顺序、单位、轴向与限位

驱动 `joint_order`、URDF 与仿真 `actuator_order` 严格保持一致，共 **24 个主动旋转关节**，统一使用 **弧度（`radians`）**：

| 序号 | 关节名称 | 分组 | URDF 轴向 | 限位（rad） | 最大速度（rad/s） | 最大力矩（N·m） |
|---|---|---|---|---|---|---|
| 1 | `idx01_body_joint1` | waist | `[0, 1, 0]` | `[-1.0822, 0.0001]` | 1.21 | 50 |
| 2 | `idx02_body_joint2` | waist | `[0, 1, 0]` | `[-0.0001, 2.6530]` | 1.21 | 50 |
| 3 | `idx03_body_joint3` | waist | `[0, 1, 0]` | `[-1.9070, 1.0390]` | 1.21 | 50 |
| 4 | `idx04_body_joint4` | waist | `[1, 0, 0]` | `[-0.4364, 0.4364]` | 1.21 | 50 |
| 5 | `idx05_body_joint5` | waist | `[0, 0, 1]` | `[-3.0456, 3.0456]` | 1.21 | 50 |
| 6 | `idx11_head_joint1` | head | `[0, 0, 1]` | `[-1.5708, 1.5708]` | 2.50 | 50 |
| 7 | `idx12_head_joint2` | head | `[1, 0, 0]` | `[-0.3491, 0.3491]` | 2.50 | 50 |
| 8 | `idx13_head_joint3` | head | `[0, 1, 0]` | `[-0.5236, 0.5236]` | 2.50 | 50 |
| 9–15 | `idx21_arm_l_joint1..7` | left_arm | `[0, 0, 1]` | `j1,3,5: ±3.0718`, `j2: ±2.0595`, `j4: [-2.4959, 1.0123]`, `j6: ±1.0123`, `j7: ±1.5359` | 3.05–3.76 | 18–108 |
| 16–22 | `idx61_arm_r_joint1..7` | right_arm | `[0, 0, 1]` | 与左臂相同 | 3.05–3.76 | 18–108 |
| 23 | `idx31_gripper_l_inner_joint1` | left_gripper | `[0, 0, 1]` | `[-0.7854, 0.0000]` | 10.0 | 10 |
| 24 | `idx71_gripper_r_inner_joint1` | right_gripper | `[0, 0, 1]` | `[-0.7854, 0.0000]` | 10.0 | 10 |

> **零位与正方向说明**：URDF 零位与 GDK 电机零位定义对齐；`idx11/12/13` 严格按真机 `get_joint_states()` 顺序排列（`11 -> 12 -> 13`）。OmniPicker 夹爪主关节范围为 `[-π/4, 0.0]` rad：**`0.0` 为闭合，`-0.7854`（实机实测约 `-0.784`）为全开**，其余 7 个连杆从动关节在 URDF 中通过 `mimic` 联动。[codec.py](src/robots_agibot_g2/codec.py) 提供弧度校验及 `[0.0 闭合 .. 1.0 张开]` 归一化换算。

## 3. 跨 Python 版本桥接架构（py3.12 ↔ py3.10 GDK）

由于 **Forge 2.x 需要 Python ≥ 3.12**，而 G2 机载 **`agibot_gdk 3.2.3` 仅提供 Python 3.10 aarch64 扩展**，本仓在 [transport.py](src/robots_agibot_g2/transport.py) 中提供三种可切换后端：

1. **`bridge`（真机默认）**：Python 3.12 侧运行标准 Forge Dora 节点，通过本地/局域网 TCP NDJSON 连接 G2 上运行在 Python 3.10 `gdk` 环境中的 [bridge_server.py](src/robots_agibot_g2/bridge_server.py)（纯标准库实现，无额外依赖）。
2. **`direct`**：进程内直接调用 `agibot_gdk`（当 Python ABI 匹配时启用）。
3. **`mock`**：内存仿真后端，用于无硬件单元测试与 Dora 离线冒烟测试。

## 4. 安装与离线验证

```bash
uv sync --extra test
uv run python -m unittest discover -s tests -v
uv run robots-agibot-g2 --version
uv run robots-agibot-g2 check-config --config config/agibot_g2_mock.yaml.example
uv run robots-agibot-g2 print-state --config config/agibot_g2_mock.yaml.example --seconds 1.0
```

## 5. 真机与仿真接入命令

- **同步机载 URDF 与 meshes / 重建 MuJoCo MJCF 与 Web GLB**：
  ```bash
  ./scripts/sync_urdf_from_g2.sh agi@192.168.12.135
  python scripts/build_mjcf_from_urdf.py
  python scripts/export_glb_from_mjcf.py
  ```
- **运行 MuJoCo 24 自由度安全包络仿真验收与 3D 交互窗口**：
  ```bash
  # 默认 --safety-profile safe（软限位 + 18 条耦合不等式 + 凸包零碰撞 + CoM 校验）
  python examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py \
    --mode sweep \
    --record validation_output/g2_mujoco_safe_sweep.mp4 \
    --report validation_output/mujoco_24joint_safe_sweep_report.json

  # 交互式 MuJoCo 3D 窗口
  python examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py --mode viewer
  ```
- **Dora 端到端工作流启动命令（需 Forge 2.x Linux 环境）**：
  ```bash
  # 仿真基础动作
  cd examples/03_workflows/simulation/mujoco_g2 && dora build dataflow.yaml --uv && dora run dataflow.yaml --uv
  # 真机基础动作（先保持 output_enabled: false）
  cd examples/03_workflows/real_basic_motion && dora build dataflow.yaml --uv && dora run dataflow.yaml --uv
  # 同构控制（先跑仿真 dataflow_sim.yaml，再跑真机 dataflow_real.yaml）
  cd examples/03_workflows/homomorphic_control && dora build dataflow_sim.yaml --uv && dora run dataflow_sim.yaml --uv
  # VR 遥操（先跑仿真 dataflow_sim.yaml 核对方向与缩放，再跑真机 dataflow_real.yaml）
  cd examples/03_workflows/vr_teleoperation && dora build dataflow_sim.yaml --uv && dora run dataflow_sim.yaml --uv
  ```
- **SDK 最小测试（在 G2 机载 py3.10 `gdk` 环境执行，脱离 Dora）**：
  ```bash
  source /data/project/scripts/activate_gdk_env.sh
  python examples/01_sdk_tests/read_state.py
  python examples/01_sdk_tests/camera_read.py
  python examples/01_sdk_tests/safety_stop.py
  ```
- **启动 G2 机载 py3.10 GDK Bridge**：
  ```bash
  ./scripts/start_gdk_bridge_on_g2.sh --host 0.0.0.0 --port 19850
  ```
- **Dora 单节点离线 / 只读测试**：见 [examples/02_dora_tests/README.md](examples/02_dora_tests/README.md)
- **仿真 / 真机 / 同构 / VR 遥操 Workflow**：见 [examples/03_workflows/README.md](examples/03_workflows/README.md)

## 6. VR 遥操参数与本次验收范围说明

- 本机左/右 ROKAE 臂出厂标定的 MDH 参数已从 `/data/parameters/hardware/{left,right}_arm_dh_params.yaml` 归档到 [config/vr_calibration.yaml.example](config/vr_calibration.yaml.example)。
- **暂缓项说明（已与团队确认）**：
  - **同构控制**：Agibot G2 无物理主臂，本次验收暂缓（已预留仿真/真机模板于 [examples/03_workflows/homomorphic_control/](examples/03_workflows/homomorphic_control/README.md)）。
  - **VR 遥操与 `rotation`/`scale`/`t_ee` 标定**：后续对接自研 VR 节点，本次接入验收不测 VR 遥操（已预留模板于 [examples/03_workflows/vr_teleoperation/](examples/03_workflows/vr_teleoperation/README.md)）。

## 7. 已完成的真机与仿真验收记录

- **MuJoCo 安全包络 24 轴仿真验收**：24/24 主动关节 + 14/14 OmniPicker 随动关节全部 PASS（误差 `≤ 0.0174 rad`、基于 402 对官方 SRDF 的凸包自碰撞与地面碰撞 `ncon = 0`、质心最大偏移 `(0.096, 0.036) m` 位于 `±0.14 × ±0.11 m` 内）。详见 `validation_output/g2_mujoco_safe_sweep.mp4` 与 `validation_output/mujoco_24joint_safe_sweep_report.json`。
- **G2A 真机全 24 轴安全包络验收**（`agibot_gdk 3.2.3`，`range_scale=0.50`, `vel=0.20 rad/s`，零报错、零碰撞）：
  - 双侧 OmniPicker 夹爪（`left_tool` / `right_tool`）：最大误差 `0.0046 rad`
  - 头部 3 轴（`idx11..13`）：最大误差 `0.0002 rad`
  - 左/右 ROKAE 7 轴臂（`idx21..27`, `idx61..67`）：最大误差 `0.0001 rad`
  - 腰部 3 轴耦合蹲起（`idx01..03`）+ 侧倾/转腰（`idx04..05`）：最大误差 `0.0006 rad`
  - 3 路机载 RGB 相机（头前 `640×400`、双腕 `1280×1056` JPEG）均已实机验证通过。详见 `validation_output/real_g2_24joint_sweep_report.json`。
- **Linux Forge 2.x / Dora 1.2.0 实测验收**（G2 机载独立 `Python 3.12.10` + `dora-rs 1.2.0` + `forge-robot 2.0.0` + `forge-msgs 2.2.0`）：
  - 真实上游包全量单元测试 **37/37 PASS**（无 shim）
  - 全部 4 套 Dora 单节点数据流实测通过：`dataflow_mock_state.yaml`、`dataflow_action_subscriber.yaml`、`dataflow_end_effector.yaml` 与真机只读 `dataflow_real_readonly.yaml`（py3.12 Forge/Dora 节点 ↔ py3.10 只读 GDK Bridge ↔ 真机 24 轴实时状态流）
  - 完整 15 项验收校验报告见 `validation_output/acceptance_checklist_report.md`。

## 8. 安全注意事项与已知限制

- 安全规程与三层安全防护（软限位 + 18 条腰/腕耦合不等式 + 凸包/GDK 碰撞保护）见 [SAFETY.md](SAFETY.md)；默认 `output_enabled: false`、`chassis_output_enabled: false`、`safety_profile: safe`、`enable_low_latency: false`。
- **已知限制**：
  1. 同构控制（G2 无主臂）与 VR 遥操（后续接自研节点）经确认本次验收暂缓。
  2. 8 路相机流不耦合在关节控制节点内，需按 Forge 规范通过独立 Camera Adapter 节点发布。
  3. 串联 `adapter-forge-gateway` 的平台级联调在 Linux Forge 2.x 完整运行时环境中执行。
