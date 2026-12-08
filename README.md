# Agibot G2 Robot Adapter

[English](README.md) | [简体中文](README_zh.md)

Forge 2.x / Dora 1.x robot adapter for the **Agibot G2A** wheeled dual-arm humanoid (`body: t2v2`, ROKAE 7-DOF `crsB` dual arms, dual OmniPicker grippers, 5-DOF waist, 3-DOF head, four-wheel-steering omnidirectional chassis).

## Node Interfaces and Wiring

| Entry point | Inputs | Outputs | Typical upstream | Typical downstream |
|---|---|---|---|---|
| `robots-agibot-g2` (real / bridge / mock) | `tick`, `action`, `action/<source>`, `master_state`, `locomotion_command` | `state` | timer / controller / `task_robot` / teleop | policy / `task_robot` / recorder |
| `robots-agibot-g2-bridge` (`bridge_server.py`, py3.10 GDK side) | TCP NDJSON (`127.0.0.1:19850`) | TCP NDJSON | `robots-agibot-g2` (py3.12) | Agibot GDK 3.2.3 (`agibot_gdk`) |

- Command definitions: [pyproject.toml](pyproject.toml) (`robots-agibot-g2`, `robots_agibot_g2`)
- Port & driver definitions: [config.py](src/robots_agibot_g2/config.py) · [codec.py](src/robots_agibot_g2/codec.py) · [driver.py](src/robots_agibot_g2/driver.py) · [main.py](src/robots_agibot_g2/main.py)

### Endpoints and Tool Bindings

- Production nodes: `1` (`robots-agibot-g2`)
- Registered Forge ToolEndpoints: `0`
- Operations: `0`
- Gateway Tool bindings: `0`

This adapter integrates through standard Forge Dora ports (`tick`, `action`, `master_state`, `locomotion_command`, `state`).

### Version Scope

| Branch / Line | Runtime Family | Baseline |
|---|---|---|
| `main` (`2.0.0`) | Forge 2.x / Dora 1.x | Python `>=3.12`, `dora-rs>=1.0.1,<2`, `forge-common>=2.1.0`, `forge-msgs>=2.1.0`, `forge-robot>=2.0.0` |

> [!WARNING]
> This repository can send motion commands to a physical Agibot G2 robot. It is **not** a safety-rated functional-safety system. Read [SAFETY.md](SAFETY.md) before enabling `output_enabled: true` or `chassis_output_enabled: true`.

---

## Verified Hardware Configuration (`G2_t2v2_crsB_omnipicker`)

Verified directly against onboard manifests (`/data/version/*`, `/data/parameters/*`) and live read-only `agibot_gdk 3.2.3` state:

- **Model**: Agibot `G2A` (`body: t2v2`, `arms: crsB` by ROKAE, harmonic reducer, `end_effectors: omnipicker`)
- **Authoritative Onboard URDF**: `/home/agi/app/share/genie_robot_description/urdf/G2_t2v2_crsB/G2_t2v2_crsB_omnipicker.urdf`
- **Firmware / OS**: `genie_g02_rb_2.3.1`, `agibot_gdk 3.2.3`, Linux `aarch64` `PREEMPT_RT`
- **Chassis**: Linkhou four-wheel-steering omnidirectional chassis (`track=0.23 m`, `wheelbase=0.21795 m`, `wheel_radius=0.07 m`), controlled via `agibot_gdk.Pnc.move_chassis(Twist)`
- **Sensors**: 8 cameras (head front RGB-D `640x400`, head stereo L/R `1920x1536`, head fisheye L/R/B `1920x1536`, left/right wrist RGB-D `1280x1056`), front/rear LiDAR, chassis IMU, 8 ultrasonic sensors. Full manifest in [config/hardware_manifest.yaml](config/hardware_manifest.yaml).

### 24 Active Actuators (`AGIBOT_G2_ACTUATOR_ORDER`)

All 24 active joints are revolute and expressed in **radians** (aligned 1:1 with `G2_t2v2_crsB_omnipicker.urdf` and `agibot_gdk`):

| # | Joint Name | Group | Axis | Limits (rad) | Max Vel (rad/s) | Max Effort (N·m) |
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
| 16–22 | `idx61_arm_r_joint1..7` | right_arm | `[0, 0, 1]` | same as left arm | 3.05–3.76 | 18–108 |
| 23 | `idx31_gripper_l_inner_joint1` | left_gripper | `[0, 0, 1]` | `[-0.7854, 0.0000]` | 10.0 | 10 |
| 24 | `idx71_gripper_r_inner_joint1` | right_gripper | `[0, 0, 1]` | `[-0.7854, 0.0000]` | 10.0 | 10 |

**OmniPicker Gripper Contract**:
- Active URDF & SDK joint is a revolute joint in `[-0.7853981633974483, 0.0]` rad (`0.0` = closed, `-pi/4` = fully open; 7 mimic joints per gripper follow automatically in URDF/MJCF).
- [codec.py](src/robots_agibot_g2/codec.py) validates radian values and also provides normalized `[0.0 closed .. 1.0 open]` helpers for teleop/policy layers.

---

## Architecture: Python 3.12 Forge Node ↔ Python 3.10 GDK Bridge

Forge 2.x requires **Python ≥ 3.12**, whereas Agibot GDK 3.2.3 ships a native extension compiled strictly for **Python 3.10 aarch64** (`agibot_gdk.cpython-310-aarch64-linux-gnu.so`). This adapter solves the ABI boundary cleanly with three pluggable transports ([transport.py](src/robots_agibot_g2/transport.py)):

1. **`bridge` (default for real G2)**: Python 3.12 `robots-agibot-g2` communicates over TCP NDJSON with `src/robots_agibot_g2/bridge_server.py` running inside G2's Python 3.10 `gdk` conda environment (zero third-party dependencies on the py3.10 side). Works both locally onboard (`127.0.0.1:19850`) and from an external Forge workstation (`192.168.12.135:19850`).
2. **`direct`**: Calls `agibot_gdk` in-process (when running under a matching Python ABI).
3. **`mock`**: In-memory simulated G2 state for offline CI, unit tests, and Dora smoke tests without hardware.

---

## Installation & Offline Verification

```bash
uv sync --extra test
uv run python -m unittest discover -s tests -v
uv run robots-agibot-g2 --version
uv run robots-agibot-g2 check-config --config config/agibot_g2_mock.yaml.example
uv run robots-agibot-g2 print-state --config config/agibot_g2_mock.yaml.example --seconds 1.0
```

## MuJoCo Simulation & GLB Export

```bash
# Rebuild assets/mjcf/g2_mujoco/{G2.xml,scene.xml} and assets/glb/g2.glb
python scripts/build_mjcf_from_urdf.py
python scripts/export_glb_from_mjcf.py

# Run safe-envelope 24-joint verification + 14-mimic + zero-collision + CoM check
python examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py \
  --mode sweep \
  --safety-profile safe \
  --record validation_output/g2_mujoco_safe_sweep.mp4 \
  --report validation_output/mujoco_24joint_safe_sweep_report.json

# Open interactive MuJoCo 3D viewer window
python examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py --mode viewer
```

## Quick Start on Real G2

1. **Sync URDF & meshes from G2** (needed before MuJoCo conversion):
   ```bash
   ./scripts/sync_urdf_from_g2.sh agi@192.168.12.135
   ```
2. **Run SDK minimal read-only test on G2** (inside G2's Python 3.10 GDK env):
   ```bash
   source /data/project/scripts/activate_gdk_env.sh
   python examples/01_sdk_tests/read_state.py
   ```
3. **Start the Python 3.10 GDK Bridge on G2** (read-only by default):
   ```bash
   ./scripts/start_gdk_bridge_on_g2.sh --host 0.0.0.0 --port 19850
   ```
4. **Connect Forge 2.x Dora node (Python 3.12)**:
   ```bash
   cp config/agibot_g2_real.yaml.example config/agibot_g2_node.yaml
   uv run robots-agibot-g2 print-state --config config/agibot_g2_node.yaml --seconds 2.0
   ```

## Directory Structure

- `assets/{urdf,mjcf,glb,usd}/`: Synced G2 URDF/SRDF, verified MuJoCo MJCF (`g2_mujoco/{G2.xml,scene.xml,G2.png}`), glTF 2.0 Web model (`glb/g2.glb`), and USD placeholder
- `config/`: Verified hardware manifest, real/mock node configs, VR/MDH calibration template
- `src/robots_agibot_g2/`: Forge driver (`driver.py`), specs & YAML loader (`config.py`), gripper codec (`codec.py`), transports (`transport.py`), py3.10 GDK bridge (`bridge_server.py`), Dora CLI (`main.py`)
- `examples/01_sdk_tests/`: Standalone `agibot_gdk` verification scripts (no Dora dependency)
- `examples/02_dora_tests/`: Single-node Dora state/action tests
- `examples/03_workflows/`: Simulation (`mujoco_g2` config skeleton), real motion, homomorphic & VR teleop templates
- `scripts/`: Asset sync and GDK bridge startup scripts
- `tests/`: Hardware-free unit tests covering config, codec, driver safety guards, bridge TCP protocol, and CLI

## Verification Summary & Deferred Scope

- **MuJoCo Safe-Envelope Verification**: 24/24 active joints + 14/14 OmniPicker mimics PASS (`max_err <= 0.0174 rad`), zero convex self-collision/floor contacts (`ncon = 0`) using the 402-pair official SRDF, and CoM strictly inside `±0.14 m × ±0.11 m`. See `validation_output/g2_mujoco_safe_sweep.mp4` and `validation_output/mujoco_24joint_safe_sweep_report.json`.
- **Real G2A Hardware 24-Joint Safe Sweep** (`agibot_gdk 3.2.3`, `range_scale=0.50`, `velocity=0.20 rad/s`, zero faults/collisions): all 24 joints verified (`gripper <= 0.0046 rad`, `head <= 0.0002 rad`, `left/right arms <= 0.0001 rad`, `coupled waist squat/roll/yaw <= 0.0006 rad`), plus 3 live RGB cameras. See `validation_output/real_g2_24joint_sweep_report.json`.
- **Linux Forge 2.x / Dora 1.2.0 Runtime Verification** (isolated `Python 3.12.10` + `dora-rs 1.2.0` + `forge-robot 2.0.0` + `forge-msgs 2.2.0` on G2): **37/37 pytest PASS** against real upstream Forge/Dora packages, plus all 4 Dora single-node dataflows (`dataflow_mock_state.yaml`, `dataflow_action_subscriber.yaml`, `dataflow_end_effector.yaml`, and live read-only `dataflow_real_readonly.yaml` over the py3.10 GDK bridge) and CLI `status`/`print-state` verified cleanly. Full 15-item checklist report: `validation_output/acceptance_checklist_report.md`.
- **Deferred Scope (Confirmed)**: Homomorphic control (G2 has no physical leader arm) and VR teleoperation (`rotation`/`scale`/`t_ee`, to be integrated with an in-house VR node later) are formally deferred for this acceptance cycle; factory ROKAE arm MDH parameters are archived in [config/vr_calibration.yaml.example](config/vr_calibration.yaml.example).

## Known Limitations

- Homomorphic control and VR teleoperation are deferred per acceptance scope (templates are pre-staged under `examples/03_workflows/`).
- Camera streaming is not bundled inside the joint-control Dora node; expose cameras via a dedicated Camera Adapter node following Forge conventions.
