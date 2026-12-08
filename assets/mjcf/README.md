# Assets — MJCF (`assets/mjcf/g2_mujoco/`)

本目录包含由机载权威 URDF（`assets/urdf/G2_t2v2_crsB_omnipicker.urdf`）经 [`scripts/build_mjcf_from_urdf.py`](../../scripts/build_mjcf_from_urdf.py) 转换并校验的 MuJoCo MJCF 资产：

- `g2_mujoco/G2.xml`：Agibot G2 本体 MJCF 模型
  - `gravcomp="1"` 重力补偿与分级调优的 24 个 `<position>` 执行器（顺序严格匹配 `AGIBOT_G2_ACTUATOR_ORDER`）
  - 14 个 OmniPicker `<equality><joint>` 随动约束（左右各 7 个连杆）
  - 3 路机载 RGB 相机（`head_front_rgb`、`hand_left_rgb`、`hand_right_rgb`，已从 ROS optical 坐标系转换为 MuJoCo OpenGL 相机坐标系）
- `g2_mujoco/scene.xml`：PhysicalAgentOS 标准仿真场景（`<attach model="RobotModel" body="base_link" prefix="item_1/" />`，车轮贴合 `z=0` 地面，配 `front`/`angle`/`side`/`top` 4 路外部视角）
- `g2_mujoco/assets/`：67 个几何 mesh（58 个 STL + 9 个由 Collada `.dae` 转换的 OmniPicker `.obj`）
- `g2_mujoco/G2.png`：标准构型渲染预览图

## 重新构建命令

```bash
python scripts/build_mjcf_from_urdf.py
```
