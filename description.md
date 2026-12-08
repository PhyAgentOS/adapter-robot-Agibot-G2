# agibot_g2 构型说明

## 构型概览

![Agibot G2 MuJoCo 构型预览](assets/mjcf/g2_mujoco/G2.png)

Agibot G2A（智元远征/精灵 G2，`body: t2v2`）轮式双臂人形机器人，搭载双侧 7 自由度 ROKAE `crsB` 谐波机械臂、双侧智元 OmniPicker 夹爪、5 自由度腰部、3 自由度头部、四轮独立转向全向底盘及 8 路视觉传感器。

- **构型类别**：轮式双臂人形机器人（Wheeled Dual-Arm Humanoid）
- **实机验证型号**：`G2A`（`body: t2v2` / `arms: crsB (ROKAE)` / `end_effectors: omnipicker`）
- **主动控制自由度**：24 轴关节执行器（5 腰 + 3 头 + 7 左臂 + 7 右臂 + 2 夹爪）+ 3 自由度平面底盘速度（`vx, vy, wz`）

## 支持引擎

| 引擎 | 支持情况 | 依据 |
|---|---|---|
| 真机 | 支持（SDK 最小测试、3 路相机、只读 GDK Bridge 及全 24 轴安全包络扫频均已实机验证通过） | `src/robots_agibot_g2/`、`validation_output/real_g2_24joint_sweep_report.json` |
| MuJoCo | 支持（24/24 主动关节 + 14/14 夹爪随动关节安全包络零碰撞扫频已通过） | `assets/mjcf/g2_mujoco/{G2.xml,scene.xml}`、`validation_output/g2_mujoco_safe_sweep.mp4` |
| Isaac Sim / Isaac Lab | 预留 | `assets/usd/` |

## 模型资产

- `assets/urdf/G2_t2v2_crsB_omnipicker.urdf` 与 `G2_t2v2_crsB_omnipicker.srdf`（已从机载 `/home/agi/app/share/genie_robot_description/` 同步，含 67 个 STL/DAE meshes 与 402 对碰撞豁免）
- `assets/mjcf/g2_mujoco/`（已由 `scripts/build_mjcf_from_urdf.py` 生成并校验：`G2.xml`、`scene.xml`、`G2.png`、`assets/` 67 个 STL/OBJ meshes）
- `assets/glb/g2.glb`（已由 `scripts/export_glb_from_mjcf.py` 导出，glTF 2.0 Y-up，51 个可视 mesh 与 5 组 PBR 材质）
- `assets/usd/`（预留）

> “支持”仅表示仓库中存在对应驱动、模型或可执行工作流；实际运行仍需满足硬件、GDK 与运行环境要求。
