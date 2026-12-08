# Assets — GLB (`assets/glb/g2.glb`)

本目录包含用于 Web 可视化的 Agibot G2 glTF 2.0 二进制模型：

- `g2.glb`：由 [`scripts/export_glb_from_mjcf.py`](../../scripts/export_glb_from_mjcf.py) 从 `assets/mjcf/g2_mujoco/scene.xml`（待机姿态、双侧 OmniPicker 微张）直接导出。
- 坐标系遵循 glTF 2.0 标准 **Y-up**（`y_min ≈ 0.000 m` 车轮贴地，`y_max ≈ 1.570 m`），包含 51 个可视 mesh 与 5 组 PBR 材质。

## 重新导出命令

```bash
python scripts/export_glb_from_mjcf.py
```
