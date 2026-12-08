# Scripts

- `sync_urdf_from_g2.sh`: 从 G2 机载 `/home/agi/app/share/genie_robot_description/` 拉取权威 `G2_t2v2_crsB_omnipicker.urdf` 及引用的 67 个 STL meshes 到 `assets/urdf/` 并重写相对路径。
- `start_gdk_bridge_on_g2.sh`: 在 G2 机载 Python 3.10 `gdk` 环境中启动 `bridge_server.py`（默认只读）。
