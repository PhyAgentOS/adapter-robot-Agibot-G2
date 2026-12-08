# Validation Output

本地真机 / 仿真验收日志、扫频记录、验收清单和演示视频目录：

- `g2_mujoco_safe_sweep.mp4`：三层安全包络全 24 轴零碰撞 MuJoCo 仿真验收视频（1280×720，含 3 路机载相机画中画与实时 `ncon` / `CoM` HUD）
- `g2_mujoco_overview.png`：6 视角 MuJoCo 构型与机载相机总览图
- `mujoco_24joint_safe_sweep_report.json`：MuJoCo 24 主动 + 14 随动关节安全包络扫频报告
- `real_g2_24joint_sweep_report.json`：G2A 真机全 24 轴安全包络扫频实测报告（`agibot_gdk 3.2.3`，全轴误差 `≤ 0.0046 rad`）
- `acceptance_checklist_report.md`：对照《Robot 接入手册》与《Robots 接入验收》的逐项校验报告
- `acceptance_checklist_screenshot.png`：可直接贴入《Robots 清单》的 15 项验收校验结果汇总截图

*(除本说明外，大容量二进制与现场私有输出在 `.gitignore` 中默认忽略，提交前按团队规范选择归档方式。)*
