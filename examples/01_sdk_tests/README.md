# 01 — SDK 最小测试（不依赖 Dora / Forge）

在 G2 机载 Python 3.10 `gdk` 环境下直接调用 `agibot_gdk 3.2.3` 验证硬件通信：

```bash
source /data/project/scripts/activate_gdk_env.sh
```

| 脚本 | 验证项 | 默认安全模式 |
|---|---|---|
| `read_state.py` | 读取全部 22 轴本体关节 + 2 轴 OmniPicker 夹爪 + 全身健康状态 | 纯只读 |
| `move_single_joint.py` | 低速小步进单关节测试（先预览，加 `--execute --confirm-clear` 才下发） | 默认 `--dry-run` |
| `gripper_open_close.py` | OmniPicker 夹爪开合测试（`0.0` 闭 / `-0.75` 开，走 `left_tool` / `right_tool`） | 默认 `--dry-run` |
| `safe_24joint_sweep.py` | 安全包络全 24 轴低速真机验收扫频（腰部 `idx01..03` 耦合蹲起 + 头/双臂/夹爪 + 实时健康监测） | 默认 `--dry-run` |
| `camera_read.py` | 头部 + 左/右腕 RGB 相机读帧与时间戳核查 | 纯只读 |
| `safety_stop.py` | 发送零速度底盘停机并打印急停/碰撞状态 | 安全停机 |

> 真机执行任何动作前请先阅读根目录 [SAFETY.md](../../SAFETY.md)，确认周围无碰撞且物理急停触手可及。
