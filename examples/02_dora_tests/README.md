# 02 — Dora 节点测试

按《Robot 接入手册》§9.2 覆盖 4 类单节点 Dora 测试（状态发布、动作订阅、末端执行器控制、相机 topic）：

## 1. 状态发布测试（`robot_state_publisher`）

```bash
cd examples/02_dora_tests
# 无硬件 Mock 冒烟
dora build dataflow_mock_state.yaml --uv && dora run dataflow_mock_state.yaml --uv

# 真机只读链路（需先在 G2 运行 ./scripts/start_gdk_bridge_on_g2.sh --host 0.0.0.0 --port 19850）
dora run dataflow_real_readonly.yaml --uv
```

## 2. 动作订阅闭环测试（`robot_action_subscriber`）

```bash
cd examples/02_dora_tests
dora run dataflow_action_subscriber.yaml --uv
```

`action_test_source.py` 向 `agibot_g2/action` 发送小幅安全头部正弦指令，并订阅 `agibot_g2/state` 验证闭环跟踪与安全守卫生效。

## 3. 末端执行器测试（`end_effector_test`）

```bash
cd examples/02_dora_tests
dora run dataflow_end_effector.yaml --uv
```

`gripper_test_source.py` 控制左右 OmniPicker 主关节（`idx31_gripper_l_inner_joint1`、`idx71_gripper_r_inner_joint1`）在 `0.0 rad`（闭合）与 `-0.7854 rad`（全开）间循环切换。

## 4. 相机 Topic 测试（`camera_topic_test`）

```bash
cd examples/02_dora_tests
export FORGE_RUNTIME_ROOT=/path/to/forge-runtime
dora run dataflow_camera_topic.yaml --uv
```

验证 `image/head`、`image/wrist_left`、`image/wrist_right` 三路 RGB 数据流发布与订阅正常（真机侧可将 `mujoco` 替换为独立 Camera Adapter 节点）。
