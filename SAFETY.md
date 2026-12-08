# Safety Policy — Agibot G2 Adapter

This repository can send joint servo, gripper, and omnidirectional chassis motion commands to a physical **Agibot G2 (`G2_t2v2_crsB` + OmniPicker)** robot. It is integration software, **not** a safety-rated functional safety controller and does not replace Agibot's onboard safety PLC, collision protection, or physical emergency stops.

## Before Connecting Hardware

1. Verify that the **physical emergency stop (E-stop)** and wireless/handheld stop are within immediate reach and functional.
2. Clear the entire dual-arm + waist + chassis reachable envelope. Keep personnel, carts, cables, and shelving outside the working radius.
3. Confirm the robot software mode is ready for external control (`develop` mode if using cameras, no active `keyboard_teleop` or `check_shelf` process holding PNC/MC control).
4. Inspect `get_whole_body_status()` and `get_motion_control_status()` before enabling motion: confirm `left_arm_estop == False`, `right_arm_estop == False`, all `*_error == 0`, and `collision_pairs_1 == []`.
5. Keep an operator at the physical E-stop at all times. Never run unattended.

## Safe Defaults in This Adapter

- **`output_enabled: false` by default**: The driver starts in **read-only mode** and refuses all `JointCommand` writes until explicitly set to `true` in your site config.
- **`chassis_output_enabled: false` by default**: `LocomotionCommand` is ignored until explicitly enabled in config.
- **`enable_low_latency: false` by default**: Always uses GDK's safe servo channel with onboard collision protection enabled. Do **not** enable `enable_low_latency: true` unless you have a dedicated external safety controller and formal risk assessment.
- **Three-Layer Safe Workspace Envelope (`safety_profile: safe` by default)**:
  1. **Tightened Soft Joint Limits (`AGIBOT_G2_SAFE_SOFT_LIMITS`)**: All 24 joints default to collision-free soft ranges derived from Agibot's onboard `model/*.yaml` (`position_ik`, `head_yaw.yaml`) and verified in MuJoCo for zero torso/chassis self-collision. Operators may tighten individual joints further via `soft_limits:` in YAML (widening past URDF hardware limits is rejected).
  2. **Coupled Joint & Torso-Tilt Guards (`AGIBOT_G2_COUPLED_BOUNDS`)**: Enforces all **18 factory linear inequality constraints** (`A·x ≤ b`) from Agibot's `general_coupled_bound/default.yaml` (waist `idx01..04` + ROKAE `crsB` wrist `j6/j7` diamond) plus a torso pitch stability limit (`|q1 + q2 + q3| ≤ 0.30 rad`), preventing dangerous uncoupled waist bends. Multi-joint step clamping scales deltas proportionally to stay inside the convex safe polytope.
  3. **Collision Protection (Hardware + MuJoCo)**: Hardware keeps `enable_low_latency: false` and `require_safety_gate: true` (GDK onboard collision check); MuJoCo (`assets/mjcf/g2_mujoco/G2.xml`) enables real convex self-collision and floor collision using Agibot's official 402-pair `G2_t2v2_crsB_omnipicker.srdf` exclusion matrix and monitors Center-of-Mass within `±0.14 m × ±0.11 m`.
- **Per-step delta guard (`max_step_rad`)**: Commands requesting a single-step joint jump larger than `max_step_rad` (default `0.05 rad`) are rejected or proportionally clamped according to `step_guard_mode`.
- **Atomic finiteness validation**: Non-finite (`NaN`/`Inf`) values are rejected atomically without partial hardware writes.
- **Dead-man stop on disconnect**: Dropping the TCP bridge connection immediately halts streaming and sends a zero chassis twist (`vx=vy=wz=0`).

## First Hardware Motion Procedure

1. Start in read-only mode (`output_enabled: false`) and run `robots-agibot-g2 print-state` to verify all 24 joint readings match physical posture.
2. Run `examples/01_sdk_tests/read_state.py` to verify `get_whole_body_status()` reports zero errors and `omnipicker` on both wrists.
3. For first actuation, test **one joint at a time** with small displacement (`<= 0.05 rad`) and low speed (`<= 0.2 rad/s`).
4. Verify OmniPicker direction (`0.0 rad = closed`, `-0.7854 rad = open`) without any object in the jaws first.
5. Watch for tracking deviation (if an arm contacts an obstacle, stop streaming immediately to avoid ROKAE over-current faults that require reboot).

## Disclaimer

This software and associated configuration files are provided "AS IS", without warranty of any kind. Operators are solely responsible for risk assessment, workspace guarding, and hardware supervision.
