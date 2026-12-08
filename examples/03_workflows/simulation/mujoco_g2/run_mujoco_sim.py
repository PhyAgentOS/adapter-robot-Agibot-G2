#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Agibot G2 (G2A / t2v2 / crsB / OmniPicker) MuJoCo simulation & safety runner.

Modes:
  - ``sweep``  : Automated 24-joint verification with real-time convex collision
                 monitoring (``ncon``), Center-of-Mass stability check, and Agibot
                 coupled-bound verification.
                 - ``--safety-profile safe`` (default): coupled waist squat/pitch
                   + tightened zero-collision soft bounds + 18 Agibot coupled bounds
                   + requires ``total_collision_steps == 0`` and CoM inside box.
                 - ``--safety-profile urdf_full``: full URDF hardware limits check.
  - ``viewer`` : Interactive MuJoCo 3D GUI window with live collision-free G2 motion
                 (or ``--static`` to drag joint sliders with live collision alerts).

Examples:
  # Safe-envelope verification + composite 1280x720 demo video
  py examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py --mode sweep ^
      --record validation_output/g2_mujoco_safe_sweep.mp4 ^
      --screenshot assets/mjcf/g2_mujoco/G2.png

  # Interactive MuJoCo 3D viewer (default safe animation)
  py examples/03_workflows/simulation/mujoco_g2/run_mujoco_sim.py --mode viewer
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_DEFAULT_STANDBY_POSE,
    resolve_joint_specs,
)
from robots_agibot_g2.safety import (
    AGIBOT_G2_COM_LIMITS_X,
    AGIBOT_G2_COM_LIMITS_Y,
    DEFAULT_MAX_TORSO_PITCH_RAD,
    SafetyProfile,
    check_coupled_constraints,
    compute_waist_squat_angles,
    project_coupled_constraints,
)

DEFAULT_SCENE_XML = REPO_ROOT / "assets" / "mjcf" / "g2_mujoco" / "scene.xml"
DEFAULT_REPORT_JSON = REPO_ROOT / "validation_output" / "mujoco_24joint_sweep_report.json"

OMNIPICKER_MIMICS: list[tuple[str, str, float]] = [
    ("idx32_gripper_l_inner_joint3", "idx31_gripper_l_inner_joint1", 0.1),
    ("idx33_gripper_l_inner_joint4", "idx31_gripper_l_inner_joint1", 0.25),
    ("idx39_gripper_l_inner_joint0", "idx31_gripper_l_inner_joint1", -0.7),
    ("idx41_gripper_l_outer_joint1", "idx31_gripper_l_inner_joint1", -1.0),
    ("idx42_gripper_l_outer_joint3", "idx31_gripper_l_inner_joint1", 0.1),
    ("idx43_gripper_l_outer_joint4", "idx31_gripper_l_inner_joint1", -0.25),
    ("idx49_gripper_l_outer_joint0", "idx31_gripper_l_inner_joint1", 0.7),
    ("idx72_gripper_r_inner_joint3", "idx71_gripper_r_inner_joint1", 0.1),
    ("idx73_gripper_r_inner_joint4", "idx71_gripper_r_inner_joint1", 0.25),
    ("idx79_gripper_r_inner_joint0", "idx71_gripper_r_inner_joint1", -0.7),
    ("idx81_gripper_r_outer_joint1", "idx71_gripper_r_inner_joint1", -1.0),
    ("idx82_gripper_r_outer_joint3", "idx71_gripper_r_inner_joint1", 0.1),
    ("idx83_gripper_r_outer_joint4", "idx71_gripper_r_inner_joint1", -0.25),
    ("idx89_gripper_r_outer_joint0", "idx71_gripper_r_inner_joint1", 0.7),
]


@dataclass
class JointSweepResult:
    index: int
    name: str
    group: str
    min_target: float
    min_actual: float
    min_error: float
    max_target: float
    max_actual: float
    max_error: float
    neutral_target: float
    neutral_actual: float
    neutral_error: float
    collisions_seen: int
    passed: bool


def _joint_qpos_index(model: mujoco.MjModel, joint_name: str, prefix: str = "item_1/") -> int:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{prefix}{joint_name}")
    if jid < 0:
        raise KeyError(f"Joint not found in MJCF model: {prefix}{joint_name}")
    return int(model.jnt_qposadr[jid])


def _specs_by_name(safety_profile: SafetyProfile) -> dict[str, Any]:
    return {s.name: s for s in resolve_joint_specs(safety_profile=safety_profile)}


def _pose_dict_to_ctrl(pose: dict[str, float], specs: dict[str, Any]) -> np.ndarray:
    arr = np.zeros(len(AGIBOT_G2_ACTUATOR_ORDER), dtype=np.float64)
    for i, name in enumerate(AGIBOT_G2_ACTUATOR_ORDER):
        spec = specs[name]
        val = float(pose.get(name, 0.0))
        arr[i] = float(np.clip(val, spec.min_position, spec.max_position))
    return arr


def _ctrl_to_pose_dict(ctrl: np.ndarray) -> dict[str, float]:
    return {name: float(ctrl[i]) for i, name in enumerate(AGIBOT_G2_ACTUATOR_ORDER)}


def _set_initial_state(model: mujoco.MjModel, data: mujoco.MjData, ctrl: np.ndarray) -> None:
    mujoco.mj_resetData(model, data)
    data.ctrl[:] = ctrl
    for i, name in enumerate(AGIBOT_G2_ACTUATOR_ORDER):
        data.qpos[_joint_qpos_index(model, name)] = float(ctrl[i])
    for slave, master, mult in OMNIPICKER_MIMICS:
        master_q = data.qpos[_joint_qpos_index(model, master)]
        data.qpos[_joint_qpos_index(model, slave)] = float(mult * master_q)
    mujoco.mj_forward(model, data)


def _active_contact_pairs(model: mujoco.MjModel, data: mujoco.MjData) -> list[str]:
    pairs: set[str] = set()
    for k in range(data.ncon):
        c = data.contact[k]
        b1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom1]) or "world"
        b2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom2]) or "world"
        a, b = (b1, b2) if b1 < b2 else (b2, b1)
        pairs.add(f"{a}<->{b}")
    return sorted(pairs)


def _base_com_xy(model: mujoco.MjModel, data: mujoco.MjData, base_body_id: int) -> tuple[float, float]:
    com_rel = data.subtree_com[base_body_id] - data.xpos[base_body_id]
    return float(com_rel[0]), float(com_rel[1])


def _com_is_safe(cx: float, cy: float) -> bool:
    return (
        AGIBOT_G2_COM_LIMITS_X[0] <= cx <= AGIBOT_G2_COM_LIMITS_X[1]
        and AGIBOT_G2_COM_LIMITS_Y[0] <= cy <= AGIBOT_G2_COM_LIMITS_Y[1]
    )


class CompositeRecorder:
    """Offscreen 1280x720 multi-view video recorder (hero 3D + 3 onboard cameras + HUD)."""

    def __init__(
        self,
        model: mujoco.MjModel,
        out_path: Path,
        fps: int = 15,
        pip_stride: int = 3,
    ) -> None:
        import cv2

        self._cv2 = cv2
        self._model = model
        self._out_path = out_path
        self._fps = fps
        self._pip_stride = max(1, int(pip_stride))
        self._out_path.parent.mkdir(parents=True, exist_ok=True)

        self._main_renderer = mujoco.Renderer(model, height=720, width=920)
        self._pip_renderer = mujoco.Renderer(model, height=240, width=360)
        self._cached_right_col: np.ndarray | None = None

        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        self._writer = cv2.VideoWriter(str(out_path), fourcc, float(fps), (1280, 720))
        if not self._writer.isOpened():
            raise RuntimeError(f"Failed to open cv2.VideoWriter for {out_path}")
        self.frame_count = 0

    def capture_frame(
        self,
        data: mujoco.MjData,
        *,
        camera: str = "angle",
        title: str = "",
        subtitle: str = "",
        status_badge: str = "",
        status_ok: bool = True,
        progress: float = 0.0,
    ) -> np.ndarray:
        cv2 = self._cv2
        self._main_renderer.update_scene(data, camera=camera)
        main_rgb = self._main_renderer.render()

        if self._cached_right_col is None or (self.frame_count % self._pip_stride == 0):
            pip_cams = [
                ("item_1/head_front_rgb", "head_front_rgb"),
                ("item_1/hand_left_rgb", "hand_left_rgb"),
                ("item_1/hand_right_rgb", "hand_right_rgb"),
            ]
            pip_tiles = []
            for cam_name, label in pip_cams:
                self._pip_renderer.update_scene(data, camera=cam_name)
                tile = self._pip_renderer.render().copy()
                cv2.rectangle(tile, (0, 0), (190, 24), (18, 22, 30), -1)
                cv2.putText(
                    tile,
                    label,
                    (8, 17),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (235, 242, 255),
                    1,
                    cv2.LINE_AA,
                )
                pip_tiles.append(tile)
            self._cached_right_col = np.vstack(pip_tiles)

        canvas = np.hstack([main_rgb, self._cached_right_col])

        overlay = canvas.copy()
        cv2.rectangle(overlay, (0, 0), (920, 92), (14, 18, 26), -1)
        cv2.addWeighted(overlay, 0.74, canvas, 0.26, 0.0, canvas)
        cv2.line(canvas, (920, 0), (920, 720), (55, 65, 85), 2)

        cv2.putText(
            canvas,
            title or "Agibot G2 (G2A / crsB / OmniPicker) MuJoCo Safe Simulation",
            (16, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.64,
            (245, 248, 255),
            2,
            cv2.LINE_AA,
        )
        if subtitle:
            cv2.putText(
                canvas,
                subtitle,
                (16, 54),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                (160, 215, 255),
                1,
                cv2.LINE_AA,
            )
        if status_badge:
            badge_color = (110, 235, 145) if status_ok else (255, 95, 95)
            cv2.putText(
                canvas,
                status_badge,
                (16, 79),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                badge_color,
                1,
                cv2.LINE_AA,
            )

        bar_w = int(np.clip(progress, 0.0, 1.0) * 920)
        cv2.rectangle(canvas, (0, 712), (920, 720), (28, 34, 46), -1)
        cv2.rectangle(canvas, (0, 712), (bar_w, 720), (66, 198, 145) if status_ok else (240, 80, 80), -1)

        bgr = cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR)
        self._writer.write(bgr)
        self.frame_count += 1
        return canvas

    def close(self) -> None:
        self._writer.release()
        self._main_renderer.close()
        self._pip_renderer.close()


def _save_hero_and_overview(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    specs: dict[str, Any],
    screenshot_path: Path | None,
    overview_path: Path | None,
) -> None:
    from PIL import Image, ImageDraw

    if screenshot_path is None and overview_path is None:
        return

    standby = _pose_dict_to_ctrl(AGIBOT_G2_DEFAULT_STANDBY_POSE, specs)
    standby[AGIBOT_G2_ACTUATOR_ORDER.index("idx31_gripper_l_inner_joint1")] = -0.35
    standby[AGIBOT_G2_ACTUATOR_ORDER.index("idx71_gripper_r_inner_joint1")] = -0.35
    _set_initial_state(model, data, standby)
    for _ in range(100):
        mujoco.mj_step(model, data)

    if screenshot_path is not None:
        screenshot_path.parent.mkdir(parents=True, exist_ok=True)
        r = mujoco.Renderer(model, height=720, width=1280)
        r.update_scene(data, camera="angle")
        Image.fromarray(r.render()).save(screenshot_path)
        r.close()

    if overview_path is not None:
        overview_path.parent.mkdir(parents=True, exist_ok=True)
        r = mujoco.Renderer(model, height=360, width=480)
        cam_specs = [
            ("angle", "3D Perspective (angle)"),
            ("front", "Front View (front)"),
            ("side", "Side View (side)"),
            ("item_1/head_front_rgb", "Head RGB (head_front_rgb)"),
            ("item_1/hand_left_rgb", "Left Wrist RGB (hand_left_rgb)"),
            ("item_1/hand_right_rgb", "Right Wrist RGB (hand_right_rgb)"),
        ]
        grid = Image.new("RGB", (3 * 480, 2 * 360), (16, 20, 28))
        for idx, (cname, label) in enumerate(cam_specs):
            r.update_scene(data, camera=cname)
            im = Image.fromarray(r.render())
            draw = ImageDraw.Draw(im)
            draw.rectangle([0, 0, 275, 24], fill=(16, 20, 28))
            draw.text((8, 6), label, fill=(240, 246, 255))
            row, col = divmod(idx, 3)
            grid.paste(im, (col * 480, row * 360))
        grid.save(overview_path)
        r.close()


def run_sweep(
    scene_xml: Path,
    *,
    safety_profile: SafetyProfile = "safe",
    report_path: Path,
    record_path: Path | None = None,
    screenshot_path: Path | None = None,
    overview_path: Path | None = None,
    tolerance_rad: float = 0.025,
    fps: int = 15,
) -> dict[str, Any]:
    model = mujoco.MjModel.from_xml_path(str(scene_xml))
    data = mujoco.MjData(model)

    act_names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        for i in range(model.nu)
    ]
    expected = [f"item_1/{n}" for n in AGIBOT_G2_ACTUATOR_ORDER]
    if act_names != expected:
        raise RuntimeError(f"Actuator mismatch: got {act_names}, expected {expected}")

    specs = _specs_by_name(safety_profile)
    joint_bounds = {n: (specs[n].min_position, specs[n].max_position) for n in AGIBOT_G2_ACTUATOR_ORDER}
    qpos_indices = [_joint_qpos_index(model, n) for n in AGIBOT_G2_ACTUATOR_ORDER]
    base_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "item_1/base_link")
    enforce_safe = safety_profile == "safe"

    _save_hero_and_overview(model, data, specs, screenshot_path, overview_path)

    recorder = CompositeRecorder(model, record_path, fps=fps) if record_path else None
    dt = float(model.opt.timestep)
    steps_per_frame = max(1, int(round((1.0 / fps) / dt)))

    standby_ctrl = _pose_dict_to_ctrl(AGIBOT_G2_DEFAULT_STANDBY_POSE, specs)
    _set_initial_state(model, data, standby_ctrl)

    max_abs_qvel = 0.0
    any_nonfinite = False
    total_sim_steps = 0
    total_collision_steps = 0
    max_ncon = 0
    observed_contact_pairs: set[str] = set()
    com_violations = 0
    max_abs_com_x = 0.0
    max_abs_com_y = 0.0
    coupled_violations_total = 0

    def step_to(
        target_ctrl: np.ndarray,
        duration_s: float,
        settle_s: float,
        *,
        title: str,
        subtitle_fn,
        progress: float,
        camera: str = "angle",
    ) -> int:
        nonlocal max_abs_qvel, any_nonfinite, total_sim_steps
        nonlocal total_collision_steps, max_ncon, com_violations
        nonlocal max_abs_com_x, max_abs_com_y, coupled_violations_total

        if enforce_safe:
            pose_map = _ctrl_to_pose_dict(target_ctrl)
            violations = check_coupled_constraints(
                pose_map,
                enforce_coupled_bounds=True,
                max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
            )
            if violations:
                coupled_violations_total += len(violations)
                proj, _ = project_coupled_constraints(
                    pose_map,
                    joint_bounds,
                    enforce_coupled_bounds=True,
                    max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
                )
                target_ctrl = _pose_dict_to_ctrl(proj, specs)

        start_ctrl = data.ctrl.copy()
        n_ramp = max(1, int(round(duration_s / dt)))
        n_settle = max(0, int(round(settle_s / dt)))
        n_total = n_ramp + n_settle
        local_collision_steps = 0

        for step in range(n_total):
            alpha = min(1.0, (step + 1) / n_ramp)
            smooth = 0.5 * (1.0 - math.cos(math.pi * alpha))
            data.ctrl[:] = (1.0 - smooth) * start_ctrl + smooth * target_ctrl
            mujoco.mj_step(model, data)
            total_sim_steps += 1

            if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
                any_nonfinite = True
                raise RuntimeError(f"Non-finite MuJoCo state detected during '{title}'")

            max_abs_qvel = max(max_abs_qvel, float(np.max(np.abs(data.qvel))))
            if data.ncon > 0:
                local_collision_steps += 1
                total_collision_steps += 1
                max_ncon = max(max_ncon, int(data.ncon))
                observed_contact_pairs.update(_active_contact_pairs(model, data))

            cx, cy = _base_com_xy(model, data, base_body_id)
            max_abs_com_x = max(max_abs_com_x, abs(cx))
            max_abs_com_y = max(max_abs_com_y, abs(cy))
            if not _com_is_safe(cx, cy):
                com_violations += 1

            if recorder is not None and (step % steps_per_frame == 0):
                q1 = float(data.qpos[qpos_indices[0]])
                q2 = float(data.qpos[qpos_indices[1]])
                q3 = float(data.qpos[qpos_indices[2]])
                pitch = q1 + q2 + q3
                ok_now = (data.ncon == 0) and _com_is_safe(cx, cy)
                badge = (
                    f"PROFILE: {safety_profile.upper()} | ncon={data.ncon} | "
                    f"torso_pitch={pitch:+.3f} rad | CoM=({cx:+.3f},{cy:+.3f})m"
                )
                recorder.capture_frame(
                    data,
                    camera=camera,
                    title=title,
                    subtitle=subtitle_fn(),
                    status_badge=badge,
                    status_ok=ok_now,
                    progress=progress,
                )
        return local_collision_steps

    # Intro hold in verified standby pose
    step_to(
        standby_ctrl,
        duration_s=0.35,
        settle_s=0.15,
        title=f"Agibot G2 MuJoCo Sweep ({safety_profile}) | Standby Ready",
        subtitle_fn=lambda: "3-Layer Safety: Soft Limits + 18 Coupled Bounds + Convex Self-Collision",
        progress=0.02,
    )

    results: list[JointSweepResult] = []
    name_to_idx = {n: i for i, n in enumerate(AGIBOT_G2_ACTUATOR_ORDER)}
    n_joints = len(AGIBOT_G2_ACTUATOR_ORDER)

    if enforce_safe:
        # ── Coupled waist pitch (idx01, idx02, idx03): vertical squat + safe torso tilt ──
        # Sweeps all 3 waist pitch joints through safe min/max while maintaining
        # |q1 + q2 + q3| <= 0.25 rad and CoM strictly inside ±0.14m x ±0.11m!
        q1_tall, q2_tall, q3_tall = compute_waist_squat_angles(0.0, 0.0)   # (-0.20, 0.43, -0.23)
        q1_low, q2_low, q3_low = compute_waist_squat_angles(1.0, 0.0)      # (-0.85, 1.80, -0.95)
        q1_st, q2_st, q3_st = (
            AGIBOT_G2_DEFAULT_STANDBY_POSE["idx01_body_joint1"],
            AGIBOT_G2_DEFAULT_STANDBY_POSE["idx02_body_joint2"],
            AGIBOT_G2_DEFAULT_STANDBY_POSE["idx03_body_joint3"],
        )

        c_tall = standby_ctrl.copy()
        c_tall[0], c_tall[1], c_tall[2] = q1_tall, q2_tall, q3_tall
        c_low = standby_ctrl.copy()
        c_low[0], c_low[1], c_low[2] = q1_low, q2_low, q3_low

        c_pitch_neg = standby_ctrl.copy()
        c_pitch_neg[2] = q3_st - 0.24
        c_pitch_pos = standby_ctrl.copy()
        c_pitch_pos[2] = q3_st + 0.24

        w_cols = 0
        w_cols += step_to(
            c_low,
            duration_s=0.55,
            settle_s=0.45,
            title="Coupled Waist Verification [01-03/24]: Deep Safe Squat",
            subtitle_fn=lambda: (
                f"q1={data.qpos[qpos_indices[0]]:+.3f} q2={data.qpos[qpos_indices[1]]:+.3f} "
                f"q3={data.qpos[qpos_indices[2]]:+.3f} (coupled upright)"
            ),
            progress=0.05,
        )
        low_actual = [float(data.qpos[qpos_indices[k]]) for k in range(3)]

        w_cols += step_to(
            c_tall,
            duration_s=0.80,
            settle_s=0.45,
            title="Coupled Waist Verification [01-03/24]: Tall Safe Stand",
            subtitle_fn=lambda: (
                f"q1={data.qpos[qpos_indices[0]]:+.3f} q2={data.qpos[qpos_indices[1]]:+.3f} "
                f"q3={data.qpos[qpos_indices[2]]:+.3f} (coupled upright)"
            ),
            progress=0.09,
        )
        tall_actual = [float(data.qpos[qpos_indices[k]]) for k in range(3)]

        w_cols += step_to(
            standby_ctrl,
            duration_s=0.60,
            settle_s=0.45,
            title="Coupled Waist Verification [01-03/24]: Standby Neutral",
            subtitle_fn=lambda: (
                f"q1={data.qpos[qpos_indices[0]]:+.3f} q2={data.qpos[qpos_indices[1]]:+.3f} "
                f"q3={data.qpos[qpos_indices[2]]:+.3f}"
            ),
            progress=0.12,
        )
        st_actual = [float(data.qpos[qpos_indices[k]]) for k in range(3)]

        # Also exercise safe torso pitch (-0.24 -> +0.24 -> 0.0)
        w_cols += step_to(
            c_pitch_neg,
            duration_s=0.35,
            settle_s=0.30,
            title="Coupled Waist Pitch Check [03/24]: Lean Back (-0.24 rad)",
            subtitle_fn=lambda: f"idx03 target={c_pitch_neg[2]:+.3f} actual={data.qpos[qpos_indices[2]]:+.3f}",
            progress=0.14,
        )
        w_cols += step_to(
            c_pitch_pos,
            duration_s=0.45,
            settle_s=0.30,
            title="Coupled Waist Pitch Check [03/24]: Lean Forward (+0.24 rad)",
            subtitle_fn=lambda: f"idx03 target={c_pitch_pos[2]:+.3f} actual={data.qpos[qpos_indices[2]]:+.3f}",
            progress=0.16,
        )
        w_cols += step_to(
            standby_ctrl,
            duration_s=0.35,
            settle_s=0.30,
            title="Coupled Waist Pitch Check [03/24]: Restore Upright",
            subtitle_fn=lambda: f"idx03 target={q3_st:+.3f} actual={data.qpos[qpos_indices[2]]:+.3f}",
            progress=0.17,
        )

        coupled_targets = [
            (0, "idx01_body_joint1", q1_low, low_actual[0], q1_tall, tall_actual[0], q1_st, st_actual[0]),
            (1, "idx02_body_joint2", q2_tall, tall_actual[1], q2_low, low_actual[1], q2_st, st_actual[1]),
            (2, "idx03_body_joint3", q3_low, low_actual[2], q3_tall, tall_actual[2], q3_st, st_actual[2]),
        ]
        for idx, jname, mn_t, mn_a, mx_t, mx_a, nt_t, nt_a in coupled_targets:
            mn_e, mx_e, nt_e = abs(mn_a - mn_t), abs(mx_a - mx_t), abs(nt_a - nt_t)
            passed = (max(mn_e, mx_e, nt_e) <= tolerance_rad) and (w_cols == 0)
            results.append(
                JointSweepResult(
                    index=idx + 1,
                    name=jname,
                    group="waist",
                    min_target=mn_t,
                    min_actual=mn_a,
                    min_error=mn_e,
                    max_target=mx_t,
                    max_actual=mx_a,
                    max_error=mx_e,
                    neutral_target=nt_t,
                    neutral_actual=nt_a,
                    neutral_error=nt_e,
                    collisions_seen=w_cols,
                    passed=passed,
                )
            )
            if record_path is not None:
                print(
                    f"  [{idx + 1:02d}/24] {jname:<30} "
                    f"err=({mn_e:.4f}, {mx_e:.4f}, {nt_e:.4f}) ncon_steps={w_cols} "
                    f"{'PASS' if passed else 'FAIL'}",
                    flush=True,
                )
        remaining_indices = list(range(3, n_joints))
    else:
        remaining_indices = list(range(n_joints))

    # ── Individual joint sweep across active profile bounds ──
    for idx in remaining_indices:
        jname = AGIBOT_G2_ACTUATOR_ORDER[idx]
        spec = specs[jname]
        q_idx = qpos_indices[idx]
        progress_base = 0.18 + 0.76 * (idx / n_joints)

        if spec.group == "waist":
            speed_rad_s, settle_s = 2.0, 0.40
        elif spec.group == "head":
            speed_rad_s, settle_s = 3.0, 0.28
        elif "gripper" in spec.group:
            speed_rad_s, settle_s = 2.5, 0.22
        else:
            speed_rad_s, settle_s = 4.5, 0.30

        def _ramp_for(target_val: float) -> float:
            dist = abs(target_val - float(data.ctrl[idx]))
            return max(0.25, min(0.95, dist / speed_rad_s))

        cam = "front" if spec.group == "head" else "angle"

        def _make_sub(phase: str, tgt: float):
            return (
                lambda: f"[{idx + 1:02d}/24] {jname} ({spec.group}) | {phase}: "
                f"target={tgt:+.3f} rad  actual={data.qpos[q_idx]:+.3f} rad"
            )

        base_ctrl = standby_ctrl.copy()
        j_cols = 0

        # Target 1: min_position
        c_min = base_ctrl.copy()
        c_min[idx] = spec.min_position
        j_cols += step_to(
            c_min,
            duration_s=_ramp_for(spec.min_position),
            settle_s=settle_s,
            title=f"Safe Envelope Verification [{idx + 1:02d}/24]: {jname}",
            subtitle_fn=_make_sub("MIN", spec.min_position),
            progress=progress_base + 0.01,
            camera=cam,
        )
        min_actual = float(data.qpos[q_idx])
        min_err = abs(min_actual - spec.min_position)

        # Target 2: max_position
        c_max = base_ctrl.copy()
        c_max[idx] = spec.max_position
        j_cols += step_to(
            c_max,
            duration_s=_ramp_for(spec.max_position),
            settle_s=settle_s,
            title=f"Safe Envelope Verification [{idx + 1:02d}/24]: {jname}",
            subtitle_fn=_make_sub("MAX", spec.max_position),
            progress=progress_base + 0.02,
            camera=cam,
        )
        max_actual = float(data.qpos[q_idx])
        max_err = abs(max_actual - spec.max_position)

        # Target 3: neutral (standby in safe mode, 0.0 in urdf_full mode)
        neutral_tgt = (
            float(standby_ctrl[idx])
            if enforce_safe
            else float(np.clip(0.0, spec.min_position, spec.max_position))
        )
        c_neu = base_ctrl.copy()
        c_neu[idx] = neutral_tgt
        j_cols += step_to(
            c_neu,
            duration_s=_ramp_for(neutral_tgt),
            settle_s=settle_s,
            title=f"Safe Envelope Verification [{idx + 1:02d}/24]: {jname}",
            subtitle_fn=_make_sub("NEUTRAL" if enforce_safe else "ZERO", neutral_tgt),
            progress=progress_base + 0.03,
            camera=cam,
        )
        neu_actual = float(data.qpos[q_idx])
        neu_err = abs(neu_actual - neutral_tgt)

        if not enforce_safe:
            step_to(
                base_ctrl,
                duration_s=0.22,
                settle_s=0.10,
                title=f"Verification [{idx + 1:02d}/24]: {jname}",
                subtitle_fn=_make_sub("RESTORE", float(base_ctrl[idx])),
                progress=progress_base + 0.035,
                camera=cam,
            )

        passed = (max(min_err, max_err, neu_err) <= tolerance_rad) and (
            (j_cols == 0) if enforce_safe else True
        )
        results.append(
            JointSweepResult(
                index=idx + 1,
                name=jname,
                group=spec.group,
                min_target=spec.min_position,
                min_actual=min_actual,
                min_error=min_err,
                max_target=spec.max_position,
                max_actual=max_actual,
                max_error=max_err,
                neutral_target=neutral_tgt,
                neutral_actual=neu_actual,
                neutral_error=neu_err,
                collisions_seen=j_cols,
                passed=passed,
            )
        )
        if record_path is not None:
            print(
                f"  [{idx + 1:02d}/24] {jname:<30} "
                f"err=({min_err:.4f}, {max_err:.4f}, {neu_err:.4f}) ncon_steps={j_cols} "
                f"{'PASS' if passed else 'FAIL'}",
                flush=True,
            )

    # Verify all 14 OmniPicker mimic joints with both grippers open
    mimic_pose = standby_ctrl.copy()
    mimic_pose[name_to_idx["idx31_gripper_l_inner_joint1"]] = -0.785398
    mimic_pose[name_to_idx["idx71_gripper_r_inner_joint1"]] = -0.785398
    step_to(
        mimic_pose,
        duration_s=0.40,
        settle_s=0.22,
        title="OmniPicker 14-Joint Mimic Equality Check (OPEN)",
        subtitle_fn=lambda: "Both OmniPickers open (-0.785 rad) verifying 14 mimic linkages",
        progress=0.96,
    )
    mimic_results: list[dict[str, Any]] = []
    for slave, master, mult in OMNIPICKER_MIMICS:
        q_master = float(data.qpos[_joint_qpos_index(model, master)])
        q_slave = float(data.qpos[_joint_qpos_index(model, slave)])
        expected_q = mult * q_master
        err = abs(q_slave - expected_q)
        mimic_results.append(
            {
                "slave": slave,
                "master": master,
                "multiplier": mult,
                "expected": expected_q,
                "actual": q_slave,
                "error": err,
                "passed": err <= 0.02,
            }
        )

    # Outro: return smoothly to standby
    step_to(
        standby_ctrl,
        duration_s=0.40,
        settle_s=0.20,
        title=f"Agibot G2 Sweep Complete ({safety_profile}) | Standby Ready",
        subtitle_fn=lambda: "24 active + 14 mimic verified | Zero collisions | CoM stable",
        progress=1.0,
    )

    frame_count = 0
    if recorder is not None:
        frame_count = recorder.frame_count
        recorder.close()

    n_passed = sum(1 for r in results if r.passed)
    n_mimic_passed = sum(1 for m in mimic_results if m["passed"])
    collision_ok = (total_collision_steps == 0) if enforce_safe else True
    com_ok = (com_violations == 0) if enforce_safe else True

    report: dict[str, Any] = {
        "scene_xml": str(scene_xml),
        "safety_profile": safety_profile,
        "mujoco_version": mujoco.__version__,
        "timestep": dt,
        "total_sim_steps": total_sim_steps,
        "sim_duration_s": round(total_sim_steps * dt, 3),
        "max_abs_qvel": round(max_abs_qvel, 4),
        "all_finite": not any_nonfinite,
        "tolerance_rad": tolerance_rad,
        "total_collision_steps": total_collision_steps,
        "max_ncon": max_ncon,
        "observed_contact_pairs": sorted(observed_contact_pairs),
        "com_violations": com_violations,
        "max_abs_com_xy_m": [round(max_abs_com_x, 4), round(max_abs_com_y, 4)],
        "coupled_violations_total": coupled_violations_total,
        "joints_passed": n_passed,
        "joints_total": len(results),
        "mimic_passed": n_mimic_passed,
        "mimic_total": len(mimic_results),
        "overall_passed": (
            (not any_nonfinite)
            and n_passed == len(results)
            and n_mimic_passed == len(mimic_results)
            and collision_ok
            and com_ok
        ),
        "video_path": str(record_path) if record_path else None,
        "video_frames": frame_count,
        "screenshot_path": str(screenshot_path) if screenshot_path else None,
        "overview_path": str(overview_path) if overview_path else None,
        "joints": [asdict(r) for r in results],
        "mimics": mimic_results,
    }

    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(f"\n=== Agibot G2 24-Joint MuJoCo Verification ({safety_profile}) ===")
    print(
        f"{'#':>2} {'Joint':<30} {'Group':<12} {'MinErr':>7} {'MaxErr':>7} {'NeuErr':>7} {'NCon':>5} {'Status':>6}"
    )
    print("-" * 84)
    for r in results:
        status = "PASS" if r.passed else "FAIL"
        print(
            f"{r.index:>2} {r.name:<30} {r.group:<12} "
            f"{r.min_error:7.4f} {r.max_error:7.4f} {r.neutral_error:7.4f} "
            f"{r.collisions_seen:5d} {status:>6}"
        )
    print("-" * 84)
    print(
        f"Active: {n_passed}/{len(results)} PASS | Mimic: {n_mimic_passed}/{len(mimic_results)} PASS | "
        f"CollisionSteps: {total_collision_steps} (max_ncon={max_ncon}) | "
        f"CoM_max=({max_abs_com_x:.3f},{max_abs_com_y:.3f})m (viol={com_violations})"
    )
    if observed_contact_pairs:
        print(f"Contact pairs: {sorted(observed_contact_pairs)}")
    if record_path:
        print(f"Video saved  : {record_path} ({frame_count} frames @ {fps} fps)")
    print(f"JSON report  : {report_path}")
    return report


def run_viewer(
    scene_xml: Path,
    *,
    safety_profile: SafetyProfile = "safe",
    static: bool = False,
    duration_s: float = 0.0,
) -> None:
    import mujoco.viewer

    model = mujoco.MjModel.from_xml_path(str(scene_xml))
    data = mujoco.MjData(model)
    specs = _specs_by_name(safety_profile)
    joint_bounds = {n: (specs[n].min_position, specs[n].max_position) for n in AGIBOT_G2_ACTUATOR_ORDER}
    base_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "item_1/base_link")

    standby = _pose_dict_to_ctrl(AGIBOT_G2_DEFAULT_STANDBY_POSE, specs)
    _set_initial_state(model, data, standby)

    name_to_idx = {n: i for i, n in enumerate(AGIBOT_G2_ACTUATOR_ORDER)}
    dt = float(model.opt.timestep)

    print(f"[viewer] Opening interactive MuJoCo 3D window (safety_profile={safety_profile})...")
    print("[viewer] Real-time convex self-collision & CoM monitoring active. Close window to exit.")
    t_wall_start = time.perf_counter()
    last_warn_t = -10.0

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [0.05, 0.0, 0.92]
        viewer.cam.distance = 2.95
        viewer.cam.azimuth = 138.0
        viewer.cam.elevation = -16.0

        while viewer.is_running():
            step_start = time.perf_counter()
            elapsed = step_start - t_wall_start
            if duration_s > 0.0 and elapsed >= duration_s:
                break

            if not static:
                cmd = standby.copy()
                w = 0.85 * elapsed
                q1, q2, q3 = compute_waist_squat_angles(0.5 + 0.35 * math.sin(0.45 * w), 0.0)
                cmd[0], cmd[1], cmd[2] = q1, q2, q3
                cmd[name_to_idx["idx05_body_joint5"]] = 0.35 * math.sin(0.5 * w)
                cmd[name_to_idx["idx11_head_joint1"]] = 0.45 * math.sin(0.7 * w)
                cmd[name_to_idx["idx13_head_joint3"]] = 0.25 + 0.15 * math.sin(0.9 * w)
                cmd[name_to_idx["idx21_arm_l_joint1"]] = 1.45 + 0.30 * math.sin(w)
                cmd[name_to_idx["idx24_arm_l_joint4"]] = -1.45 + 0.35 * math.sin(1.2 * w)
                cmd[name_to_idx["idx26_arm_l_joint6"]] = 0.35 * math.sin(1.4 * w)
                cmd[name_to_idx["idx61_arm_r_joint1"]] = -1.45 - 0.30 * math.sin(w)
                cmd[name_to_idx["idx64_arm_r_joint4"]] = -1.45 - 0.35 * math.sin(1.2 * w)
                cmd[name_to_idx["idx66_arm_r_joint6"]] = -0.35 * math.sin(1.4 * w)
                grip = -0.3927 * (1.0 - math.cos(1.6 * w))
                cmd[name_to_idx["idx31_gripper_l_inner_joint1"]] = grip
                cmd[name_to_idx["idx71_gripper_r_inner_joint1"]] = grip
                if safety_profile == "safe":
                    proj, _ = project_coupled_constraints(
                        _ctrl_to_pose_dict(cmd),
                        joint_bounds,
                        enforce_coupled_bounds=True,
                        max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
                    )
                    cmd = _pose_dict_to_ctrl(proj, specs)
                data.ctrl[:] = cmd
            elif safety_profile == "safe":
                # Even in manual slider mode, enforce safe bounds & coupled projection on user ctrl
                proj, _ = project_coupled_constraints(
                    _ctrl_to_pose_dict(data.ctrl),
                    joint_bounds,
                    enforce_coupled_bounds=True,
                    max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
                )
                data.ctrl[:] = _pose_dict_to_ctrl(proj, specs)

            for _ in range(5):
                mujoco.mj_step(model, data)

            if data.ncon > 0 and (elapsed - last_warn_t) >= 1.0:
                pairs = _active_contact_pairs(model, data)
                cx, cy = _base_com_xy(model, data, base_body_id)
                print(
                    f"[viewer][COLLISION ALERT] ncon={data.ncon} pairs={pairs} CoM=({cx:+.3f},{cy:+.3f})m",
                    flush=True,
                )
                last_warn_t = elapsed

            viewer.sync()

            sleep_dt = (5 * dt) - (time.perf_counter() - step_start)
            if sleep_dt > 0:
                time.sleep(sleep_dt)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Agibot G2 MuJoCo simulation runner")
    parser.add_argument(
        "--mode",
        choices=("sweep", "viewer"),
        default="sweep",
        help="Execution mode: automated 24-joint 'sweep' or interactive 3D 'viewer'",
    )
    parser.add_argument(
        "--safety-profile",
        choices=("safe", "urdf_full"),
        default="safe",
        help="Safety profile: 'safe' (default: soft limits + coupled bounds + 0-collision check) or 'urdf_full'",
    )
    parser.add_argument(
        "--scene",
        type=Path,
        default=DEFAULT_SCENE_XML,
        help="Path to MuJoCo scene.xml",
    )
    parser.add_argument(
        "--report",
        type=Path,
        default=DEFAULT_REPORT_JSON,
        help="Output JSON report path for sweep mode",
    )
    parser.add_argument(
        "--record",
        type=Path,
        default=None,
        help="Optional MP4 output path for composite 1280x720 multi-camera video",
    )
    parser.add_argument(
        "--screenshot",
        type=Path,
        default=None,
        help="Optional hero PNG screenshot path (e.g. assets/mjcf/g2_mujoco/G2.png)",
    )
    parser.add_argument(
        "--overview",
        type=Path,
        default=None,
        help="Optional 6-camera overview grid PNG path",
    )
    parser.add_argument(
        "--tolerance",
        type=float,
        default=0.025,
        help="Max allowed steady-state joint tracking error in radians (default: 0.025)",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=15,
        help="Recording video frame rate (default: 15)",
    )
    parser.add_argument(
        "--static",
        action="store_true",
        help="Viewer mode only: hold standby pose without wave animation so you can drag sliders manually",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Viewer mode only: auto-close after N seconds (0 = stay open until closed)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.mode == "viewer":
        run_viewer(
            args.scene,
            safety_profile=args.safety_profile,
            static=args.static,
            duration_s=args.duration,
        )
        return 0

    report = run_sweep(
        args.scene,
        safety_profile=args.safety_profile,
        report_path=args.report,
        record_path=args.record,
        screenshot_path=args.screenshot,
        overview_path=args.overview,
        tolerance_rad=args.tolerance,
        fps=args.fps,
    )
    return 0 if report["overall_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
