#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Agibot G2 safe-envelope 24-joint Forge Dora sweep source for `mujoco_g2/dataflow.yaml`."""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

from dora import Node
from forge_msgs import JointCommand

REPO_ROOT = Path(__file__).resolve().parents[4]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_DEFAULT_STANDBY_POSE,
    resolve_joint_specs,
)
from robots_agibot_g2.safety import (
    DEFAULT_MAX_TORSO_PITCH_RAD,
    compute_waist_squat_angles,
    project_coupled_constraints,
)

_SAFE_SPECS = {s.name: s for s in resolve_joint_specs(safety_profile="safe")}
_SAFE_BOUNDS = {n: (_SAFE_SPECS[n].min_position, _SAFE_SPECS[n].max_position) for n in AGIBOT_G2_ACTUATOR_ORDER}

# Group-level safe sweep sequence: coupled waist squat first, then individual joints
_SWEEP_STAGES: tuple[str, ...] = ("waist_coupled_squat",) + tuple(AGIBOT_G2_ACTUATOR_ORDER[3:])


def build_safe_sweep_command(elapsed_seconds: float, stage_seconds: float) -> JointCommand:
    """Build a 24-DOF JointCommand staying strictly inside G2's collision-free safe envelope."""
    total_cycle = stage_seconds * len(_SWEEP_STAGES)
    cycle_pos = elapsed_seconds % total_cycle
    stage_idx = int(cycle_pos // stage_seconds)
    phase = (cycle_pos % stage_seconds) / stage_seconds
    wave = 0.5 * (1.0 - math.cos(2.0 * math.pi * phase))  # smooth 0 -> 1 -> 0

    pose = dict(AGIBOT_G2_DEFAULT_STANDBY_POSE)
    stage = _SWEEP_STAGES[stage_idx]

    if stage == "waist_coupled_squat":
        q1, q2, q3 = compute_waist_squat_angles(wave, torso_pitch_rad=0.0)
        pose["idx01_body_joint1"] = q1
        pose["idx02_body_joint2"] = q2
        pose["idx03_body_joint3"] = q3
    else:
        lo, hi = _SAFE_BOUNDS[stage]
        # Smooth excursion from standby -> min -> max -> standby
        st = pose[stage]
        if phase < 0.33:
            t = phase / 0.33
            pose[stage] = st + (lo - st) * t
        elif phase < 0.67:
            t = (phase - 0.33) / 0.34
            pose[stage] = lo + (hi - lo) * t
        else:
            t = (phase - 0.67) / 0.33
            pose[stage] = hi + (st - hi) * t

    safe_pose, _ = project_coupled_constraints(
        pose,
        _SAFE_BOUNDS,
        enforce_coupled_bounds=True,
        max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
    )
    return JointCommand(
        name=list(AGIBOT_G2_ACTUATOR_ORDER),
        mode="position",
        position=[safe_pose[n] for n in AGIBOT_G2_ACTUATOR_ORDER],
    )


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--stage-seconds",
        type=float,
        default=3.0,
        help="Duration in seconds for each sweep stage (default: 3.0).",
    )
    args = parser.parse_args()
    if args.stage_seconds <= 0.0:
        parser.error("--stage-seconds must be greater than zero")
    return args


def main() -> int:
    args = _parse_args()
    node = Node()
    start = time.monotonic()

    for event in node:
        etype = event["type"]
        if etype == "INPUT" and event["id"] == "tick":
            cmd = build_safe_sweep_command(time.monotonic() - start, args.stage_seconds)
            node.send_output("action", cmd.to_arrow())
        elif etype == "STOP":
            break
        elif etype == "ERROR":
            print(f"[g2_test_action_source] {event.get('error', 'unknown error')}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
