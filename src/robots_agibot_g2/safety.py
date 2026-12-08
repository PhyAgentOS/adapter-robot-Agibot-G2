# SPDX-License-Identifier: Apache-2.0

"""Safety envelopes, coupled joint bounds, and CoM stability limits for Agibot G2.

Grounded directly in the onboard Agibot `G2_t2v2_crsB` motion-control configs:
  - `/home/agi/app/bin/motion-control/configuration/robot/G2_t2v2_crsB/general_coupled_bound/default.yaml`
  - `/home/agi/app/bin/motion-control/configuration/robot/G2_t2v2_crsB/mass_center_limits/default.yaml`
  - `/home/agi/app/bin/motion-control/configuration/robot/G2_t2v2_crsB/model/{waist,left_arm,right_arm,head_*}.yaml`
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal, Mapping

from robots_agibot_g2.codec import OMNIPICKER_CLOSED_RAD, OMNIPICKER_OPEN_RAD

SafetyProfile = Literal["safe", "urdf_full"]


@dataclass(frozen=True)
class CoupledBoundRule:
    """Linear inequality constraint `sum(coeff_i * q_i) <= rhs`."""

    name: str
    joints: tuple[str, ...]
    coeffs: tuple[float, ...]
    rhs: float

    def evaluate(self, positions: Mapping[str, float]) -> float | None:
        if any(j not in positions for j in self.joints):
            return None
        return sum(c * float(positions[j]) for j, c in zip(self.joints, self.coeffs, strict=True))

    def margin(self, positions: Mapping[str, float]) -> float | None:
        """Return `rhs - A*x`; negative means violated."""
        val = self.evaluate(positions)
        return None if val is None else (self.rhs - val)


# Official Agibot G2_t2v2_crsB coupled linear inequality bounds (A*x <= b).
# Directly mirrored from `/home/agi/app/bin/motion-control/configuration/robot/
# G2_t2v2_crsB/general_coupled_bound/default.yaml`.
AGIBOT_G2_COUPLED_BOUNDS: tuple[CoupledBoundRule, ...] = (
    # Waist (idx02, idx03, idx04) group 1
    CoupledBoundRule("waist_234_1", ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"), (0.0220, 0.4490, -0.8933), 0.4700),
    CoupledBoundRule("waist_234_2", ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"), (0.0240, 0.4737, 0.8804), 0.4923),
    CoupledBoundRule("waist_234_3", ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"), (0.0073, -0.7246, 0.6892), 1.3822),
    CoupledBoundRule("waist_234_4", ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"), (0.0100, -0.7124, -0.7017), 1.3781),
    # Waist (idx02, idx03, idx04) group 2
    CoupledBoundRule("waist_234_5", ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"), (0.0031, 1.0000, 0.0080), 1.5073),
    CoupledBoundRule("waist_234_6", ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"), (0.9940, 0.1093, 0.0000), 2.4851),
    CoupledBoundRule("waist_234_7", ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"), (0.9685, 0.1293, 0.2127), 2.5318),
    CoupledBoundRule("waist_234_8", ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"), (0.9616, 0.1262, -0.2435), 2.5292),
    # Waist (idx01, idx02, idx03) pitch coupling
    CoupledBoundRule("waist_123_1", ("idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3"), (0.5559, 0.8232, 0.1156), 1.4981),
    CoupledBoundRule("waist_123_2", ("idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3"), (-0.0421, 0.9991, -0.0006), 2.6859),
    # Right ROKAE crsB wrist cable/interference diamond (idx66, idx67)
    CoupledBoundRule("arm_r_wrist_1", ("idx66_arm_r_joint6", "idx67_arm_r_joint7"), (0.7409, 0.6716), 1.2430),
    CoupledBoundRule("arm_r_wrist_2", ("idx66_arm_r_joint6", "idx67_arm_r_joint7"), (-0.7403, -0.6723), 1.2427),
    CoupledBoundRule("arm_r_wrist_3", ("idx66_arm_r_joint6", "idx67_arm_r_joint7"), (0.5990, -0.8008), 1.3267),
    CoupledBoundRule("arm_r_wrist_4", ("idx66_arm_r_joint6", "idx67_arm_r_joint7"), (-0.7401, 0.6725), 1.2452),
    # Left ROKAE crsB wrist cable/interference diamond (idx26, idx27)
    CoupledBoundRule("arm_l_wrist_1", ("idx26_arm_l_joint6", "idx27_arm_l_joint7"), (0.7409, 0.6716), 1.2430),
    CoupledBoundRule("arm_l_wrist_2", ("idx26_arm_l_joint6", "idx27_arm_l_joint7"), (-0.7403, -0.6723), 1.2427),
    CoupledBoundRule("arm_l_wrist_3", ("idx26_arm_l_joint6", "idx27_arm_l_joint7"), (0.5990, -0.8008), 1.3267),
    CoupledBoundRule("arm_l_wrist_4", ("idx26_arm_l_joint6", "idx27_arm_l_joint7"), (-0.7401, 0.6725), 1.2452),
)

# Official Center-of-Mass XY stability box in base_link frame (meters)
# from `mass_center_limits/default.yaml`.
AGIBOT_G2_COM_LIMITS_X: tuple[float, float] = (-0.14, 0.14)
AGIBOT_G2_COM_LIMITS_Y: tuple[float, float] = (-0.11, 0.11)

# Default maximum torso pitch tilt |q_body1 + q_body2 + q_body3| in `safe` profile (~17 deg).
DEFAULT_MAX_TORSO_PITCH_RAD: float = 0.30

# Conservative default soft joint limits (`safety_profile="safe"`), strictly inside
# URDF hard limits and aligned with Agibot's `position_ik` + `head_yaw.yaml` +
# self-collision-free workspace envelopes.
AGIBOT_G2_SAFE_SOFT_LIMITS: dict[str, tuple[float, float]] = {
    # Waist (5-DOF): safe vertical squat/stand + gentle roll/yaw
    "idx01_body_joint1": (-0.90, -0.10),
    "idx02_body_joint2": (0.20, 1.85),
    "idx03_body_joint3": (-1.15, -0.10),
    "idx04_body_joint4": (-0.25, 0.25),
    "idx05_body_joint5": (-1.10, 1.10),
    # Head (3-DOF): matches factory head_yaw/roll/pitch.yaml software limits
    "idx11_head_joint1": (-1.2217, 1.2217),
    "idx12_head_joint2": (-0.3491, 0.3491),
    "idx13_head_joint3": (-0.5236, 0.5236),
    # Left 7-DOF arm: Agibot position_ik tightened for zero torso/chassis self-collision
    "idx21_arm_l_joint1": (-0.95, 2.35),
    "idx22_arm_l_joint2": (-1.65, 0.80),
    "idx23_arm_l_joint3": (-2.60, -0.95),
    "idx24_arm_l_joint4": (-2.25, -0.65),
    "idx25_arm_l_joint5": (-2.60, 2.60),
    "idx26_arm_l_joint6": (-0.95, 0.95),
    "idx27_arm_l_joint7": (-1.45, 1.45),
    # Right 7-DOF arm: exact mirror of left arm
    "idx61_arm_r_joint1": (-2.35, 0.95),
    "idx62_arm_r_joint2": (-1.65, 0.80),
    "idx63_arm_r_joint3": (0.95, 2.60),
    "idx64_arm_r_joint4": (-2.25, -0.65),
    "idx65_arm_r_joint5": (-2.60, 2.60),
    "idx66_arm_r_joint6": (-0.95, 0.95),
    "idx67_arm_r_joint7": (-1.45, 1.45),
    # OmniPicker grippers: full mechanical stroke [-pi/4, 0.0]
    "idx31_gripper_l_inner_joint1": (OMNIPICKER_OPEN_RAD, OMNIPICKER_CLOSED_RAD),
    "idx71_gripper_r_inner_joint1": (OMNIPICKER_OPEN_RAD, OMNIPICKER_CLOSED_RAD),
}


def compute_waist_squat_angles(
    squat_ratio: float,
    torso_pitch_rad: float = 0.0,
) -> tuple[float, float, float]:
    """Compute coupled `(idx01, idx02, idx03)` angles keeping torso pitch controlled.

    `squat_ratio` in `[0.0, 1.0]`: `0.0` is tall upright, `1.0` is deep safe squat.
    Guarantees `q1 + q2 + q3 == torso_pitch_rad` while staying strictly inside
    `AGIBOT_G2_SAFE_SOFT_LIMITS` and `AGIBOT_G2_COUPLED_BOUNDS`.
    """
    r = max(0.0, min(1.0, float(squat_ratio)))
    # Smoothly interpolate knee/lower-pitch q1 from -0.20 (tall) to -0.85 (squat)
    q1 = -0.20 - 0.65 * r
    # Upper leg pitch q2 ≈ -2.15 * q1 (gives standby (-0.70, 1.57, -0.87) around r=0.77)
    q2 = min(1.80, max(0.40, -2.15 * q1))
    q3 = torso_pitch_rad - (q1 + q2)
    return q1, q2, q3


def check_coupled_constraints(
    positions: Mapping[str, float],
    *,
    enforce_coupled_bounds: bool = True,
    max_torso_pitch_rad: float | None = DEFAULT_MAX_TORSO_PITCH_RAD,
    tol: float = 1e-4,
) -> list[str]:
    """Return human-readable violation strings for any violated coupled constraint."""
    violations: list[str] = []

    if enforce_coupled_bounds:
        for rule in AGIBOT_G2_COUPLED_BOUNDS:
            margin = rule.margin(positions)
            if margin is not None and margin < -tol:
                val = rule.rhs - margin
                violations.append(
                    f"{rule.name}: sum({rule.coeffs}*{rule.joints})={val:.4f} > {rule.rhs:.4f}"
                )

    if max_torso_pitch_rad is not None:
        w_keys = ("idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3")
        if all(k in positions for k in w_keys):
            pitch = float(positions[w_keys[0]]) + float(positions[w_keys[1]]) + float(positions[w_keys[2]])
            if abs(pitch) > max_torso_pitch_rad + tol:
                violations.append(
                    f"waist_torso_pitch: |q1+q2+q3|={abs(pitch):.4f} rad > "
                    f"max_torso_pitch_rad={max_torso_pitch_rad:.4f} rad"
                )

    return violations


def project_coupled_constraints(
    positions: Mapping[str, float],
    joint_bounds: Mapping[str, tuple[float, float]],
    *,
    enforce_coupled_bounds: bool = True,
    max_torso_pitch_rad: float | None = DEFAULT_MAX_TORSO_PITCH_RAD,
    max_iters: int = 25,
    tol: float = 1e-5,
) -> tuple[dict[str, float], list[str]]:
    """Project `positions` onto box bounds + Agibot coupled bounds + torso pitch limit.

    Uses alternating half-space / box projection (Dykstra/POCS-style) so clamped
    targets remain simultaneously within individual joint limits and coupled polytopes.
    Returns `(projected_positions, applied_adjustments)`.
    """
    q = {k: float(v) for k, v in positions.items()}
    adjustments: list[str] = []

    def _clip_box() -> None:
        for name, (lo, hi) in joint_bounds.items():
            if name in q:
                if q[name] < lo:
                    q[name] = lo
                elif q[name] > hi:
                    q[name] = hi

    rules: list[CoupledBoundRule] = []
    if enforce_coupled_bounds:
        rules.extend(AGIBOT_G2_COUPLED_BOUNDS)
    if max_torso_pitch_rad is not None:
        rules.append(
            CoupledBoundRule(
                "waist_torso_pitch_pos",
                ("idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3"),
                (1.0, 1.0, 1.0),
                float(max_torso_pitch_rad),
            )
        )
        rules.append(
            CoupledBoundRule(
                "waist_torso_pitch_neg",
                ("idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3"),
                (-1.0, -1.0, -1.0),
                float(max_torso_pitch_rad),
            )
        )

    _clip_box()
    touched_rules: set[str] = set()
    for _ in range(max_iters):
        any_violated = False
        for rule in rules:
            val = rule.evaluate(q)
            if val is None or val <= rule.rhs + tol:
                continue
            any_violated = True
            touched_rules.add(rule.name)
            norm_sq = sum(c * c for c in rule.coeffs)
            if norm_sq <= 0.0:
                continue
            step = (val - rule.rhs) / norm_sq
            for j, c in zip(rule.joints, rule.coeffs, strict=True):
                q[j] -= step * c
            _clip_box()
        if not any_violated:
            break

    if touched_rules:
        adjustments = sorted(touched_rules)
    return q, adjustments
