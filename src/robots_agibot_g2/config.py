# SPDX-License-Identifier: Apache-2.0

"""Agibot G2 (G2_t2v2_crsB + OmniPicker) joint specs and YAML configuration."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal, Mapping, Sequence

from robots_agibot_g2.codec import OMNIPICKER_CLOSED_RAD, OMNIPICKER_OPEN_RAD
from robots_agibot_g2.safety import (
    AGIBOT_G2_SAFE_SOFT_LIMITS,
    DEFAULT_MAX_TORSO_PITCH_RAD,
    SafetyProfile,
)

BackendKind = Literal["bridge", "direct", "mock"]
ControlMode = Literal["joint_servo", "parts_servo", "joint_request"]
StepGuardMode = Literal["clamp", "reject"]


@dataclass(frozen=True)
class JointLimitSpec:
    """Hardware-verified joint specification from G2_t2v2_crsB_omnipicker.urdf."""

    name: str
    group: str
    kind: Literal["revolute", "prismatic"]
    min_position: float
    max_position: float
    max_velocity: float
    max_effort: float
    axis: tuple[float, float, float]
    position_unit: str = "radians"


# Exact 24 active joints verified from /home/agi/app/share/genie_robot_description/
# urdf/G2_t2v2_crsB/G2_t2v2_crsB_omnipicker.urdf and live agibot_gdk 3.2.3.
AGIBOT_G2_JOINT_SPECS: tuple[JointLimitSpec, ...] = (
    # Waist (5-DOF, body: t2v2)
    JointLimitSpec("idx01_body_joint1", "waist", "revolute", -1.0822, 0.0001, 1.21, 50.0, (0.0, 1.0, 0.0)),
    JointLimitSpec("idx02_body_joint2", "waist", "revolute", -0.0001, 2.6530, 1.21, 50.0, (0.0, 1.0, 0.0)),
    JointLimitSpec("idx03_body_joint3", "waist", "revolute", -1.9070, 1.0390, 1.21, 50.0, (0.0, 1.0, 0.0)),
    JointLimitSpec("idx04_body_joint4", "waist", "revolute", -0.4364, 0.4364, 1.21, 50.0, (1.0, 0.0, 0.0)),
    JointLimitSpec("idx05_body_joint5", "waist", "revolute", -3.0456, 3.0456, 1.21, 50.0, (0.0, 0.0, 1.0)),
    # Head (3-DOF, live order idx11 -> idx12 -> idx13)
    JointLimitSpec("idx11_head_joint1", "head", "revolute", -1.5708, 1.5708, 2.50, 50.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx12_head_joint2", "head", "revolute", -0.3491, 0.3491, 2.50, 50.0, (1.0, 0.0, 0.0)),
    JointLimitSpec("idx13_head_joint3", "head", "revolute", -0.5236, 0.5236, 2.50, 50.0, (0.0, 1.0, 0.0)),
    # Left arm (7-DOF ROKAE crsB)
    JointLimitSpec("idx21_arm_l_joint1", "left_arm", "revolute", -3.0718, 3.0718, 3.05, 108.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx22_arm_l_joint2", "left_arm", "revolute", -2.0595, 2.0595, 3.05, 108.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx23_arm_l_joint3", "left_arm", "revolute", -3.0718, 3.0718, 3.76, 35.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx24_arm_l_joint4", "left_arm", "revolute", -2.4959, 1.0123, 3.76, 35.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx25_arm_l_joint5", "left_arm", "revolute", -3.0718, 3.0718, 3.35, 35.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx26_arm_l_joint6", "left_arm", "revolute", -1.0123, 1.0123, 3.35, 18.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx27_arm_l_joint7", "left_arm", "revolute", -1.5359, 1.5359, 3.35, 18.0, (0.0, 0.0, 1.0)),
    # Right arm (7-DOF ROKAE crsB)
    JointLimitSpec("idx61_arm_r_joint1", "right_arm", "revolute", -3.0718, 3.0718, 3.05, 108.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx62_arm_r_joint2", "right_arm", "revolute", -2.0595, 2.0595, 3.05, 108.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx63_arm_r_joint3", "right_arm", "revolute", -3.0718, 3.0718, 3.76, 35.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx64_arm_r_joint4", "right_arm", "revolute", -2.4959, 1.0123, 3.76, 35.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx65_arm_r_joint5", "right_arm", "revolute", -3.0718, 3.0718, 3.35, 35.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx66_arm_r_joint6", "right_arm", "revolute", -1.0123, 1.0123, 3.35, 18.0, (0.0, 0.0, 1.0)),
    JointLimitSpec("idx67_arm_r_joint7", "right_arm", "revolute", -1.5359, 1.5359, 3.35, 18.0, (0.0, 0.0, 1.0)),
    # OmniPicker grippers (2 active revolute joints; 7 mimic joints each in URDF)
    JointLimitSpec(
        "idx31_gripper_l_inner_joint1",
        "left_gripper",
        "revolute",
        OMNIPICKER_OPEN_RAD,
        OMNIPICKER_CLOSED_RAD,
        10.0,
        10.0,
        (0.0, 0.0, 1.0),
    ),
    JointLimitSpec(
        "idx71_gripper_r_inner_joint1",
        "right_gripper",
        "revolute",
        OMNIPICKER_OPEN_RAD,
        OMNIPICKER_CLOSED_RAD,
        10.0,
        10.0,
        (0.0, 0.0, 1.0),
    ),
)

AGIBOT_G2_JOINT_SPECS_BY_NAME: dict[str, JointLimitSpec] = {
    spec.name: spec for spec in AGIBOT_G2_JOINT_SPECS
}

WAIST_JOINTS: tuple[str, ...] = tuple(
    s.name for s in AGIBOT_G2_JOINT_SPECS if s.group == "waist"
)
HEAD_JOINTS: tuple[str, ...] = tuple(
    s.name for s in AGIBOT_G2_JOINT_SPECS if s.group == "head"
)
LEFT_ARM_JOINTS: tuple[str, ...] = tuple(
    s.name for s in AGIBOT_G2_JOINT_SPECS if s.group == "left_arm"
)
RIGHT_ARM_JOINTS: tuple[str, ...] = tuple(
    s.name for s in AGIBOT_G2_JOINT_SPECS if s.group == "right_arm"
)
GRIPPER_JOINTS: tuple[str, ...] = tuple(
    s.name for s in AGIBOT_G2_JOINT_SPECS if s.group in {"left_gripper", "right_gripper"}
)
BODY_JOINTS: tuple[str, ...] = WAIST_JOINTS + HEAD_JOINTS + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS

ALL_JOINT_GROUPS: tuple[str, ...] = (
    "waist",
    "head",
    "left_arm",
    "right_arm",
    "left_gripper",
    "right_gripper",
)

AGIBOT_G2_ACTUATOR_ORDER: list[str] = [spec.name for spec in AGIBOT_G2_JOINT_SPECS]

# Neutral folded standby pose observed on live G2A (used as Mock initial pose).
AGIBOT_G2_DEFAULT_STANDBY_POSE: dict[str, float] = {
    "idx01_body_joint1": -0.70,
    "idx02_body_joint2": 1.57,
    "idx03_body_joint3": -0.87,
    "idx04_body_joint4": 0.0,
    "idx05_body_joint5": 0.0,
    "idx11_head_joint1": 0.0,
    "idx12_head_joint2": 0.0,
    "idx13_head_joint3": 0.30,
    "idx21_arm_l_joint1": 1.57,
    "idx22_arm_l_joint2": -1.57,
    "idx23_arm_l_joint3": -1.57,
    "idx24_arm_l_joint4": -1.57,
    "idx25_arm_l_joint5": 0.0,
    "idx26_arm_l_joint6": 0.0,
    "idx27_arm_l_joint7": 0.0,
    "idx61_arm_r_joint1": -1.57,
    "idx62_arm_r_joint2": -1.57,
    "idx63_arm_r_joint3": 1.57,
    "idx64_arm_r_joint4": -1.57,
    "idx65_arm_r_joint5": 0.0,
    "idx66_arm_r_joint6": 0.0,
    "idx67_arm_r_joint7": 0.0,
    "idx31_gripper_l_inner_joint1": 0.0,
    "idx71_gripper_r_inner_joint1": 0.0,
}


def resolve_joint_specs(
    enabled_groups: Sequence[str] | None = None,
    *,
    safety_profile: SafetyProfile = "urdf_full",
    soft_limits: Mapping[str, tuple[float, float]] | None = None,
) -> tuple[JointLimitSpec, ...]:
    """Return ordered JointLimitSpec entries for the selected joint groups.

    When `safety_profile="safe"`, each joint's `(min_position, max_position)` is
    tightened to `AGIBOT_G2_SAFE_SOFT_LIMITS`. Any per-joint `soft_limits` overrides
    are validated to stay strictly within the URDF hardware limits.
    """
    if safety_profile not in {"safe", "urdf_full"}:
        raise ValueError(
            f"Unsupported safety_profile: {safety_profile!r}; allowed: ['safe', 'urdf_full']"
        )
    groups = tuple(enabled_groups) if enabled_groups is not None else ALL_JOINT_GROUPS
    unknown = [g for g in groups if g not in ALL_JOINT_GROUPS]
    if unknown:
        raise ValueError(
            f"Unknown joint groups: {unknown}; allowed: {list(ALL_JOINT_GROUPS)}"
        )
    if not groups:
        raise ValueError("enabled_groups must contain at least one group")

    overrides: dict[str, tuple[float, float]] = {}
    if soft_limits:
        for jname, bounds in soft_limits.items():
            if jname not in AGIBOT_G2_JOINT_SPECS_BY_NAME:
                raise ValueError(f"Unknown joint in soft_limits: {jname!r}")
            if not isinstance(bounds, (tuple, list)) or len(bounds) != 2:
                raise ValueError(f"soft_limits[{jname!r}] must be a 2-element [min, max] pair")
            raw_lo, raw_hi = bounds
            if isinstance(raw_lo, bool) or isinstance(raw_hi, bool):
                raise ValueError(f"soft_limits[{jname!r}] bounds must be numeric, not bool")
            lo, hi = float(raw_lo), float(raw_hi)
            if not (math.isfinite(lo) and math.isfinite(hi)) or lo >= hi:
                raise ValueError(f"soft_limits[{jname!r}] must satisfy finite min < max, got {[lo, hi]}")
            hw = AGIBOT_G2_JOINT_SPECS_BY_NAME[jname]
            if lo < hw.min_position - 1e-9 or hi > hw.max_position + 1e-9:
                raise ValueError(
                    f"soft_limits[{jname!r}]={[lo, hi]} exceeds URDF hardware limits "
                    f"[{hw.min_position}, {hw.max_position}]"
                )
            overrides[jname] = (max(lo, hw.min_position), min(hi, hw.max_position))

    group_set = set(groups)
    resolved: list[JointLimitSpec] = []
    for spec in AGIBOT_G2_JOINT_SPECS:
        if spec.group not in group_set:
            continue
        lo, hi = spec.min_position, spec.max_position
        if safety_profile == "safe" and spec.name in AGIBOT_G2_SAFE_SOFT_LIMITS:
            s_lo, s_hi = AGIBOT_G2_SAFE_SOFT_LIMITS[spec.name]
            lo = max(lo, s_lo)
            hi = min(hi, s_hi)
        if spec.name in overrides:
            lo, hi = overrides[spec.name]
        resolved.append(
            JointLimitSpec(
                name=spec.name,
                group=spec.group,
                kind=spec.kind,
                min_position=lo,
                max_position=hi,
                max_velocity=spec.max_velocity,
                max_effort=spec.max_effort,
                axis=spec.axis,
                position_unit=spec.position_unit,
            )
        )
    return tuple(resolved)


def build_forge_actuator_specs(
    enabled_groups: Sequence[str] | None = None,
    *,
    safety_profile: SafetyProfile = "safe",
    soft_limits: Mapping[str, tuple[float, float]] | None = None,
) -> tuple[Any, ...]:
    """Convert selected joint specs into `forge_robot.ActuatorSpec` instances."""
    from forge_robot import ActuatorSpec

    specs = resolve_joint_specs(
        enabled_groups,
        safety_profile=safety_profile,
        soft_limits=soft_limits,
    )
    return tuple(
        ActuatorSpec(
            name=spec.name,
            kind=spec.kind,
            min_position=spec.min_position,
            max_position=spec.max_position,
            position_unit=spec.position_unit,
        )
        for spec in specs
    )


def _require_bool(data: dict[str, Any], key: str, default: bool) -> bool:
    val = data.get(key, default)
    if not isinstance(val, bool):
        raise ValueError(f"{key} must be a boolean, got {val!r}")
    return val


def _require_positive_float(data: dict[str, Any], key: str, default: float) -> float:
    raw = data.get(key, default)
    if isinstance(raw, bool):
        raise ValueError(f"{key} must be a positive number, got {raw!r}")
    val = float(raw)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"{key} must be > 0, got {raw!r}")
    return val


@dataclass(frozen=True)
class AgibotG2NodeConfig:
    """Validated runtime configuration for the Agibot G2 Forge Dora node."""

    backend: BackendKind = "bridge"
    bridge_host: str = "127.0.0.1"
    bridge_port: int = 19850
    timeout_sec: float = 2.0
    is_follower: bool = True
    debug: bool = False
    output_enabled: bool = False
    chassis_output_enabled: bool = False
    enable_low_latency: bool = False
    control_mode: ControlMode = "joint_servo"
    control_period_sec: float = 0.02
    max_step_rad: float = 0.05
    step_guard_mode: StepGuardMode = "clamp"
    joint_request_velocity: float = 0.25
    require_safety_gate: bool = True
    max_linear_x: float = 0.30
    max_linear_y: float = 0.20
    max_angular_z: float = 0.50
    enabled_groups: tuple[str, ...] = ALL_JOINT_GROUPS
    safety_profile: SafetyProfile = "safe"
    enforce_coupled_bounds: bool = True
    max_torso_pitch_rad: float | None = DEFAULT_MAX_TORSO_PITCH_RAD
    soft_limits: tuple[tuple[str, float, float], ...] = ()

    @property
    def soft_limits_dict(self) -> dict[str, tuple[float, float]]:
        return {name: (lo, hi) for name, lo, hi in self.soft_limits}

    @property
    def joint_specs(self) -> tuple[JointLimitSpec, ...]:
        return resolve_joint_specs(
            self.enabled_groups,
            safety_profile=self.safety_profile,
            soft_limits=self.soft_limits_dict,
        )

    @property
    def joint_order(self) -> list[str]:
        return [spec.name for spec in self.joint_specs]

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> AgibotG2NodeConfig:
        if not isinstance(data, dict):
            raise ValueError("Configuration root must be a YAML mapping")

        known_keys = {
            "backend",
            "bridge_host",
            "bridge_port",
            "timeout_sec",
            "is_follower",
            "debug",
            "output_enabled",
            "chassis_output_enabled",
            "enable_low_latency",
            "control_mode",
            "control_period_sec",
            "max_step_rad",
            "step_guard_mode",
            "joint_request_velocity",
            "require_safety_gate",
            "max_linear_x",
            "max_linear_y",
            "max_angular_z",
            "enabled_groups",
            "safety_profile",
            "enforce_coupled_bounds",
            "max_torso_pitch_rad",
            "soft_limits",
        }
        unknown_keys = sorted(set(data) - known_keys)
        if unknown_keys:
            raise ValueError(f"Unknown configuration keys: {unknown_keys}")

        backend = str(data.get("backend", "bridge")).strip().lower()
        if backend not in {"bridge", "direct", "mock"}:
            raise ValueError(f"Unsupported backend: {backend!r}")

        control_mode = str(data.get("control_mode", "joint_servo")).strip().lower()
        if control_mode not in {"joint_servo", "parts_servo", "joint_request"}:
            raise ValueError(f"Unsupported control_mode: {control_mode!r}")

        step_guard_mode = str(data.get("step_guard_mode", "clamp")).strip().lower()
        if step_guard_mode not in {"clamp", "reject"}:
            raise ValueError(f"Unsupported step_guard_mode: {step_guard_mode!r}")

        safety_profile = str(data.get("safety_profile", "safe")).strip().lower()
        if safety_profile not in {"safe", "urdf_full"}:
            raise ValueError(f"Unsupported safety_profile: {safety_profile!r}")

        default_coupled = safety_profile == "safe"
        enforce_coupled_bounds = _require_bool(
            data, "enforce_coupled_bounds", default_coupled
        )

        if "max_torso_pitch_rad" in data:
            raw_pitch = data["max_torso_pitch_rad"]
            if raw_pitch is None:
                max_torso_pitch_rad: float | None = None
            else:
                max_torso_pitch_rad = _require_positive_float(
                    data, "max_torso_pitch_rad", DEFAULT_MAX_TORSO_PITCH_RAD
                )
        else:
            max_torso_pitch_rad = (
                DEFAULT_MAX_TORSO_PITCH_RAD if safety_profile == "safe" else None
            )

        raw_soft = data.get("soft_limits")
        soft_limits_dict: dict[str, tuple[float, float]] = {}
        if raw_soft is not None:
            if not isinstance(raw_soft, Mapping):
                raise ValueError("soft_limits must be a YAML mapping of {joint: [min, max]}")
            for k, v in raw_soft.items():
                if not isinstance(v, (list, tuple)) or len(v) != 2:
                    raise ValueError(f"soft_limits[{k!r}] must be a [min, max] pair")
                if isinstance(v[0], bool) or isinstance(v[1], bool):
                    raise ValueError(f"soft_limits[{k!r}] bounds must be numeric")
                soft_limits_dict[str(k)] = (float(v[0]), float(v[1]))

        bridge_host = str(data.get("bridge_host", "127.0.0.1")).strip()
        if not bridge_host:
            raise ValueError("bridge_host must be non-empty")

        raw_port = data.get("bridge_port", 19850)
        if isinstance(raw_port, bool) or not isinstance(raw_port, int) or not (1 <= raw_port <= 65535):
            raise ValueError(f"bridge_port must be an integer in 1..65535, got {raw_port!r}")

        raw_groups = data.get("enabled_groups", ALL_JOINT_GROUPS)
        if isinstance(raw_groups, (str, bytes)) or not isinstance(raw_groups, Sequence):
            raise ValueError("enabled_groups must be a list of joint group names")
        enabled_groups = tuple(str(g) for g in raw_groups)
        resolve_joint_specs(
            enabled_groups,
            safety_profile=safety_profile,  # type: ignore[arg-type]
            soft_limits=soft_limits_dict,
        )

        return cls(
            backend=backend,  # type: ignore[arg-type]
            bridge_host=bridge_host,
            bridge_port=raw_port,
            timeout_sec=_require_positive_float(data, "timeout_sec", 2.0),
            is_follower=_require_bool(data, "is_follower", True),
            debug=_require_bool(data, "debug", False),
            output_enabled=_require_bool(data, "output_enabled", False),
            chassis_output_enabled=_require_bool(data, "chassis_output_enabled", False),
            enable_low_latency=_require_bool(data, "enable_low_latency", False),
            control_mode=control_mode,  # type: ignore[arg-type]
            control_period_sec=_require_positive_float(data, "control_period_sec", 0.02),
            max_step_rad=_require_positive_float(data, "max_step_rad", 0.05),
            step_guard_mode=step_guard_mode,  # type: ignore[arg-type]
            joint_request_velocity=_require_positive_float(data, "joint_request_velocity", 0.25),
            require_safety_gate=_require_bool(data, "require_safety_gate", True),
            max_linear_x=_require_positive_float(data, "max_linear_x", 0.30),
            max_linear_y=_require_positive_float(data, "max_linear_y", 0.20),
            max_angular_z=_require_positive_float(data, "max_angular_z", 0.50),
            enabled_groups=enabled_groups,
            safety_profile=safety_profile,  # type: ignore[arg-type]
            enforce_coupled_bounds=enforce_coupled_bounds,
            max_torso_pitch_rad=max_torso_pitch_rad,
            soft_limits=tuple((k, v[0], v[1]) for k, v in sorted(soft_limits_dict.items())),
        )

    @classmethod
    def from_yaml_path(cls, path: str | Path) -> AgibotG2NodeConfig:
        import yaml

        p = Path(path)
        if not p.is_file():
            raise FileNotFoundError(f"Agibot G2 config file not found: {p}")
        with p.open("r", encoding="utf-8") as stream:
            data = yaml.safe_load(stream)
        if data is None:
            data = {}
        return cls.from_dict(data)


def load_config(
    config_path: str | Path | None = None,
    dataflow_config: dict[str, Any] | None = None,
) -> AgibotG2NodeConfig:
    """Load config with precedence: dataflow_config > config_path > AGIBOT_G2_NODE_CONFIG."""
    if dataflow_config:
        if "config" in dataflow_config:
            return AgibotG2NodeConfig.from_dict(dataflow_config["config"])
        if "config_path" in dataflow_config:
            return AgibotG2NodeConfig.from_yaml_path(dataflow_config["config_path"])

    resolved_path = config_path or os.environ.get("AGIBOT_G2_NODE_CONFIG")
    if resolved_path:
        return AgibotG2NodeConfig.from_yaml_path(resolved_path)

    raise ValueError(
        "No Agibot G2 config specified. Pass --config <path>, set "
        "AGIBOT_G2_NODE_CONFIG, or supply dataflow_config."
    )
