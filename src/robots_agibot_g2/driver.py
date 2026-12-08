# SPDX-License-Identifier: Apache-2.0

"""Agibot G2 Forge robot driver implementing `forge_robot.BaseRobotDriver`."""

from __future__ import annotations

import math
import threading
from typing import Any

from forge_common import get_logger
from forge_msgs import JointCommand, JointState, LocomotionCommand
from forge_robot import (
    BaseRobotDriver,
    clip_and_validate_position_command,
    specs_by_name,
)

from robots_agibot_g2.codec import validate_finite
from robots_agibot_g2.config import (
    GRIPPER_JOINTS,
    AgibotG2NodeConfig,
    build_forge_actuator_specs,
)
from robots_agibot_g2.safety import (
    check_coupled_constraints,
    project_coupled_constraints,
)
from robots_agibot_g2.transport import (
    DirectGdkTransport,
    G2Transport,
    MockG2Transport,
    RobotHealthStatus,
    TcpJsonBridgeTransport,
)

logger = get_logger(__name__)

_GRIPPER_JOINT_SET = frozenset(GRIPPER_JOINTS)


def _create_transport(config: AgibotG2NodeConfig) -> G2Transport:
    if config.backend == "mock":
        return MockG2Transport()
    if config.backend == "bridge":
        return TcpJsonBridgeTransport(
            host=config.bridge_host,
            port=config.bridge_port,
            timeout_sec=config.timeout_sec,
        )
    if config.backend == "direct":
        return DirectGdkTransport(enable_chassis=config.chassis_output_enabled)
    raise ValueError(f"Unsupported backend: {config.backend!r}")


def _extract_locomotion_twist(command: Any) -> tuple[float, float, float]:
    """Extract planar (vx, vy, wz) from Forge `LocomotionCommand`."""
    if hasattr(command, "vx"):
        vx = getattr(command, "vx")
        vy = getattr(command, "vy", 0.0)
        wz = getattr(command, "wz", 0.0)
    else:
        vx = getattr(command, "linear_x")
        vy = getattr(command, "linear_y", 0.0)
        wz = getattr(command, "angular_z", 0.0)
    return (
        validate_finite("locomotion.vx", vx),
        validate_finite("locomotion.vy", vy),
        validate_finite("locomotion.wz", wz),
    )


class AgibotG2Driver(BaseRobotDriver):
    """Forge 2.x driver for Agibot G2A (`G2_t2v2_crsB` + OmniPicker).

    Safety guarantees:
      - `output_enabled=False` and `chassis_output_enabled=False` by default.
      - All joint commands are atomically validated for finiteness and clipped
        via `forge_robot.ActuatorSpec` limits matching `G2_t2v2_crsB_omnipicker.urdf`.
      - Sparse `JointCommand` updates preserve previous targets for omitted joints.
      - Per-step delta guard (`max_step_rad`) protects body/arm/head joints from jumps.
      - Pre-write safety gate verifies zero arm/waist/head/end faults, zero estop,
        and empty collision pairs when `require_safety_gate=True`.
    """

    def __init__(
        self,
        config: AgibotG2NodeConfig | None = None,
        *,
        transport: G2Transport | None = None,
        auto_connect: bool = True,
    ) -> None:
        self.config = config or AgibotG2NodeConfig()
        self._transport = transport or _create_transport(self.config)
        self._joint_order = self.config.joint_order
        self._actuator_specs = build_forge_actuator_specs(
            self.config.enabled_groups,
            safety_profile=self.config.safety_profile,
            soft_limits=self.config.soft_limits_dict,
        )
        self._specs_dict = specs_by_name(self._actuator_specs)
        self._joint_bounds = {
            spec.name: (float(spec.min_position), float(spec.max_position))
            for spec in self._actuator_specs
        }

        self._lock = threading.RLock()
        self._connected = False
        self._estopped = False
        self._target_cache: dict[str, float] | None = None
        self._warned_output_disabled = False
        self._warned_chassis_disabled = False

        if auto_connect:
            self.connect()

    @property
    def joint_order(self) -> list[str]:
        return list(self._joint_order)

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def estopped(self) -> bool:
        return self._estopped

    def connect(self) -> None:
        with self._lock:
            if self._connected:
                logger.warning("AgibotG2Driver is already connected.")
                return
            logger.info(
                "Connecting AgibotG2Driver (backend=%s, joints=%d, output_enabled=%s, chassis_output_enabled=%s)...",
                self.config.backend,
                len(self._joint_order),
                self.config.output_enabled,
                self.config.chassis_output_enabled,
            )
            self._transport.connect()
            try:
                raw = self._transport.get_state()
                missing = [j for j in self._joint_order if j not in raw.positions]
                if missing:
                    raise RuntimeError(
                        f"G2 hardware state missing configured joints: {missing}"
                    )
                self._target_cache = {
                    j: validate_finite(j, raw.positions[j]) for j in self._joint_order
                }
                self._connected = True
                self._estopped = False
            except BaseException:
                try:
                    self._transport.disconnect()
                finally:
                    self._connected = False
                    self._target_cache = None
                raise
            logger.info("AgibotG2Driver connected cleanly.")

    def disconnect(self) -> None:
        with self._lock:
            if not self._connected:
                return
            try:
                self._transport.stop_all()
            except Exception as exc:  # noqa: BLE001
                logger.error("Failed to send stop_all during G2 disconnect: %s", exc)
            try:
                self._transport.disconnect()
            finally:
                self._connected = False
                self._target_cache = None
            logger.info("AgibotG2Driver disconnected.")

    def emergency_stop(self) -> None:
        """Halt motion immediately and latch software E-stop until reconnect."""
        with self._lock:
            self._estopped = True
            logger.error("AgibotG2Driver emergency_stop triggered; latching stop.")
            if self._connected:
                self._transport.stop_all()

    def get_health_status(self) -> RobotHealthStatus:
        with self._lock:
            if not self._connected:
                raise RuntimeError("AgibotG2Driver is not connected. Call connect() first.")
            return self._transport.get_status()

    def get_state(self) -> JointState:
        with self._lock:
            if not self._connected:
                raise RuntimeError("AgibotG2Driver is not connected. Call connect() first.")
            raw = self._transport.get_state()
            positions: list[float] = []
            velocities: list[float] = []
            efforts: list[float] = []
            for name in self._joint_order:
                if name not in raw.positions:
                    raise RuntimeError(f"Joint {name!r} missing from G2 state snapshot")
                positions.append(validate_finite(name, raw.positions[name]))
                velocities.append(float(raw.velocities.get(name, 0.0)))
                efforts.append(float(raw.efforts.get(name, 0.0)))
            return JointState(
                name=list(self._joint_order),
                position=positions,
                velocity=velocities,
                effort=efforts,
            )

    def _clip_position_command(self, command: JointCommand) -> JointCommand:
        if len(command.name) != len(command.position):
            raise ValueError("JointCommand name and position lengths must match")
        for name, value in zip(command.name, command.position, strict=True):
            validate_finite(name, value)

        safe_command = clip_and_validate_position_command(command, self._specs_dict)
        requested = dict(zip(command.name, command.position, strict=True))
        clipped = dict(zip(safe_command.name, safe_command.position, strict=True))
        for name, safe_val in clipped.items():
            req_val = requested.get(name)
            if req_val is None or req_val == safe_val:
                continue
            spec = self._specs_dict[name]
            logger.warning(
                "Position command for %s is outside [%s, %s] %s; clipping %s to %s.",
                name,
                spec.min_position,
                spec.max_position,
                spec.position_unit,
                req_val,
                safe_val,
            )
        return safe_command

    def set_command(self, command: JointCommand) -> None:
        """Apply a sparse position JointCommand with safety checks and step limiting."""
        with self._lock:
            if not self._connected:
                raise RuntimeError("AgibotG2Driver is not connected. Call connect() first.")
            if self._estopped:
                raise RuntimeError("AgibotG2Driver is latched in emergency_stop state.")
            if not self.config.output_enabled:
                if not self._warned_output_disabled:
                    logger.warning(
                        "output_enabled=false; ignoring JointCommand. "
                        "Set output_enabled: true in config after safety checks."
                    )
                    self._warned_output_disabled = True
                return

            mode = getattr(command, "mode", "position")
            if mode != "position":
                raise ValueError(
                    f"AgibotG2Driver requires JointCommand mode='position', got {mode!r}"
                )
            if not command.name or not command.position:
                raise ValueError("AgibotG2Driver requires non-empty position JointCommand")

            unknown = [name for name in command.name if name not in self._specs_dict]
            if unknown:
                raise ValueError(
                    f"JointCommand contains unknown or disabled joints: {unknown}"
                )

            safe_command = self._clip_position_command(command)
            updates = dict(zip(safe_command.name, safe_command.position, strict=True))

            if self._target_cache is None:
                state = self.get_state()
                self._target_cache = dict(zip(state.name, state.position, strict=True))

            prev_targets = dict(self._target_cache)
            proposed = dict(prev_targets)
            proposed.update(updates)

            # Enforce Agibot coupled joint bounds (waist 1-4 & wrist 6-7) + torso pitch envelope
            if self.config.enforce_coupled_bounds or self.config.max_torso_pitch_rad is not None:
                violations = check_coupled_constraints(
                    proposed,
                    enforce_coupled_bounds=self.config.enforce_coupled_bounds,
                    max_torso_pitch_rad=self.config.max_torso_pitch_rad,
                )
                if violations:
                    if self.config.step_guard_mode == "reject":
                        raise ValueError(
                            "JointCommand violates G2 coupled safety constraints: "
                            + "; ".join(violations)
                        )
                    proposed, adjusted = project_coupled_constraints(
                        proposed,
                        self._joint_bounds,
                        enforce_coupled_bounds=self.config.enforce_coupled_bounds,
                        max_torso_pitch_rad=self.config.max_torso_pitch_rad,
                    )
                    logger.warning(
                        "Projecting JointCommand onto G2 coupled safety envelope (%s).",
                        ", ".join(adjusted),
                    )

            # Proportional per-step delta guard preserves coupled multi-joint ratios
            max_step = self.config.max_step_rad
            body_deltas: dict[str, float] = {
                name: proposed[name] - prev_targets[name]
                for name in self._joint_order
                if name not in _GRIPPER_JOINT_SET
            }
            max_delta = max((abs(d) for d in body_deltas.values()), default=0.0)
            merged = dict(proposed)
            if max_delta > max_step:
                worst_name = max(body_deltas, key=lambda k: abs(body_deltas[k]))
                worst_delta = body_deltas[worst_name]
                if self.config.step_guard_mode == "reject":
                    raise ValueError(
                        f"Step for {worst_name} exceeds max_step_rad={max_step:.4f} "
                        f"(prev={prev_targets[worst_name]:.4f}, "
                        f"requested={proposed[worst_name]:.4f}, delta={worst_delta:.4f})"
                    )
                scale = max_step / max_delta
                for name, delta in body_deltas.items():
                    if abs(delta) > 0.0:
                        clamped = prev_targets[name] + delta * scale
                        if abs(delta) > max_step:
                            logger.warning(
                                "Clamping single-step delta for %s from %.4f to %.4f (max_step_rad=%.4f).",
                                name,
                                proposed[name],
                                clamped,
                                max_step,
                            )
                        merged[name] = clamped

            if self.config.require_safety_gate:
                status = self._transport.get_status()
                if not status.ok:
                    self._transport.stop_all()
                    raise RuntimeError(
                        f"G2 safety gate tripped before write: {status.issues}"
                    )

            self._transport.send_joint_positions(
                merged,
                control_mode=self.config.control_mode,
                control_period_sec=self.config.control_period_sec,
                velocity=self.config.joint_request_velocity,
                enable_low_latency=self.config.enable_low_latency,
            )
            self._target_cache = merged

    def set_locomotion_command(self, command: LocomotionCommand) -> None:
        """Apply a planar omnidirectional chassis velocity command `(vx, vy, wz)`."""
        with self._lock:
            if not self._connected:
                raise RuntimeError("AgibotG2Driver is not connected. Call connect() first.")
            if self._estopped:
                raise RuntimeError("AgibotG2Driver is latched in emergency_stop state.")
            if not self.config.chassis_output_enabled:
                if not self._warned_chassis_disabled:
                    logger.warning(
                        "chassis_output_enabled=false; ignoring LocomotionCommand."
                    )
                    self._warned_chassis_disabled = True
                return

            vx, vy, wz = _extract_locomotion_twist(command)
            vx_c = min(self.config.max_linear_x, max(-self.config.max_linear_x, vx))
            vy_c = min(self.config.max_linear_y, max(-self.config.max_linear_y, vy))
            wz_c = min(self.config.max_angular_z, max(-self.config.max_angular_z, wz))
            if (vx_c, vy_c, wz_c) != (vx, vy, wz):
                logger.warning(
                    "Clipping chassis velocity (%.3f, %.3f, %.3f) -> (%.3f, %.3f, %.3f).",
                    vx,
                    vy,
                    wz,
                    vx_c,
                    vy_c,
                    wz_c,
                )

            if self.config.require_safety_gate:
                status = self._transport.get_status()
                if not status.ok:
                    self._transport.stop_all()
                    raise RuntimeError(
                        f"G2 safety gate tripped before chassis write: {status.issues}"
                    )

            self._transport.send_chassis_velocity(vx_c, vy_c, wz_c)
