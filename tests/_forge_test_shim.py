# SPDX-License-Identifier: Apache-2.0

"""Optional minimal Forge shim ONLY when running unit tests outside `uv sync`.

When `forge_common`, `forge_msgs`, and `forge_robot` are installed (the normal
Forge 2.x environment), this module does nothing and tests run directly against
the real Forge 2.x packages.
"""

from __future__ import annotations

import logging
import sys
import types
from dataclasses import dataclass, field
from typing import Any


def ensure_forge_available() -> None:
    try:
        import forge_common  # noqa: F401
        import forge_msgs  # noqa: F401
        import forge_robot  # noqa: F401
        return
    except ImportError:
        pass

    # forge_common
    fc = types.ModuleType("forge_common")
    fc.get_logger = logging.getLogger  # type: ignore[attr-defined]
    sys.modules["forge_common"] = fc

    # forge_msgs
    fm = types.ModuleType("forge_msgs")

    @dataclass
    class JointState:
        name: list[str]
        position: list[float]
        velocity: list[float] = field(default_factory=list)
        effort: list[float] = field(default_factory=list)

    @dataclass
    class JointCommand:
        name: list[str]
        position: list[float]
        mode: str = "position"
        velocity: list[float] = field(default_factory=list)
        effort: list[float] = field(default_factory=list)
        kp: list[float] = field(default_factory=list)
        kd: list[float] = field(default_factory=list)

    @dataclass
    class LocomotionCommand:
        vx: float = 0.0
        vy: float = 0.0
        wz: float = 0.0

    fm.JointState = JointState  # type: ignore[attr-defined]
    fm.JointCommand = JointCommand  # type: ignore[attr-defined]
    fm.LocomotionCommand = LocomotionCommand  # type: ignore[attr-defined]
    sys.modules["forge_msgs"] = fm

    # forge_robot
    fr = types.ModuleType("forge_robot")

    class BaseRobotDriver:
        pass

    @dataclass(frozen=True)
    class ActuatorSpec:
        name: str
        kind: str = "revolute"
        mode: str = "position"
        min_position: float = -3.14159
        max_position: float = 3.14159
        position_unit: str = "radians"

    def specs_by_name(specs: Any) -> dict[str, ActuatorSpec]:
        return {spec.name: spec for spec in specs}

    def clip_and_validate_position_command(
        command: JointCommand, specs: dict[str, ActuatorSpec]
    ) -> JointCommand:
        clipped_names: list[str] = []
        clipped_pos: list[float] = []
        for name, value in zip(command.name, command.position, strict=True):
            if name not in specs:
                raise ValueError(f"Unknown actuator: {name}")
            spec = specs[name]
            clipped_names.append(name)
            clipped_pos.append(min(spec.max_position, max(spec.min_position, float(value))))
        return JointCommand(name=clipped_names, position=clipped_pos, mode=command.mode)

    fr.BaseRobotDriver = BaseRobotDriver  # type: ignore[attr-defined]
    fr.ActuatorSpec = ActuatorSpec  # type: ignore[attr-defined]
    fr.specs_by_name = specs_by_name  # type: ignore[attr-defined]
    fr.clip_and_validate_position_command = clip_and_validate_position_command  # type: ignore[attr-defined]
    sys.modules["forge_robot"] = fr
