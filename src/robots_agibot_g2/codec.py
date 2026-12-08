# SPDX-License-Identifier: Apache-2.0

"""OmniPicker gripper conversions and finite checks at the Forge/GDK boundary.

Authoritative URDF (`G2_t2v2_crsB_omnipicker.urdf`) and `agibot_gdk 3.2.3`
both model the OmniPicker active joint (`idx31_gripper_l_inner_joint1` /
`idx71_gripper_r_inner_joint1`) as a revolute joint in radians:
  - `0.0 rad`             : fully closed
  - `-0.7853981633974483` : fully open (`-pi / 4`; real hardware reads ~`-0.784`)
"""

from __future__ import annotations

import math

OMNIPICKER_OPEN_RAD = -math.pi / 4.0  # -0.7853981633974483 rad (URDF lower)
OMNIPICKER_CLOSED_RAD = 0.0           # 0.0 rad (URDF upper)
OMNIPICKER_MEASURED_OPEN_RAD = -0.7839337083333334


def validate_finite(name: str, value: float) -> float:
    """Ensure a joint or gripper scalar is finite and return it as float."""
    if isinstance(value, bool):
        raise TypeError(f"{name} must be numeric, got bool")
    numeric = float(value)
    if not math.isfinite(numeric):
        raise ValueError(f"Position command for {name} must be finite, got {value!r}")
    return numeric


def validate_omnipicker_rad(position_rad: float, *, name: str = "gripper") -> float:
    """Validate an OmniPicker joint command in radians (`[-pi/4, 0.0]`)."""
    val = validate_finite(name, position_rad)
    if not (OMNIPICKER_OPEN_RAD - 1e-6 <= val <= OMNIPICKER_CLOSED_RAD + 1e-6):
        raise ValueError(
            f"{name} angle must be within [{OMNIPICKER_OPEN_RAD:.6f}, "
            f"{OMNIPICKER_CLOSED_RAD:.6f}] rad (0=closed, -pi/4=open); got {position_rad!r}"
        )
    return min(OMNIPICKER_CLOSED_RAD, max(OMNIPICKER_OPEN_RAD, val))


def normalized_open_to_omnipicker_rad(open_ratio: float) -> float:
    """Convert normalized openness (`0.0`=closed .. `1.0`=open) to SDK/URDF radians."""
    val = validate_finite("open_ratio", open_ratio)
    if not (0.0 <= val <= 1.0):
        raise ValueError(f"open_ratio must be in [0.0, 1.0], got {open_ratio!r}")
    return val * OMNIPICKER_OPEN_RAD


def omnipicker_rad_to_normalized_open(position_rad: float) -> float:
    """Convert SDK/URDF radians (`0.0`=closed .. `-pi/4`=open) to `[0.0, 1.0]`."""
    val = validate_finite("position_rad", position_rad)
    ratio = val / OMNIPICKER_OPEN_RAD
    return min(1.0, max(0.0, ratio))
