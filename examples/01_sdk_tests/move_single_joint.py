#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Low-speed, small-displacement single-joint verification via agibot_gdk.

Defaults to dry-run. Pass `--execute --confirm-clear` to actually move one joint.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from robots_agibot_g2.config import AGIBOT_G2_JOINT_SPECS_BY_NAME, BODY_JOINTS


def _get(obj, key, default=None):
    return obj.get(key, default) if isinstance(obj, dict) else getattr(obj, key, default)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--joint", default="idx11_head_joint1", help="Target joint name")
    parser.add_argument(
        "--delta",
        type=float,
        default=0.05,
        help="Displacement in radians (capped to +-0.10 rad for first test)",
    )
    parser.add_argument("--velocity", type=float, default=0.15, help="Joint speed (rad/s)")
    parser.add_argument("--execute", action="store_true", help="Send actual GDK motion commands")
    parser.add_argument(
        "--confirm-clear",
        action="store_true",
        help="Confirm workspace is clear and physical E-stop is in hand",
    )
    args = parser.parse_args()

    if args.joint not in BODY_JOINTS:
        raise SystemExit(f"Unsupported body joint {args.joint!r}. Choose from: {BODY_JOINTS}")
    if abs(args.delta) > 0.10:
        raise SystemExit("Refusing |delta| > 0.10 rad in minimal SDK test.")

    spec = AGIBOT_G2_JOINT_SPECS_BY_NAME[args.joint]
    import agibot_gdk as G

    G.gdk_init()
    try:
        robot = G.Robot()
        time.sleep(1.5)
        js = robot.get_joint_states()
        pos_map = {
            str(_get(s, "name")): float(_get(s, "motor_position", _get(s, "position", 0.0)))
            for s in _get(js, "states", [])
        }
        start_pos = pos_map[args.joint]
        target_pos = min(spec.max_position, max(spec.min_position, start_pos + args.delta))
        print(
            f"Joint={args.joint} limits=[{spec.min_position:.4f}, {spec.max_position:.4f}] "
            f"start={start_pos:.4f} -> target={target_pos:.4f} -> return={start_pos:.4f}"
        )

        if not (args.execute and args.confirm_clear):
            print("[DRY-RUN] No motion sent. Pass --execute --confirm-clear to actuate.")
            return 0

        for label, goal in (("step", target_pos), ("return", start_pos)):
            req = G.JointControlReq()
            req.life_time = 2.0
            req.joint_names = [args.joint]
            req.joint_positions = [float(goal)]
            req.joint_velocities = [float(args.velocity)]
            ret = robot.joint_control_request(req)
            print(f"[{label}] joint_control_request({args.joint}={goal:.4f}) -> ret={ret}")
            if ret not in (None, 0):
                raise RuntimeError(f"GDK rejected {label}: ret={ret}")
            time.sleep(2.0)
    finally:
        G.gdk_release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
