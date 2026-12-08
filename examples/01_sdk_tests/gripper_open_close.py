#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""OmniPicker gripper open/close minimal SDK test (`0.0` closed, `-0.78` open)."""

from __future__ import annotations

import argparse
import time


def _get(obj, key, default=None):
    return obj.get(key, default) if isinstance(obj, dict) else getattr(obj, key, default)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("left", "right"), default="left")
    parser.add_argument("--open-rad", type=float, default=-0.75)
    parser.add_argument("--close-rad", type=float, default=0.0)
    parser.add_argument("--velocity", type=float, default=0.0)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm-clear", action="store_true")
    args = parser.parse_args()

    import agibot_gdk as G

    G.gdk_init()
    try:
        robot = G.Robot()
        time.sleep(1.5)
        es = robot.get_end_state()
        print(f"Initial {args.side} end state:", _get(es, f"{args.side}_end_state"))

        if not (args.execute and args.confirm_clear):
            print("[DRY-RUN] Pass --execute --confirm-clear (with empty jaws) to cycle gripper.")
            return 0

        tool_group = "left_tool" if args.side == "left" else "right_tool"
        for label, pos in (("open", args.open_rad), ("close", args.close_rad)):
            ret = robot.move_end_effector_joint([float(pos)], [float(args.velocity)], tool_group)
            print(f"[{label}] move_end_effector_joint({tool_group}, pos={pos:.3f}) -> ret={ret}")
            time.sleep(1.5)
        print(f"Final {args.side} end state:", _get(robot.get_end_state(), f"{args.side}_end_state"))
    finally:
        G.gdk_release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
