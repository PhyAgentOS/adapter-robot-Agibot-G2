#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Passive read-only test: print all 24 G2 joints and whole-body health status."""

from __future__ import annotations

import argparse
import math
import time


def _get(obj, key, default=None):
    return obj.get(key, default) if isinstance(obj, dict) else getattr(obj, key, default)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=3, help="Number of snapshots to print")
    parser.add_argument("--interval", type=float, default=0.5, help="Seconds between snapshots")
    args = parser.parse_args()

    import agibot_gdk as G

    res = G.gdk_init()
    print(f"gdk_init -> {res}")
    try:
        robot = G.Robot()
        time.sleep(1.5)

        wb = robot.get_whole_body_status()
        mc = robot.get_motion_control_status()
        print("whole_body_status:", wb)
        print(
            f"motion_control: mode={_get(mc, 'mode')} "
            f"error_code={_get(mc, 'error_code')} "
            f"collision_pairs={_get(mc, 'collision_pairs_1')}"
        )

        for idx in range(args.samples):
            js = robot.get_joint_states()
            es = robot.get_end_state()
            print(f"\n--- Sample {idx + 1}/{args.samples} (ts={_get(js, 'timestamp')}) ---")
            for s in _get(js, "states", []):
                pos = float(_get(s, "motor_position", _get(s, "position", 0.0)))
                print(
                    f"  {_get(s, 'name'):30s}  pos={pos:+8.4f} rad ({math.degrees(pos):+7.2f} deg)  "
                    f"vel={float(_get(s, 'velocity', 0.0)):+6.3f}  err={_get(s, 'error_code', 0)}"
                )
            for side in ("left", "right"):
                st = _get(es, f"{side}_end_state", {}) or {}
                for name, est in zip(_get(st, "names", []), _get(st, "end_states", [])):
                    pos = float(_get(est, "position", 0.0))
                    print(
                        f"  {name:30s}  pos={pos:+8.4f} rad ({math.degrees(pos):+7.2f} deg)  "
                        f"err={_get(est, 'err_code', 0)}"
                    )
            if idx + 1 < args.samples:
                time.sleep(args.interval)
    finally:
        G.gdk_release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
