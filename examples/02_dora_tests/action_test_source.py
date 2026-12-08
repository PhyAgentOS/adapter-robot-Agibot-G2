#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Dora action publisher testing `agibot_g2/action` subscription with safe small targets."""

from __future__ import annotations

import argparse
import math
import time

from dora import Node
from forge_msgs import JointCommand, JointState


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--joint", default="idx11_head_joint1", help="Target joint to oscillate safely")
    parser.add_argument("--amplitude", type=float, default=0.15, help="Sine amplitude in radians")
    parser.add_argument("--max-steps", type=int, default=30, help="Total commands before exiting")
    args = parser.parse_args()

    node = Node()
    start = time.monotonic()
    sent = 0
    for event in node:
        etype = event["type"]
        if etype == "INPUT" and event["id"] == "tick":
            elapsed = time.monotonic() - start
            target = args.amplitude * math.sin(1.2 * elapsed)
            cmd = JointCommand(name=[args.joint], mode="position", position=[target])
            node.send_output("action", cmd.to_arrow())
            sent += 1
            if sent >= args.max_steps:
                break
        elif etype == "INPUT" and event["id"] == "state":
            state = JointState.from_arrow(event["value"])
            if args.joint in state.name:
                idx = state.name.index(args.joint)
                print(
                    f"[action_test_source] step={sent} {args.joint} actual={state.position[idx]:+.4f} rad",
                    flush=True,
                )
        elif etype in {"STOP", "ERROR"}:
            break
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
