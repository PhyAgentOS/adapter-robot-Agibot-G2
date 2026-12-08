#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Dora end-effector test cycling both OmniPicker grippers (`0.0` closed <-> `-pi/4` open)."""

from __future__ import annotations

import argparse
import math

from dora import Node
from forge_msgs import JointCommand, JointState

LEFT_GRIPPER = "idx31_gripper_l_inner_joint1"
RIGHT_GRIPPER = "idx71_gripper_r_inner_joint1"
OPEN_RAD = -math.pi / 4.0
CLOSED_RAD = 0.0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cycles", type=int, default=4, help="Number of open/close transitions")
    args = parser.parse_args()

    node = Node()
    step = 0
    for event in node:
        etype = event["type"]
        if etype == "INPUT" and event["id"] == "tick":
            target = OPEN_RAD if (step % 2 == 0) else CLOSED_RAD
            cmd = JointCommand(
                name=[LEFT_GRIPPER, RIGHT_GRIPPER],
                mode="position",
                position=[target, target],
            )
            node.send_output("action", cmd.to_arrow())
            step += 1
            print(
                f"[gripper_test_source] step={step}/{args.cycles} cmd={target:+.4f} rad "
                f"({'OPEN' if target < -0.1 else 'CLOSED'})",
                flush=True,
            )
            if step >= args.cycles:
                break
        elif etype == "INPUT" and event["id"] == "state":
            state = JointState.from_arrow(event["value"])
            if LEFT_GRIPPER in state.name and RIGHT_GRIPPER in state.name:
                li = state.name.index(LEFT_GRIPPER)
                ri = state.name.index(RIGHT_GRIPPER)
                print(
                    f"[gripper_test_source] state L={state.position[li]:+.4f} R={state.position[ri]:+.4f} rad",
                    flush=True,
                )
        elif etype in {"STOP", "ERROR"}:
            break
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
