#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Minimal Dora subscriber verifying `agibot_g2/state` JointState messages."""

from __future__ import annotations

import argparse

from dora import Node
from forge_msgs import JointState


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--max-frames", type=int, default=10)
    args = parser.parse_args()

    node = Node()
    count = 0
    for event in node:
        if event["type"] == "INPUT" and event["id"] == "state":
            state = JointState.from_arrow(event["value"])
            count += 1
            print(
                f"[state_echo_sink] frame={count} joints={len(state.name)} "
                f"first={state.name[0]}:{state.position[0]:+.3f} "
                f"last={state.name[-1]}:{state.position[-1]:+.3f}",
                flush=True,
            )
            if count >= args.max_frames:
                break
        elif event["type"] in {"STOP", "ERROR"}:
            break
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
