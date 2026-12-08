#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Minimal Dora camera topic subscriber verifying G2 head & wrist RGB streams."""

from __future__ import annotations

import argparse

from dora import Node


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--max-frames", type=int, default=15, help="Total frames across all camera topics")
    args = parser.parse_args()

    node = Node()
    counts: dict[str, int] = {}
    total = 0
    for event in node:
        etype = event["type"]
        if etype == "INPUT":
            topic = event["id"]
            val = event["value"]
            nbytes = getattr(val, "nbytes", len(val))
            counts[topic] = counts.get(topic, 0) + 1
            total += 1
            print(
                f"[camera_echo_sink] topic={topic} frame={counts[topic]} bytes={nbytes}",
                flush=True,
            )
            if total >= args.max_frames:
                break
        elif etype in {"STOP", "ERROR"}:
            break
    print(f"[camera_echo_sink] summary={counts}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
