#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Read one frame from G2 head and wrist RGB cameras via agibot_gdk.Camera."""

from __future__ import annotations

import time


CAMS = ("kHeadColor", "kHandLeftColor", "kHandRightColor")


def main() -> int:
    import agibot_gdk as G

    G.gdk_init()
    cam = None
    try:
        types = [getattr(G.CameraType, name) for name in CAMS]
        try:
            cam = G.Camera(types)
        except TypeError:
            cam = G.Camera()
        time.sleep(2.0)
        for name in CAMS:
            img = cam.get_latest_image(getattr(G.CameraType, name), 500.0)
            if img is None:
                print(f"  {name:18s}: NO FRAME")
                continue
            print(
                f"  {name:18s}: {img.width}x{img.height} enc={img.encoding} "
                f"ts_ns={img.timestamp_ns}"
            )
    finally:
        if cam is not None:
            cam.close_camera()
        G.gdk_release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
