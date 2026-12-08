#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Send zero chassis velocity and inspect G2 E-stop / fault / collision flags."""

from __future__ import annotations

import time


def main() -> int:
    import agibot_gdk as G

    G.gdk_init()
    try:
        robot = G.Robot()
        pnc = G.Pnc()
        time.sleep(1.5)

        twist = G.Twist()
        twist.linear = G.Vector3()
        twist.angular = G.Vector3()
        twist.linear.x = twist.linear.y = twist.linear.z = 0.0
        twist.angular.x = twist.angular.y = twist.angular.z = 0.0
        pnc.move_chassis(twist)
        print("[OK] Zero chassis Twist sent.")
        print("whole_body_status:", robot.get_whole_body_status())
        print("motion_control_status:", robot.get_motion_control_status())
    finally:
        G.gdk_release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
