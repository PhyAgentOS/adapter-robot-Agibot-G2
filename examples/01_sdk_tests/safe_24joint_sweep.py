#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Real Agibot G2 safe-envelope 24-joint low-speed acceptance sweep via agibot_gdk.

Safety guarantees:
  - Defaults to DRY-RUN (reads live state & prints planned trajectory without moving).
  - Requires BOTH `--execute` and `--confirm-clear` to actuate hardware.
  - Enforces `AGIBOT_G2_SAFE_SOFT_LIMITS`, all 18 Agibot coupled inequalities,
    and torso pitch stability (`|q1 + q2 + q3| <= 0.30 rad`).
  - Waist pitch (`idx01..03`) is ALWAYS commanded as a coupled upright squat/stand;
    never moves `idx01/02/03` independently.
  - Caps joint velocity to <= 0.40 rad/s (default 0.20 rad/s) and checks
    `get_whole_body_status()` + `get_motion_control_status()` before & during every move.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_DEFAULT_STANDBY_POSE,
    HEAD_JOINTS,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    resolve_joint_specs,
)
from robots_agibot_g2.safety import (
    DEFAULT_MAX_TORSO_PITCH_RAD,
    check_coupled_constraints,
    compute_waist_squat_angles,
    project_coupled_constraints,
)
from robots_agibot_g2.transport import DirectGdkTransport

ALL_GROUPS = ("gripper", "head", "left_arm", "right_arm", "waist")


def _scale_bound(center: float, bound: float, scale: float) -> float:
    return center + (bound - center) * scale


def _check_health_or_abort(transport: DirectGdkTransport, phase: str) -> None:
    st = transport.get_status()
    if not st.ok:
        transport.stop_all()
        raise RuntimeError(f"G2 safety gate tripped during '{phase}': {st.issues}")


def _move_body_joints_and_wait(
    transport: DirectGdkTransport,
    targets: dict[str, float],
    *,
    velocity: float,
    tolerance_rad: float,
    timeout_s: float,
    phase: str,
) -> dict[str, float]:
    _check_health_or_abort(transport, f"pre:{phase}")
    gdk = transport._gdk
    robot = transport._robot
    assert gdk is not None and robot is not None

    # Compute conservative life_time for JointControlReq
    cur = transport.get_state().positions
    max_dist = max((abs(targets[k] - cur.get(k, targets[k])) for k in targets), default=0.0)
    est_time = max(1.5, max_dist / max(velocity, 0.05) + 1.5)
    deadline = time.monotonic() + max(timeout_s, est_time + 2.0)

    req = gdk.JointControlReq()
    req.life_time = float(max(5.0, est_time + 3.0))
    req.joint_names = list(targets.keys())
    req.joint_positions = [float(targets[k]) for k in req.joint_names]
    req.joint_velocities = [float(velocity)] * len(req.joint_names)
    if hasattr(req, "detail"):
        req.detail = f"g2_safe_sweep:{phase}"
    ret = robot.joint_control_request(req)
    success = getattr(getattr(gdk, "GDKRes", None), "kSuccess", 0)
    if ret not in (None, 0, success):
        transport.stop_all()
        raise RuntimeError(f"joint_control_request rejected ({phase}): ret={ret}")

    while time.monotonic() < deadline:
        time.sleep(0.10)
        _check_health_or_abort(transport, f"move:{phase}")
        pos = transport.get_state().positions
        errs = {k: abs(pos.get(k, 0.0) - v) for k, v in targets.items()}
        if max(errs.values(), default=0.0) <= tolerance_rad:
            return {k: pos[k] for k in targets}

    pos = transport.get_state().positions
    return {k: pos.get(k, 0.0) for k in targets}


def _move_gripper_and_wait(
    transport: DirectGdkTransport,
    side: str,
    joint_name: str,
    target_rad: float,
    *,
    velocity: float = 0.0,
) -> float:
    _check_health_or_abort(transport, f"pre:gripper_{side}")
    robot = transport._robot
    gdk = transport._gdk
    assert robot is not None and gdk is not None
    tool_group = "left_tool" if side == "left" else "right_tool"
    ret = robot.move_end_effector_joint([float(target_rad)], [float(velocity)], tool_group)
    success = getattr(getattr(gdk, "GDKRes", None), "kSuccess", 0)
    if ret not in (None, 0, success):
        raise RuntimeError(f"move_end_effector_joint({tool_group}, {target_rad:.3f}) -> ret={ret}")
    time.sleep(1.5)
    _check_health_or_abort(transport, f"post:gripper_{side}")
    return float(transport.get_state().positions.get(joint_name, 0.0))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--group",
        choices=("all",) + ALL_GROUPS,
        default="all",
        help="Which joint group(s) to sweep (default: all)",
    )
    parser.add_argument(
        "--range-scale",
        type=float,
        default=0.50,
        help="Fraction (0.1..1.0) of the safe envelope around standby/home (default: 0.50 for first hardware test)",
    )
    parser.add_argument(
        "--velocity",
        type=float,
        default=0.20,
        help="Body/head/arm joint speed in rad/s (capped at 0.40 rad/s, default: 0.20)",
    )
    parser.add_argument(
        "--tolerance",
        type=float,
        default=0.05,
        help="Arrival tolerance in radians (default: 0.05)",
    )
    parser.add_argument(
        "--report",
        type=Path,
        default=REPO_ROOT / "validation_output" / "real_g2_24joint_sweep_report.json",
        help="Output JSON report path",
    )
    parser.add_argument("--execute", action="store_true", help="Actually actuate hardware")
    parser.add_argument(
        "--confirm-clear",
        action="store_true",
        help="Confirm 1.5m workspace is clear and physical E-stop is in hand",
    )
    parser.add_argument(
        "--non-interactive",
        action="store_true",
        help="Do not pause for Enter between joint groups",
    )
    args = parser.parse_args()

    if not (0.1 <= args.range_scale <= 1.0):
        raise SystemExit("--range-scale must be between 0.1 and 1.0")
    if not (0.05 <= args.velocity <= 0.40):
        raise SystemExit("--velocity must be between 0.05 and 0.40 rad/s for hardware safety")

    do_execute = bool(args.execute and args.confirm_clear)
    groups = ALL_GROUPS if args.group == "all" else (args.group,)

    safe_specs = {s.name: s for s in resolve_joint_specs(safety_profile="safe")}
    safe_bounds = {n: (safe_specs[n].min_position, safe_specs[n].max_position) for n in AGIBOT_G2_ACTUATOR_ORDER}

    transport = DirectGdkTransport(settle_sec=1.5, enable_chassis=False)
    transport.connect()
    try:
        status = transport.get_status()
        live_state = transport.get_state()
        live_pos = dict(live_state.positions)

        print(f"=== Agibot G2 Real-Robot Safe Sweep ({'EXECUTE' if do_execute else 'DRY-RUN'}) ===")
        print(
            f"Health ok={status.ok} | ends=({status.left_end_model}, {status.right_end_model}) | "
            f"mc_mode={status.mc_mode} | issues={status.issues}"
        )
        if not status.ok:
            raise RuntimeError(f"Refusing to proceed while G2 health is not OK: {status.issues}")

        # Build group plans relative to live posture (strictly projected onto safe envelope)
        def _safe_target(overrides: dict[str, float]) -> dict[str, float]:
            cand = dict(AGIBOT_G2_DEFAULT_STANDBY_POSE)
            cand.update({k: live_pos[k] for k in AGIBOT_G2_ACTUATOR_ORDER if k in live_pos})
            cand.update(overrides)
            proj, _ = project_coupled_constraints(
                cand,
                safe_bounds,
                enforce_coupled_bounds=True,
                max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
            )
            viol = check_coupled_constraints(
                proj,
                enforce_coupled_bounds=True,
                max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
            )
            if viol:
                raise RuntimeError(f"Internal safety check failed: {viol}")
            return {k: proj[k] for k in overrides}

        records: list[dict[str, Any]] = []

        for grp in groups:
            print(f"\n--- Group: {grp} (range_scale={args.range_scale:.2f}, vel={args.velocity:.2f} rad/s) ---")
            if do_execute and not args.non_interactive:
                ans = input(f"[CONFIRM] Workspace clear & E-stop ready for group '{grp}'? [Enter=go / q=abort]: ")
                if ans.strip().lower() == "q":
                    print("Aborted by operator.")
                    break

            if grp == "gripper":
                for side, jname in (
                    ("left", "idx31_gripper_l_inner_joint1"),
                    ("right", "idx71_gripper_r_inner_joint1"),
                ):
                    open_rad = round(-0.75 * args.range_scale, 4)
                    close_rad = 0.0
                    print(f"  {jname:<30} open={open_rad:+.3f} -> close={close_rad:+.3f} rad")
                    rec = {"joint": jname, "group": grp, "targets": [open_rad, close_rad]}
                    if do_execute:
                        a_open = _move_gripper_and_wait(transport, side, jname, open_rad)
                        a_close = _move_gripper_and_wait(transport, side, jname, close_rad)
                        rec["actuals"] = [round(a_open, 4), round(a_close, 4)]
                        rec["errors"] = [round(abs(a_open - open_rad), 4), round(abs(a_close - close_rad), 4)]
                        print(f"    -> actual=({a_open:+.4f}, {a_close:+.4f})")
                    records.append(rec)

            elif grp == "waist":
                # Coupled squat/stand keeping torso upright (q1 + q2 + q3 == 0)
                q1_s, q2_s, q3_s = (
                    live_pos["idx01_body_joint1"],
                    live_pos["idx02_body_joint2"],
                    live_pos["idx03_body_joint3"],
                )
                q1_tall, q2_tall, q3_tall = compute_waist_squat_angles(
                    max(0.0, 0.77 - 0.77 * args.range_scale), 0.0
                )
                q1_low, q2_low, q3_low = compute_waist_squat_angles(
                    min(1.0, 0.77 + 0.23 * args.range_scale), 0.0
                )
                wp_low = _safe_target(
                    {"idx01_body_joint1": q1_low, "idx02_body_joint2": q2_low, "idx03_body_joint3": q3_low}
                )
                wp_tall = _safe_target(
                    {"idx01_body_joint1": q1_tall, "idx02_body_joint2": q2_tall, "idx03_body_joint3": q3_tall}
                )
                wp_home = _safe_target(
                    {"idx01_body_joint1": q1_s, "idx02_body_joint2": q2_s, "idx03_body_joint3": q3_s}
                )
                print(
                    f"  waist_coupled(idx01..03)       low=({wp_low['idx01_body_joint1']:+.3f},{wp_low['idx02_body_joint2']:+.3f},{wp_low['idx03_body_joint3']:+.3f}) "
                    f"-> tall=({wp_tall['idx01_body_joint1']:+.3f},{wp_tall['idx02_body_joint2']:+.3f},{wp_tall['idx03_body_joint3']:+.3f}) -> home"
                )
                rec_w: dict[str, Any] = {
                    "joint": "idx01..03_coupled_squat",
                    "group": grp,
                    "waypoints": [wp_low, wp_tall, wp_home],
                }
                if do_execute:
                    w_vel = min(args.velocity, 0.18)
                    a1 = _move_body_joints_and_wait(
                        transport, wp_low, velocity=w_vel, tolerance_rad=args.tolerance, timeout_s=8.0, phase="waist_low"
                    )
                    a2 = _move_body_joints_and_wait(
                        transport, wp_tall, velocity=w_vel, tolerance_rad=args.tolerance, timeout_s=10.0, phase="waist_tall"
                    )
                    a3 = _move_body_joints_and_wait(
                        transport, wp_home, velocity=w_vel, tolerance_rad=args.tolerance, timeout_s=8.0, phase="waist_home"
                    )
                    rec_w["actuals"] = [a1, a2, a3]
                records.append(rec_w)

                # Individual waist roll (idx04) and yaw (idx05)
                for jname in ("idx04_body_joint4", "idx05_body_joint5"):
                    cur_v = live_pos[jname]
                    lo, hi = safe_bounds[jname]
                    t_lo = _safe_target({jname: _scale_bound(cur_v, lo, args.range_scale)})[jname]
                    t_hi = _safe_target({jname: _scale_bound(cur_v, hi, args.range_scale)})[jname]
                    print(f"  {jname:<30} {t_lo:+.3f} -> {t_hi:+.3f} -> {cur_v:+.3f} rad")
                    rec = {"joint": jname, "group": grp, "targets": [round(t_lo, 4), round(t_hi, 4), round(cur_v, 4)]}
                    if do_execute:
                        a_lo = _move_body_joints_and_wait(transport, {jname: t_lo}, velocity=args.velocity, tolerance_rad=args.tolerance, timeout_s=8.0, phase=f"{jname}_min")[jname]
                        a_hi = _move_body_joints_and_wait(transport, {jname: t_hi}, velocity=args.velocity, tolerance_rad=args.tolerance, timeout_s=8.0, phase=f"{jname}_max")[jname]
                        a_hm = _move_body_joints_and_wait(transport, {jname: cur_v}, velocity=args.velocity, tolerance_rad=args.tolerance, timeout_s=8.0, phase=f"{jname}_home")[jname]
                        rec["actuals"] = [round(a_lo, 4), round(a_hi, 4), round(a_hm, 4)]
                        print(f"    -> actual=({a_lo:+.4f}, {a_hi:+.4f}, {a_hm:+.4f})")
                    records.append(rec)

            else:
                joint_list = (
                    HEAD_JOINTS
                    if grp == "head"
                    else LEFT_ARM_JOINTS
                    if grp == "left_arm"
                    else RIGHT_ARM_JOINTS
                )
                for jname in joint_list:
                    cur_v = live_pos[jname]
                    lo, hi = safe_bounds[jname]
                    t_lo = _safe_target({jname: _scale_bound(cur_v, lo, args.range_scale)})[jname]
                    t_hi = _safe_target({jname: _scale_bound(cur_v, hi, args.range_scale)})[jname]
                    print(f"  {jname:<30} {t_lo:+.3f} -> {t_hi:+.3f} -> {cur_v:+.3f} rad")
                    rec = {"joint": jname, "group": grp, "targets": [round(t_lo, 4), round(t_hi, 4), round(cur_v, 4)]}
                    if do_execute:
                        a_lo = _move_body_joints_and_wait(transport, {jname: t_lo}, velocity=args.velocity, tolerance_rad=args.tolerance, timeout_s=10.0, phase=f"{jname}_min")[jname]
                        a_hi = _move_body_joints_and_wait(transport, {jname: t_hi}, velocity=args.velocity, tolerance_rad=args.tolerance, timeout_s=10.0, phase=f"{jname}_max")[jname]
                        a_hm = _move_body_joints_and_wait(transport, {jname: cur_v}, velocity=args.velocity, tolerance_rad=args.tolerance, timeout_s=10.0, phase=f"{jname}_home")[jname]
                        rec["actuals"] = [round(a_lo, 4), round(a_hi, 4), round(a_hm, 4)]
                        print(f"    -> actual=({a_lo:+.4f}, {a_hi:+.4f}, {a_hm:+.4f})")
                    records.append(rec)

        report = {
            "executed": do_execute,
            "groups": list(groups),
            "range_scale": args.range_scale,
            "velocity_rad_s": args.velocity,
            "initial_health_ok": status.ok,
            "ends": [status.left_end_model, status.right_end_model],
            "records": records,
        }
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"\nSaved report -> {args.report}")
        if not do_execute:
            print("[DRY-RUN COMPLETE] No motor moved. Pass --execute --confirm-clear to run on hardware.")
        return 0
    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Sending stop_all() immediately!", flush=True)
        transport.stop_all()
        return 130
    finally:
        transport.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
