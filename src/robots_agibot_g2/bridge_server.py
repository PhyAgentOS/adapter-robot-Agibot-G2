#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Standalone Python 3.10+ TCP NDJSON bridge wrapping `agibot_gdk 3.2.3`.

Run this process inside G2's Python 3.10 `gdk` conda environment so the
Python 3.12 Forge 2.x / Dora 1.x node (`robots-agibot-g2`) can read state and
optionally send bounded commands without Python C-extension ABI conflicts.

Safety defaults:
  - Read-only unless `--allow-write` is explicitly passed.
  - Chassis velocity blocked unless `--allow-chassis` is explicitly passed.
  - Low-latency channel disabled (`enable_low_latency=False`) unless explicitly
    allowed with `--allow-low-latency` (not recommended).
  - Client disconnect triggers an automatic dead-man stop (`stop_all()`).
"""

from __future__ import annotations

import argparse
import json
import signal
import socket
import socketserver
import sys
import threading
from pathlib import Path
from typing import Any

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    __package__ = "robots_agibot_g2"

from robots_agibot_g2.codec import validate_finite
from robots_agibot_g2.safety import (
    AGIBOT_G2_SAFE_SOFT_LIMITS,
    DEFAULT_MAX_TORSO_PITCH_RAD,
    SafetyProfile,
    check_coupled_constraints,
)
from robots_agibot_g2.transport import DirectGdkTransport, G2Transport, MockG2Transport


class GdkBridgeServer(socketserver.ThreadingTCPServer):
    """Single-robot NDJSON TCP server with defense-in-depth safety flags."""

    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: tuple[str, int],
        transport: G2Transport,
        *,
        allow_write: bool = False,
        allow_chassis: bool = False,
        allow_low_latency: bool = False,
        safety_profile: SafetyProfile = "safe",
        max_torso_pitch_rad: float | None = DEFAULT_MAX_TORSO_PITCH_RAD,
    ) -> None:
        if safety_profile not in {"safe", "urdf_full"}:
            raise ValueError(f"Unsupported safety_profile: {safety_profile!r}")
        self.transport = transport
        self.allow_write = bool(allow_write)
        self.allow_chassis = bool(allow_chassis)
        self.allow_low_latency = bool(allow_low_latency)
        self.safety_profile: SafetyProfile = safety_profile
        self.max_torso_pitch_rad = (
            max_torso_pitch_rad if safety_profile == "safe" else None
        )
        self.rpc_lock = threading.RLock()
        super().__init__(server_address, _BridgeRequestHandler)

    def _validate_server_safety(self, targets: dict[str, float]) -> None:
        for name, val in targets.items():
            validate_finite(name, val)
        if self.safety_profile != "safe":
            return
        tol = 1e-4
        for name, val in targets.items():
            if name in AGIBOT_G2_SAFE_SOFT_LIMITS:
                lo, hi = AGIBOT_G2_SAFE_SOFT_LIMITS[name]
                if val < lo - tol or val > hi + tol:
                    raise ValueError(
                        f"Bridge safety_profile='safe' rejected {name}={val:.4f} rad "
                        f"outside safe range [{lo:.4f}, {hi:.4f}] rad"
                    )
        violations = check_coupled_constraints(
            targets,
            enforce_coupled_bounds=True,
            max_torso_pitch_rad=self.max_torso_pitch_rad,
        )
        if violations:
            raise ValueError(
                "Bridge safety_profile='safe' rejected coupled constraint violation: "
                + "; ".join(violations)
            )

    def dispatch(self, op: str, params: dict[str, Any]) -> dict[str, Any]:
        with self.rpc_lock:
            if op == "ping":
                return {
                    "protocol": "agibot-g2-bridge-v1",
                    "allow_write": self.allow_write,
                    "allow_chassis": self.allow_chassis,
                    "safety_profile": self.safety_profile,
                }
            if op == "get_state":
                st = self.transport.get_state()
                return {
                    "timestamp_ns": st.timestamp_ns,
                    "positions": st.positions,
                    "velocities": st.velocities,
                    "efforts": st.efforts,
                    "errors": st.errors,
                }
            if op == "get_status":
                hs = self.transport.get_status()
                return {
                    "ok": hs.ok,
                    "issues": hs.issues,
                    "left_end_model": hs.left_end_model,
                    "right_end_model": hs.right_end_model,
                    "mc_mode": hs.mc_mode,
                    "mc_error_code": hs.mc_error_code,
                    "mc_error_msg": hs.mc_error_msg,
                    "collision_pairs": hs.collision_pairs,
                    "raw": hs.raw,
                }
            if op == "set_joints":
                if not self.allow_write:
                    raise PermissionError(
                        "Bridge server is read-only; restart with --allow-write to permit joint motion."
                    )
                low_latency = bool(params.get("enable_low_latency", False))
                if low_latency and not self.allow_low_latency:
                    raise PermissionError(
                        "enable_low_latency=True is refused by bridge server (collision protection required)."
                    )
                targets = {str(k): validate_finite(str(k), v) for k, v in params["targets"].items()}
                self._validate_server_safety(targets)
                self.transport.send_joint_positions(
                    targets,
                    control_mode=str(params.get("control_mode", "joint_servo")),
                    control_period_sec=float(params.get("control_period_sec", 0.02)),
                    velocity=float(params.get("velocity", 0.25)),
                    enable_low_latency=low_latency,
                )
                return {"written": len(targets)}
            if op == "set_chassis":
                if not self.allow_chassis:
                    raise PermissionError(
                        "Bridge server blocks chassis motion; restart with --allow-chassis to permit."
                    )
                self.transport.send_chassis_velocity(
                    float(params.get("vx", 0.0)),
                    float(params.get("vy", 0.0)),
                    float(params.get("wz", 0.0)),
                )
                return {"written": True}
            if op == "stop":
                self.transport.stop_all()
                return {"stopped": True}
            raise ValueError(f"Unknown bridge op: {op!r}")


class _BridgeRequestHandler(socketserver.StreamRequestHandler):
    server: GdkBridgeServer

    def handle(self) -> None:
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            for raw_line in self.rfile:
                line = raw_line.strip()
                if not line:
                    continue
                req_id: Any = None
                try:
                    req = json.loads(line.decode("utf-8"))
                    req_id = req.get("id")
                    op = str(req["op"])
                    params = req.get("params") or {}
                    data = self.server.dispatch(op, params)
                    reply: dict[str, Any] = {"id": req_id, "ok": True, "data": data}
                except Exception as exc:  # noqa: BLE001
                    reply = {"id": req_id, "ok": False, "error": str(exc)}
                encoded = (json.dumps(reply, separators=(",", ":")) + "\n").encode("utf-8")
                self.wfile.write(encoded)
                self.wfile.flush()
        finally:
            # Dead-man safety stop whenever a controlling client drops.
            if self.server.allow_write or self.server.allow_chassis:
                try:
                    with self.server.rpc_lock:
                        self.server.transport.stop_all()
                except Exception:
                    pass


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Agibot G2 Python 3.10 GDK Bridge Server")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=19850, help="Bind port (default: 19850)")
    parser.add_argument("--mock", action="store_true", help="Run with MockG2Transport (no GDK)")
    parser.add_argument(
        "--allow-write",
        action="store_true",
        help="Allow joint/gripper commands (default: read-only)",
    )
    parser.add_argument(
        "--allow-chassis",
        action="store_true",
        help="Allow chassis velocity commands (default: disabled)",
    )
    parser.add_argument(
        "--allow-low-latency",
        action="store_true",
        help="Allow GDK low-latency channel (NOT recommended; bypasses collision guard)",
    )
    parser.add_argument(
        "--safety-profile",
        choices=("safe", "urdf_full"),
        default="safe",
        help="Server-side joint/coupled safety profile (default: safe)",
    )
    parser.add_argument(
        "--settle-sec",
        type=float,
        default=1.5,
        help="Initial settle wait after gdk_init() in seconds",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    transport: G2Transport
    if args.mock:
        transport = MockG2Transport()
    else:
        transport = DirectGdkTransport(
            settle_sec=args.settle_sec,
            enable_chassis=args.allow_chassis,
        )

    transport.connect()
    server = GdkBridgeServer(
        (args.host, args.port),
        transport,
        allow_write=args.allow_write,
        allow_chassis=args.allow_chassis,
        allow_low_latency=args.allow_low_latency,
        safety_profile=args.safety_profile,
    )

    def _shutdown(signum: int, _frame: object) -> None:
        print(f"\n[g2-bridge] received signal {signum}, stopping...", flush=True)
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    mode = "MOCK" if args.mock else "GDK"
    print(
        f"[g2-bridge] listening on {args.host}:{args.port} | backend={mode} "
        f"allow_write={args.allow_write} allow_chassis={args.allow_chassis}",
        flush=True,
    )
    try:
        server.serve_forever()
    finally:
        server.server_close()
        transport.disconnect()
        print("[g2-bridge] stopped cleanly.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
