# SPDX-License-Identifier: Apache-2.0

"""Transport backends for Agibot G2: TCP NDJSON Bridge, Direct GDK, and Mock."""

from __future__ import annotations

import json
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Protocol

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_DEFAULT_STANDBY_POSE,
    HEAD_JOINTS,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    WAIST_JOINTS,
)


@dataclass
class RawJointState:
    """Hardware-agnostic snapshot of all G2 joint measurements."""

    timestamp_ns: int
    positions: dict[str, float]
    velocities: dict[str, float] = field(default_factory=dict)
    efforts: dict[str, float] = field(default_factory=dict)
    errors: dict[str, int] = field(default_factory=dict)


@dataclass
class RobotHealthStatus:
    """Structured safety/health snapshot from G2 whole-body and MC status."""

    ok: bool
    issues: list[str] = field(default_factory=list)
    left_end_model: str = "omnipicker"
    right_end_model: str = "omnipicker"
    mc_mode: int = 1
    mc_error_code: int = 0
    mc_error_msg: str = ""
    collision_pairs: list[Any] = field(default_factory=list)
    raw: dict[str, Any] = field(default_factory=dict)


class G2Transport(Protocol):
    """Low-level transport contract used by AgibotG2Driver."""

    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def get_state(self) -> RawJointState: ...
    def get_status(self) -> RobotHealthStatus: ...
    def send_joint_positions(
        self,
        targets: dict[str, float],
        *,
        control_mode: str,
        control_period_sec: float,
        velocity: float,
        enable_low_latency: bool,
    ) -> None: ...
    def send_chassis_velocity(self, vx: float, vy: float, wz: float) -> None: ...
    def stop_all(self) -> None: ...


class MockG2Transport:
    """In-memory simulated G2 transport for offline unit tests and Dora smoke runs."""

    def __init__(
        self,
        initial_pose: dict[str, float] | None = None,
        *,
        health_issues: list[str] | None = None,
    ) -> None:
        self._lock = threading.RLock()
        self.connected = False
        self._positions: dict[str, float] = dict(AGIBOT_G2_DEFAULT_STANDBY_POSE)
        if initial_pose:
            self._positions.update(initial_pose)
        self._velocities: dict[str, float] = dict.fromkeys(AGIBOT_G2_ACTUATOR_ORDER, 0.0)
        self._efforts: dict[str, float] = dict.fromkeys(AGIBOT_G2_ACTUATOR_ORDER, 0.0)
        self._health_issues: list[str] = list(health_issues or [])
        self.sent_joint_commands: list[dict[str, Any]] = []
        self.sent_chassis_commands: list[tuple[float, float, float]] = []
        self.stop_calls: int = 0

    def connect(self) -> None:
        with self._lock:
            self.connected = True

    def disconnect(self) -> None:
        with self._lock:
            if self.connected:
                self.stop_all()
            self.connected = False

    def set_health_issues(self, issues: list[str]) -> None:
        with self._lock:
            self._health_issues = list(issues)

    def get_state(self) -> RawJointState:
        with self._lock:
            if not self.connected:
                raise RuntimeError("MockG2Transport is not connected")
            return RawJointState(
                timestamp_ns=time.time_ns(),
                positions=dict(self._positions),
                velocities=dict(self._velocities),
                efforts=dict(self._efforts),
                errors=dict.fromkeys(AGIBOT_G2_ACTUATOR_ORDER, 0),
            )

    def get_status(self) -> RobotHealthStatus:
        with self._lock:
            if not self.connected:
                raise RuntimeError("MockG2Transport is not connected")
            return RobotHealthStatus(
                ok=len(self._health_issues) == 0,
                issues=list(self._health_issues),
                left_end_model="omnipicker",
                right_end_model="omnipicker",
                mc_mode=1,
                mc_error_code=0,
            )

    def send_joint_positions(
        self,
        targets: dict[str, float],
        *,
        control_mode: str,
        control_period_sec: float,
        velocity: float,
        enable_low_latency: bool,
    ) -> None:
        with self._lock:
            if not self.connected:
                raise RuntimeError("MockG2Transport is not connected")
            self._positions.update({k: float(v) for k, v in targets.items()})
            self.sent_joint_commands.append(
                {
                    "targets": dict(targets),
                    "control_mode": control_mode,
                    "control_period_sec": control_period_sec,
                    "velocity": velocity,
                    "enable_low_latency": enable_low_latency,
                }
            )

    def send_chassis_velocity(self, vx: float, vy: float, wz: float) -> None:
        with self._lock:
            if not self.connected:
                raise RuntimeError("MockG2Transport is not connected")
            self.sent_chassis_commands.append((float(vx), float(vy), float(wz)))

    def stop_all(self) -> None:
        with self._lock:
            self.stop_calls += 1
            self.sent_chassis_commands.append((0.0, 0.0, 0.0))


class TcpJsonBridgeTransport:
    """Stdlib TCP NDJSON client connecting Python 3.12 Forge node to py3.10 GDK Bridge."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 19850,
        *,
        timeout_sec: float = 2.0,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.timeout_sec = float(timeout_sec)
        self._lock = threading.RLock()
        self._sock: socket.socket | None = None
        self._rfile: Any = None
        self._req_id = 0

    def connect(self) -> None:
        with self._lock:
            if self._sock is not None:
                return
            sock = socket.create_connection((self.host, self.port), timeout=self.timeout_sec)
            sock.settimeout(self.timeout_sec)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._sock = sock
            self._rfile = sock.makefile("rb")
            try:
                reply = self._rpc("ping", {})
                if not reply.get("ok"):
                    raise RuntimeError(f"GDK bridge ping failed: {reply}")
            except Exception:
                self._close_socket()
                raise

    def _close_socket(self) -> None:
        try:
            if self._rfile is not None:
                self._rfile.close()
        finally:
            self._rfile = None
            if self._sock is not None:
                try:
                    self._sock.close()
                finally:
                    self._sock = None

    def disconnect(self) -> None:
        with self._lock:
            if self._sock is None:
                return
            try:
                self._rpc("stop", {})
            except Exception:
                pass
            finally:
                self._close_socket()

    def _rpc(self, op: str, params: dict[str, Any]) -> dict[str, Any]:
        if self._sock is None or self._rfile is None:
            raise RuntimeError("TcpJsonBridgeTransport is not connected")
        self._req_id += 1
        req = {"id": self._req_id, "op": op, "params": params}
        payload = (json.dumps(req, separators=(",", ":")) + "\n").encode("utf-8")
        try:
            self._sock.sendall(payload)
            line = self._rfile.readline()
        except OSError as exc:
            raise RuntimeError(
                f"GDK bridge I/O failed during {op!r} ({self.host}:{self.port}): {exc}"
            ) from exc
        if not line:
            raise RuntimeError(f"GDK bridge closed connection during {op!r}")
        reply = json.loads(line.decode("utf-8"))
        if not reply.get("ok", False):
            raise RuntimeError(
                f"GDK bridge rejected {op!r}: {reply.get('error', 'unknown error')}"
            )
        return reply

    def get_state(self) -> RawJointState:
        with self._lock:
            data = self._rpc("get_state", {})["data"]
            return RawJointState(
                timestamp_ns=int(data.get("timestamp_ns", 0)),
                positions={k: float(v) for k, v in data["positions"].items()},
                velocities={k: float(v) for k, v in data.get("velocities", {}).items()},
                efforts={k: float(v) for k, v in data.get("efforts", {}).items()},
                errors={k: int(v) for k, v in data.get("errors", {}).items()},
            )

    def get_status(self) -> RobotHealthStatus:
        with self._lock:
            data = self._rpc("get_status", {})["data"]
            return RobotHealthStatus(
                ok=bool(data.get("ok", False)),
                issues=list(data.get("issues", [])),
                left_end_model=str(data.get("left_end_model", "")),
                right_end_model=str(data.get("right_end_model", "")),
                mc_mode=int(data.get("mc_mode", -1)),
                mc_error_code=int(data.get("mc_error_code", 0)),
                mc_error_msg=str(data.get("mc_error_msg", "")),
                collision_pairs=list(data.get("collision_pairs", [])),
                raw=dict(data.get("raw", {})),
            )

    def send_joint_positions(
        self,
        targets: dict[str, float],
        *,
        control_mode: str,
        control_period_sec: float,
        velocity: float,
        enable_low_latency: bool,
    ) -> None:
        with self._lock:
            self._rpc(
                "set_joints",
                {
                    "targets": {k: float(v) for k, v in targets.items()},
                    "control_mode": control_mode,
                    "control_period_sec": float(control_period_sec),
                    "velocity": float(velocity),
                    "enable_low_latency": bool(enable_low_latency),
                },
            )

    def send_chassis_velocity(self, vx: float, vy: float, wz: float) -> None:
        with self._lock:
            self._rpc("set_chassis", {"vx": float(vx), "vy": float(vy), "wz": float(wz)})

    def stop_all(self) -> None:
        with self._lock:
            if self._sock is not None:
                self._rpc("stop", {})


def _gdk_field(obj: Any, key: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(key, default)
    return getattr(obj, key, default)


class DirectGdkTransport:
    """In-process `agibot_gdk` transport (requires matching Python ABI, e.g. py3.10)."""

    def __init__(self, *, settle_sec: float = 1.5, enable_chassis: bool = False) -> None:
        self.settle_sec = float(settle_sec)
        self.enable_chassis = bool(enable_chassis)
        self._lock = threading.RLock()
        self._gdk: Any = None
        self._robot: Any = None
        self._pnc: Any = None
        self._chassis_claimed = False

    def connect(self) -> None:
        with self._lock:
            if self._robot is not None:
                return
            try:
                import agibot_gdk as gdk  # type: ignore[import-not-found]
            except ImportError as exc:
                raise RuntimeError(
                    "agibot_gdk is not importable in this Python interpreter. "
                    "On Agibot G2, agibot_gdk 3.2.3 is compiled for Python 3.10; "
                    "use backend='bridge' with scripts/start_gdk_bridge_on_g2.sh."
                ) from exc

            res = gdk.gdk_init()
            success = getattr(getattr(gdk, "GDKRes", None), "kSuccess", 0)
            if res not in (None, 0, success):
                raise RuntimeError(f"agibot_gdk.gdk_init() failed: {res!r}")
            self._gdk = gdk
            self._robot = gdk.Robot()
            if self.enable_chassis:
                self._pnc = gdk.Pnc()
            if self.settle_sec > 0:
                time.sleep(self.settle_sec)

    def disconnect(self) -> None:
        with self._lock:
            if self._gdk is None:
                return
            try:
                self.stop_all()
            except Exception:
                pass
            try:
                self._gdk.gdk_release()
            finally:
                self._robot = None
                self._pnc = None
                self._gdk = None
                self._chassis_claimed = False

    def get_state(self) -> RawJointState:
        with self._lock:
            if self._robot is None:
                raise RuntimeError("DirectGdkTransport is not connected")
            js = self._robot.get_joint_states()
            positions: dict[str, float] = {}
            velocities: dict[str, float] = {}
            efforts: dict[str, float] = {}
            errors: dict[str, int] = {}
            for entry in _gdk_field(js, "states", []) or []:
                name = str(_gdk_field(entry, "name"))
                # Verified on G2: motor_position matches position; prefer position if finite.
                pos = float(_gdk_field(entry, "motor_position", _gdk_field(entry, "position", 0.0)))
                positions[name] = pos
                velocities[name] = float(_gdk_field(entry, "velocity", 0.0))
                efforts[name] = float(_gdk_field(entry, "effort", 0.0))
                errors[name] = int(_gdk_field(entry, "error_code", 0) or 0)

            es = self._robot.get_end_state()
            for side in ("left", "right"):
                side_state = _gdk_field(es, f"{side}_end_state", {}) or {}
                names = _gdk_field(side_state, "names", []) or []
                end_states = _gdk_field(side_state, "end_states", []) or []
                for jname, est in zip(names, end_states):
                    name = str(jname)
                    positions[name] = float(_gdk_field(est, "position", 0.0))
                    velocities[name] = float(_gdk_field(est, "velocity", 0.0))
                    efforts[name] = float(_gdk_field(est, "effort", 0.0))
                    errors[name] = int(_gdk_field(est, "err_code", 0) or 0)

            return RawJointState(
                timestamp_ns=int(_gdk_field(js, "timestamp", 0) or 0),
                positions=positions,
                velocities=velocities,
                efforts=efforts,
                errors=errors,
            )

    def get_status(self) -> RobotHealthStatus:
        with self._lock:
            if self._robot is None:
                raise RuntimeError("DirectGdkTransport is not connected")
            wb = self._robot.get_whole_body_status()
            mc = self._robot.get_motion_control_status()
            issues: list[str] = []
            for side in ("left", "right"):
                if _gdk_field(wb, f"{side}_arm_error", 0):
                    issues.append(f"{side}_arm_error={_gdk_field(wb, f'{side}_arm_error')}")
                if _gdk_field(wb, f"{side}_arm_estop", False):
                    issues.append(f"{side}_arm_estop=True")
                if _gdk_field(wb, f"{side}_end_error", 0):
                    issues.append(f"{side}_end_error={_gdk_field(wb, f'{side}_end_error')}")
            for key in ("waist_error", "lift_error", "neck_error", "chassis_error"):
                if _gdk_field(wb, key, 0):
                    issues.append(f"{key}={_gdk_field(wb, key)}")

            mc_err = int(_gdk_field(mc, "error_code", 0) or 0)
            mc_msg = str(_gdk_field(mc, "error_msg", "") or "")
            if mc_err:
                issues.append(f"mc_error={mc_err} ({mc_msg})")
            coll = list(_gdk_field(mc, "collision_pairs_1", []) or [])
            if coll:
                issues.append(f"collision_pairs={coll}")

            return RobotHealthStatus(
                ok=len(issues) == 0,
                issues=issues,
                left_end_model=str(_gdk_field(wb, "left_end_model", "")),
                right_end_model=str(_gdk_field(wb, "right_end_model", "")),
                mc_mode=int(_gdk_field(mc, "mode", -1)),
                mc_error_code=mc_err,
                mc_error_msg=mc_msg,
                collision_pairs=coll,
                raw=dict(wb) if isinstance(wb, dict) else {},
            )

    def send_joint_positions(
        self,
        targets: dict[str, float],
        *,
        control_mode: str,
        control_period_sec: float,
        velocity: float,
        enable_low_latency: bool,
    ) -> None:
        with self._lock:
            if self._robot is None or self._gdk is None:
                raise RuntimeError("DirectGdkTransport is not connected")
            if not targets:
                return

            if control_mode == "joint_servo":
                req = self._gdk.JointServoControlReq()
                req.control_period = float(control_period_sec)
                req.joint_names = list(targets.keys())
                req.joint_positions = [float(targets[n]) for n in req.joint_names]
                req.joint_velocities = []
                ret = self._robot.joint_servo_control(req, bool(enable_low_latency))
                if ret not in (None, 0):
                    raise RuntimeError(f"joint_servo_control rejected with ret={ret}")
                return

            if control_mode == "joint_request":
                req = self._gdk.JointControlReq()
                req.life_time = max(0.05, float(control_period_sec) * 4.0)
                req.joint_names = list(targets.keys())
                req.joint_positions = [float(targets[n]) for n in req.joint_names]
                req.joint_velocities = [float(velocity)] * len(req.joint_names)
                ret = self._robot.joint_control_request(req)
                if ret not in (None, 0):
                    raise RuntimeError(f"joint_control_request rejected with ret={ret}")
                return

            if control_mode == "parts_servo":
                if all(n in targets for n in LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS):
                    arm14 = [float(targets[n]) for n in LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS]
                    ret = self._robot.move_arm_joint_servo(
                        arm14, float(control_period_sec), 2, bool(enable_low_latency)
                    )
                    if ret not in (None, 0):
                        raise RuntimeError(f"move_arm_joint_servo rejected with ret={ret}")
                if all(n in targets for n in WAIST_JOINTS):
                    waist5 = [float(targets[n]) for n in WAIST_JOINTS]
                    ret = self._robot.move_waist_joint_servo(
                        waist5, float(control_period_sec), bool(enable_low_latency)
                    )
                    if ret not in (None, 0):
                        raise RuntimeError(f"move_waist_joint_servo rejected with ret={ret}")
                if all(n in targets for n in HEAD_JOINTS):
                    head3 = [float(targets[n]) for n in HEAD_JOINTS]
                    ret = self._robot.move_head_joint_servo(
                        head3, float(control_period_sec), bool(enable_low_latency)
                    )
                    if ret not in (None, 0):
                        raise RuntimeError(f"move_head_joint_servo rejected with ret={ret}")
                for tool_group, jname in (
                    ("left_tool", "idx31_gripper_l_inner_joint1"),
                    ("right_tool", "idx71_gripper_r_inner_joint1"),
                ):
                    if jname in targets:
                        ret = self._robot.move_end_effector_joint(
                            [float(targets[jname])], [float(velocity)], tool_group
                        )
                        if ret not in (None, 0):
                            raise RuntimeError(
                                f"move_end_effector_joint({tool_group}) rejected with ret={ret}"
                            )
                return

            raise ValueError(f"Unsupported control_mode: {control_mode!r}")

    def send_chassis_velocity(self, vx: float, vy: float, wz: float) -> None:
        with self._lock:
            if self._gdk is None:
                raise RuntimeError("DirectGdkTransport is not connected")
            if self._pnc is None:
                self._pnc = self._gdk.Pnc()
                time.sleep(0.5)
            if not self._chassis_claimed:
                self._pnc.request_chassis_control(0)
                self._chassis_claimed = True
            twist = self._gdk.Twist()
            twist.linear = self._gdk.Vector3()
            twist.angular = self._gdk.Vector3()
            twist.linear.x = float(vx)
            twist.linear.y = float(vy)
            twist.linear.z = 0.0
            twist.angular.x = 0.0
            twist.angular.y = 0.0
            twist.angular.z = float(wz)
            self._pnc.move_chassis(twist)

    def stop_all(self) -> None:
        with self._lock:
            if self._pnc is not None and self._gdk is not None:
                try:
                    twist = self._gdk.Twist()
                    twist.linear = self._gdk.Vector3()
                    twist.angular = self._gdk.Vector3()
                    twist.linear.x = twist.linear.y = twist.linear.z = 0.0
                    twist.angular.x = twist.angular.y = twist.angular.z = 0.0
                    self._pnc.move_chassis(twist)
                except Exception:
                    pass
                try:
                    task = self._pnc.get_task_state()
                    if hasattr(task, "id"):
                        self._pnc.cancel_task(task.id)
                except Exception:
                    pass
                self._chassis_claimed = False
