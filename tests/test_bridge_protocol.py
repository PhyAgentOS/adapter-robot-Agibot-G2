# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import sys
import threading
import time
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.bridge_server import GdkBridgeServer
from robots_agibot_g2.transport import MockG2Transport, TcpJsonBridgeTransport


class BridgeProtocolTest(unittest.TestCase):
    def _start_server(
        self, *, allow_write: bool, allow_chassis: bool
    ) -> tuple[GdkBridgeServer, MockG2Transport, threading.Thread]:
        mock = MockG2Transport()
        mock.connect()
        server = GdkBridgeServer(
            ("127.0.0.1", 0),
            mock,
            allow_write=allow_write,
            allow_chassis=allow_chassis,
        )
        th = threading.Thread(target=server.serve_forever, daemon=True)
        th.start()
        return server, mock, th

    def test_readonly_bridge_allows_read_and_blocks_writes(self) -> None:
        server, mock, th = self._start_server(allow_write=False, allow_chassis=False)
        port = server.server_address[1]
        client = TcpJsonBridgeTransport("127.0.0.1", port, timeout_sec=2.0)
        try:
            client.connect()
            state = client.get_state()
            self.assertEqual(len(state.positions), 24)
            status = client.get_status()
            self.assertTrue(status.ok)
            self.assertEqual(status.left_end_model, "omnipicker")

            with self.assertRaisesRegex(RuntimeError, "read-only"):
                client.send_joint_positions(
                    {"idx11_head_joint1": 0.1},
                    control_mode="joint_servo",
                    control_period_sec=0.02,
                    velocity=0.2,
                    enable_low_latency=False,
                )
            with self.assertRaisesRegex(RuntimeError, "blocks chassis"):
                client.send_chassis_velocity(0.1, 0.0, 0.0)
            self.assertEqual(mock.sent_joint_commands, [])
        finally:
            client.disconnect()
            server.shutdown()
            server.server_close()
            th.join(timeout=2.0)
            mock.disconnect()

    def test_writable_bridge_executes_commands_and_deadman_stops_on_disconnect(self) -> None:
        server, mock, th = self._start_server(allow_write=True, allow_chassis=True)
        port = server.server_address[1]
        client = TcpJsonBridgeTransport("127.0.0.1", port, timeout_sec=2.0)
        try:
            client.connect()
            client.send_joint_positions(
                {"idx11_head_joint1": 0.25},
                control_mode="joint_servo",
                control_period_sec=0.02,
                velocity=0.2,
                enable_low_latency=False,
            )
            self.assertAlmostEqual(client.get_state().positions["idx11_head_joint1"], 0.25)

            # Low-latency channel must still be blocked by server policy.
            with self.assertRaisesRegex(RuntimeError, "enable_low_latency"):
                client.send_joint_positions(
                    {"idx11_head_joint1": 0.30},
                    control_mode="joint_servo",
                    control_period_sec=0.02,
                    velocity=0.2,
                    enable_low_latency=True,
                )

            client.send_chassis_velocity(0.2, -0.1, 0.05)
            self.assertEqual(mock.sent_chassis_commands[-1], (0.2, -0.1, 0.05))

            # Server-side safety_profile="safe" must block out-of-range soft limit & coupled violations
            with self.assertRaisesRegex(RuntimeError, "outside safe range"):
                client.send_joint_positions(
                    {"idx05_body_joint5": 2.5},
                    control_mode="joint_servo",
                    control_period_sec=0.02,
                    velocity=0.2,
                    enable_low_latency=False,
                )
            with self.assertRaisesRegex(RuntimeError, "coupled constraint"):
                client.send_joint_positions(
                    {
                        "idx01_body_joint1": -0.20,
                        "idx02_body_joint2": 1.80,
                        "idx03_body_joint3": -0.20,
                    },
                    control_mode="joint_servo",
                    control_period_sec=0.02,
                    velocity=0.2,
                    enable_low_latency=False,
                )

            stops_before = mock.stop_calls
            client.disconnect()
            time.sleep(0.05)
            self.assertGreater(mock.stop_calls, stops_before)
        finally:
            server.shutdown()
            server.server_close()
            th.join(timeout=2.0)
            mock.disconnect()


if __name__ == "__main__":
    unittest.main()
