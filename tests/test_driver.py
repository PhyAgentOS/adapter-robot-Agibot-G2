# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "tests"))

from _forge_test_shim import ensure_forge_available

ensure_forge_available()

from forge_msgs import JointCommand, LocomotionCommand

from robots_agibot_g2.codec import OMNIPICKER_OPEN_RAD
from robots_agibot_g2.config import AGIBOT_G2_ACTUATOR_ORDER, AgibotG2NodeConfig
from robots_agibot_g2.driver import AgibotG2Driver
from robots_agibot_g2.transport import MockG2Transport


class AgibotG2DriverTest(unittest.TestCase):
    def _make_driver(self, **overrides: object) -> tuple[AgibotG2Driver, MockG2Transport]:
        base = {
            "backend": "mock",
            "output_enabled": True,
            "chassis_output_enabled": True,
            "max_step_rad": 0.05,
            "step_guard_mode": "clamp",
            "require_safety_gate": True,
        }
        base.update(overrides)
        cfg = AgibotG2NodeConfig.from_dict(base)
        mock = MockG2Transport()
        driver = AgibotG2Driver(config=cfg, transport=mock, auto_connect=True)
        return driver, mock

    def test_default_output_disabled_ignores_commands(self) -> None:
        driver, mock = self._make_driver(output_enabled=False, chassis_output_enabled=False)
        driver.set_command(JointCommand(name=["idx11_head_joint1"], position=[0.02]))
        driver.set_locomotion_command(LocomotionCommand(vx=0.2, vy=0.0, wz=0.0))

        self.assertEqual(mock.sent_joint_commands, [])
        self.assertEqual(mock.sent_chassis_commands, [])
        driver.disconnect()

    def test_get_state_matches_exact_24_joint_order(self) -> None:
        driver, _ = self._make_driver()
        state = driver.get_state()
        self.assertEqual(state.name, AGIBOT_G2_ACTUATOR_ORDER)
        self.assertEqual(len(state.position), 24)
        self.assertEqual(len(state.velocity), 24)
        self.assertEqual(len(state.effort), 24)
        driver.disconnect()

    def test_sparse_update_preserves_omitted_joints_and_clamps_step(self) -> None:
        driver, mock = self._make_driver(max_step_rad=0.05, step_guard_mode="clamp")
        initial = dict(zip(driver.get_state().name, driver.get_state().position, strict=True))

        driver.set_command(JointCommand(name=["idx11_head_joint1"], position=[0.50]))
        sent = mock.sent_joint_commands[-1]["targets"]
        self.assertAlmostEqual(sent["idx11_head_joint1"], initial["idx11_head_joint1"] + 0.05)
        self.assertAlmostEqual(sent["idx21_arm_l_joint1"], initial["idx21_arm_l_joint1"])
        driver.disconnect()

    def test_step_guard_reject_mode_is_atomic(self) -> None:
        driver, mock = self._make_driver(max_step_rad=0.05, step_guard_mode="reject")
        with self.assertRaisesRegex(ValueError, "max_step_rad"):
            driver.set_command(JointCommand(name=["idx11_head_joint1"], position=[0.50]))
        self.assertEqual(mock.sent_joint_commands, [])
        driver.disconnect()

    def test_omnipicker_opens_in_single_command_and_clips_out_of_range(self) -> None:
        driver, mock = self._make_driver(max_step_rad=0.05, step_guard_mode="reject")
        with patch("robots_agibot_g2.driver.logger.warning") as warn:
            driver.set_command(
                JointCommand(
                    name=["idx31_gripper_l_inner_joint1", "idx71_gripper_r_inner_joint1"],
                    position=[OMNIPICKER_OPEN_RAD, -2.0],
                )
            )
        sent = mock.sent_joint_commands[-1]["targets"]
        self.assertAlmostEqual(sent["idx31_gripper_l_inner_joint1"], OMNIPICKER_OPEN_RAD)
        self.assertAlmostEqual(sent["idx71_gripper_r_inner_joint1"], OMNIPICKER_OPEN_RAD)
        warn.assert_called_once()
        driver.disconnect()

    def test_non_finite_command_rejected_atomically(self) -> None:
        driver, mock = self._make_driver()
        for bad in (math.nan, math.inf, -math.inf):
            with self.assertRaisesRegex(ValueError, "must be finite"):
                driver.set_command(
                    JointCommand(
                        name=["idx11_head_joint1", "idx12_head_joint2"],
                        position=[0.01, bad],
                    )
                )
        self.assertEqual(mock.sent_joint_commands, [])
        driver.disconnect()

    def test_safety_gate_blocks_write_and_stops_robot(self) -> None:
        driver, mock = self._make_driver(require_safety_gate=True)
        mock.set_health_issues(["left_arm_estop=True"])
        with self.assertRaisesRegex(RuntimeError, "safety gate"):
            driver.set_command(JointCommand(name=["idx11_head_joint1"], position=[0.01]))
        self.assertEqual(mock.sent_joint_commands, [])
        self.assertGreaterEqual(mock.stop_calls, 1)
        driver.disconnect()

    def test_emergency_stop_latches_until_reconnect(self) -> None:
        driver, mock = self._make_driver()
        driver.emergency_stop()
        self.assertTrue(driver.estopped)
        with self.assertRaisesRegex(RuntimeError, "emergency_stop"):
            driver.set_command(JointCommand(name=["idx11_head_joint1"], position=[0.01]))
        self.assertEqual(mock.sent_joint_commands, [])
        driver.disconnect()

    def test_locomotion_command_clips_velocity_limits(self) -> None:
        driver, mock = self._make_driver(
            max_linear_x=0.3, max_linear_y=0.2, max_angular_z=0.5
        )
        driver.set_locomotion_command(
            LocomotionCommand(vx=1.0, vy=-0.8, wz=2.0)
        )
        self.assertEqual(mock.sent_chassis_commands[-1], (0.3, -0.2, 0.5))
        driver.disconnect()


if __name__ == "__main__":
    unittest.main()
