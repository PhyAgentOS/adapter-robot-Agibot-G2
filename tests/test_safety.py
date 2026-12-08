# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "tests"))

from _forge_test_shim import ensure_forge_available

ensure_forge_available()

from forge_msgs import JointCommand

from robots_agibot_g2.config import (
    AGIBOT_G2_DEFAULT_STANDBY_POSE,
    AGIBOT_G2_JOINT_SPECS_BY_NAME,
    AgibotG2NodeConfig,
    resolve_joint_specs,
)
from robots_agibot_g2.driver import AgibotG2Driver
from robots_agibot_g2.safety import (
    AGIBOT_G2_COUPLED_BOUNDS,
    AGIBOT_G2_SAFE_SOFT_LIMITS,
    DEFAULT_MAX_TORSO_PITCH_RAD,
    check_coupled_constraints,
    compute_waist_squat_angles,
    project_coupled_constraints,
)
from robots_agibot_g2.transport import MockG2Transport


class SafetyEnvelopeTest(unittest.TestCase):
    def test_safe_soft_limits_are_strictly_within_urdf_and_contain_standby(self) -> None:
        self.assertEqual(len(AGIBOT_G2_COUPLED_BOUNDS), 18)
        for jname, (lo, hi) in AGIBOT_G2_SAFE_SOFT_LIMITS.items():
            hw = AGIBOT_G2_JOINT_SPECS_BY_NAME[jname]
            self.assertLess(lo, hi, jname)
            self.assertGreaterEqual(lo, hw.min_position - 1e-9, jname)
            self.assertLessEqual(hi, hw.max_position + 1e-9, jname)
            st = AGIBOT_G2_DEFAULT_STANDBY_POSE[jname]
            self.assertGreaterEqual(st, lo, jname)
            self.assertLessEqual(st, hi, jname)

        self.assertEqual(
            check_coupled_constraints(
                AGIBOT_G2_DEFAULT_STANDBY_POSE,
                enforce_coupled_bounds=True,
                max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
            ),
            [],
        )

    def test_coupled_waist_squat_generator_satisfies_all_constraints(self) -> None:
        for ratio in (0.0, 0.25, 0.5, 0.75, 1.0):
            for pitch in (-0.25, 0.0, 0.25):
                q1, q2, q3 = compute_waist_squat_angles(ratio, pitch)
                pose = dict(AGIBOT_G2_DEFAULT_STANDBY_POSE)
                pose["idx01_body_joint1"] = q1
                pose["idx02_body_joint2"] = q2
                pose["idx03_body_joint3"] = q3
                self.assertAlmostEqual(q1 + q2 + q3, pitch, places=6)
                self.assertEqual(
                    check_coupled_constraints(
                        pose,
                        enforce_coupled_bounds=True,
                        max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
                    ),
                    [],
                )

    def test_soft_limits_override_cannot_exceed_urdf_hardware_limits(self) -> None:
        with self.assertRaisesRegex(ValueError, "exceeds URDF hardware limits"):
            AgibotG2NodeConfig.from_dict(
                {"soft_limits": {"idx11_head_joint1": [-2.5, 2.5]}}
            )

        cfg = AgibotG2NodeConfig.from_dict(
            {"soft_limits": {"idx11_head_joint1": [-0.5, 0.5]}}
        )
        specs = {s.name: s for s in cfg.joint_specs}
        self.assertEqual(specs["idx11_head_joint1"].min_position, -0.5)
        self.assertEqual(specs["idx11_head_joint1"].max_position, 0.5)

    def test_driver_rejects_dangerous_waist_pitch_in_reject_mode(self) -> None:
        cfg = AgibotG2NodeConfig.from_dict(
            {
                "backend": "mock",
                "output_enabled": True,
                "safety_profile": "safe",
                "step_guard_mode": "reject",
                "max_step_rad": 2.0,
            }
        )
        mock = MockG2Transport()
        driver = AgibotG2Driver(config=cfg, transport=mock, auto_connect=True)

        # Commanding idx02 alone down from 1.57 to 0.50 tilts torso by -1.07 rad (> 0.30)
        with self.assertRaisesRegex(ValueError, "coupled safety constraints"):
            driver.set_command(JointCommand(name=["idx02_body_joint2"], position=[0.50]))
        self.assertEqual(mock.sent_joint_commands, [])
        driver.disconnect()

    def test_driver_projects_waist_and_wrist_violations_in_clamp_mode(self) -> None:
        cfg = AgibotG2NodeConfig.from_dict(
            {
                "backend": "mock",
                "output_enabled": True,
                "safety_profile": "safe",
                "step_guard_mode": "clamp",
                "max_step_rad": 2.0,
            }
        )
        mock = MockG2Transport()
        driver = AgibotG2Driver(config=cfg, transport=mock, auto_connect=True)

        # Extreme wrist combination violating ROKAE crsB coupled diamond + dangerous waist fold
        driver.set_command(
            JointCommand(
                name=[
                    "idx02_body_joint2",
                    "idx26_arm_l_joint6",
                    "idx27_arm_l_joint7",
                ],
                position=[1.85, 0.95, 1.45],
            )
        )
        sent = mock.sent_joint_commands[-1]["targets"]
        self.assertEqual(
            check_coupled_constraints(
                sent,
                enforce_coupled_bounds=True,
                max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
            ),
            [],
        )
        driver.disconnect()

    def test_proportional_step_guard_preserves_waist_coupling_across_ticks(self) -> None:
        cfg = AgibotG2NodeConfig.from_dict(
            {
                "backend": "mock",
                "output_enabled": True,
                "safety_profile": "safe",
                "step_guard_mode": "clamp",
                "max_step_rad": 0.05,
            }
        )
        mock = MockG2Transport()
        driver = AgibotG2Driver(config=cfg, transport=mock, auto_connect=True)

        q1, q2, q3 = compute_waist_squat_angles(0.0, 0.0)
        for _ in range(30):
            driver.set_command(
                JointCommand(
                    name=["idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3"],
                    position=[q1, q2, q3],
                )
            )
            sent = mock.sent_joint_commands[-1]["targets"]
            pitch = (
                sent["idx01_body_joint1"]
                + sent["idx02_body_joint2"]
                + sent["idx03_body_joint3"]
            )
            self.assertLessEqual(abs(pitch), 0.01)
        driver.disconnect()

    def test_project_coupled_constraints_recovers_feasible_point(self) -> None:
        specs = resolve_joint_specs(safety_profile="safe")
        bounds = {s.name: (s.min_position, s.max_position) for s in specs}
        bad = dict(AGIBOT_G2_DEFAULT_STANDBY_POSE)
        bad["idx02_body_joint2"] = 1.85
        bad["idx03_body_joint3"] = -0.10
        bad["idx66_arm_r_joint6"] = 0.95
        bad["idx67_arm_r_joint7"] = 1.45

        proj, adjusted = project_coupled_constraints(bad, bounds)
        self.assertTrue(len(adjusted) >= 2)
        self.assertEqual(check_coupled_constraints(proj), [])


if __name__ == "__main__":
    unittest.main()
