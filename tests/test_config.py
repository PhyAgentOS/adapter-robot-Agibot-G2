# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_DEFAULT_STANDBY_POSE,
    AGIBOT_G2_JOINT_SPECS,
    AGIBOT_G2_JOINT_SPECS_BY_NAME,
    AgibotG2NodeConfig,
    load_config,
)


class ConfigAndManifestTest(unittest.TestCase):
    def test_24_active_joints_and_valid_urdf_limits(self) -> None:
        self.assertEqual(len(AGIBOT_G2_JOINT_SPECS), 24)
        self.assertEqual(len(set(AGIBOT_G2_ACTUATOR_ORDER)), 24)
        for spec in AGIBOT_G2_JOINT_SPECS:
            self.assertLess(spec.min_position, spec.max_position, spec.name)
            self.assertGreater(spec.max_velocity, 0.0, spec.name)
            self.assertGreater(spec.max_effort, 0.0, spec.name)
            self.assertIn(spec.name, AGIBOT_G2_DEFAULT_STANDBY_POSE)
            standby = AGIBOT_G2_DEFAULT_STANDBY_POSE[spec.name]
            self.assertGreaterEqual(standby, spec.min_position, spec.name)
            self.assertLessEqual(standby, spec.max_position, spec.name)

    def test_omnipicker_limits_match_urdf(self) -> None:
        for name in ("idx31_gripper_l_inner_joint1", "idx71_gripper_r_inner_joint1"):
            spec = AGIBOT_G2_JOINT_SPECS_BY_NAME[name]
            self.assertAlmostEqual(spec.min_position, -math.pi / 4.0, places=9)
            self.assertEqual(spec.max_position, 0.0)

    def test_example_configs_parse_with_safe_real_defaults(self) -> None:
        real_cfg = load_config(REPO_ROOT / "config" / "agibot_g2_real.yaml.example")
        self.assertEqual(real_cfg.backend, "bridge")
        self.assertFalse(real_cfg.output_enabled)
        self.assertFalse(real_cfg.chassis_output_enabled)
        self.assertFalse(real_cfg.enable_low_latency)
        self.assertEqual(real_cfg.joint_order, AGIBOT_G2_ACTUATOR_ORDER)

        mock_cfg = load_config(REPO_ROOT / "config" / "agibot_g2_mock.yaml.example")
        self.assertEqual(mock_cfg.backend, "mock")
        self.assertEqual(len(mock_cfg.joint_order), 24)

    def test_simulation_yaml_actuator_order_matches_driver(self) -> None:
        sim_dir = REPO_ROOT / "examples" / "03_workflows" / "simulation" / "mujoco_g2"
        for filename in ("simulator.yaml", "task_robot.yaml"):
            data = yaml.safe_load((sim_dir / filename).read_text(encoding="utf-8"))
            self.assertEqual(
                data["robots"][0]["actuator_order"],
                AGIBOT_G2_ACTUATOR_ORDER,
                filename,
            )
            self.assertEqual(
                [j["name"] for j in data["joints"]],
                AGIBOT_G2_ACTUATOR_ORDER,
                filename,
            )

    def test_invalid_configs_are_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, "Unknown configuration keys"):
            AgibotG2NodeConfig.from_dict({"unknown_flag": True})
        with self.assertRaisesRegex(ValueError, "Unsupported backend"):
            AgibotG2NodeConfig.from_dict({"backend": "invalid"})
        with self.assertRaisesRegex(ValueError, "boolean"):
            AgibotG2NodeConfig.from_dict({"output_enabled": "yes"})
        with self.assertRaisesRegex(ValueError, "bridge_port"):
            AgibotG2NodeConfig.from_dict({"bridge_port": 99999})
        with self.assertRaisesRegex(ValueError, "at least one group"):
            AgibotG2NodeConfig.from_dict({"enabled_groups": []})

    def test_subset_enabled_groups_preserves_canonical_order(self) -> None:
        cfg = AgibotG2NodeConfig.from_dict(
            {"enabled_groups": ["right_gripper", "left_arm", "left_gripper"]}
        )
        self.assertEqual(len(cfg.joint_order), 9)
        self.assertEqual(cfg.joint_order[0], "idx21_arm_l_joint1")
        self.assertEqual(cfg.joint_order[-2], "idx31_gripper_l_inner_joint1")
        self.assertEqual(cfg.joint_order[-1], "idx71_gripper_r_inner_joint1")


if __name__ == "__main__":
    unittest.main()
