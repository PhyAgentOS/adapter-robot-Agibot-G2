# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np
import yaml

try:
    import mujoco
except ImportError:  # pragma: no cover - optional in pure-Python CI
    mujoco = None  # type: ignore[assignment]

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_DEFAULT_STANDBY_POSE,
    AGIBOT_G2_JOINT_SPECS_BY_NAME,
)

MJCF_DIR = REPO_ROOT / "assets" / "mjcf" / "g2_mujoco"
SCENE_XML = MJCF_DIR / "scene.xml"
ROBOT_XML = MJCF_DIR / "G2.xml"
SIMULATOR_YAML = (
    REPO_ROOT / "examples" / "03_workflows" / "simulation" / "mujoco_g2" / "simulator.yaml"
)

OMNIPICKER_MIMICS = (
    ("idx32_gripper_l_inner_joint3", "idx31_gripper_l_inner_joint1", 0.1),
    ("idx33_gripper_l_inner_joint4", "idx31_gripper_l_inner_joint1", 0.25),
    ("idx39_gripper_l_inner_joint0", "idx31_gripper_l_inner_joint1", -0.7),
    ("idx41_gripper_l_outer_joint1", "idx31_gripper_l_inner_joint1", -1.0),
    ("idx42_gripper_l_outer_joint3", "idx31_gripper_l_inner_joint1", 0.1),
    ("idx43_gripper_l_outer_joint4", "idx31_gripper_l_inner_joint1", -0.25),
    ("idx49_gripper_l_outer_joint0", "idx31_gripper_l_inner_joint1", 0.7),
    ("idx72_gripper_r_inner_joint3", "idx71_gripper_r_inner_joint1", 0.1),
    ("idx73_gripper_r_inner_joint4", "idx71_gripper_r_inner_joint1", 0.25),
    ("idx79_gripper_r_inner_joint0", "idx71_gripper_r_inner_joint1", -0.7),
    ("idx81_gripper_r_outer_joint1", "idx71_gripper_r_inner_joint1", -1.0),
    ("idx82_gripper_r_outer_joint3", "idx71_gripper_r_inner_joint1", 0.1),
    ("idx83_gripper_r_outer_joint4", "idx71_gripper_r_inner_joint1", -0.25),
    ("idx89_gripper_r_outer_joint0", "idx71_gripper_r_inner_joint1", 0.7),
)


@unittest.skipIf(mujoco is None, "mujoco is not installed in this environment")
class MjcfAssetsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        assert mujoco is not None
        cls.robot_model = mujoco.MjModel.from_xml_path(str(ROBOT_XML))
        cls.scene_model = mujoco.MjModel.from_xml_path(str(SCENE_XML))

    def test_robot_and_scene_xml_compile_with_24_actuators(self) -> None:
        self.assertEqual(self.robot_model.nu, 24)
        self.assertEqual(self.scene_model.nu, 24)
        self.assertEqual(self.scene_model.neq, 14)

        act_names = [
            mujoco.mj_id2name(self.scene_model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
            for i in range(self.scene_model.nu)
        ]
        self.assertEqual(act_names, [f"item_1/{n}" for n in AGIBOT_G2_ACTUATOR_ORDER])

        for i, jname in enumerate(AGIBOT_G2_ACTUATOR_ORDER):
            spec = AGIBOT_G2_JOINT_SPECS_BY_NAME[jname]
            lo, hi = self.scene_model.actuator_ctrlrange[i]
            self.assertAlmostEqual(float(lo), spec.min_position, places=4, msg=jname)
            self.assertAlmostEqual(float(hi), spec.max_position, places=4, msg=jname)

    def test_scene_cameras_match_simulator_yaml(self) -> None:
        sim_cfg = yaml.safe_load(SIMULATOR_YAML.read_text(encoding="utf-8"))
        resolved_model = (SIMULATOR_YAML.parent / sim_cfg["model_path"]).resolve()
        self.assertEqual(resolved_model, SCENE_XML.resolve())

        cam_names = {
            mujoco.mj_id2name(self.scene_model, mujoco.mjtObj.mjOBJ_CAMERA, i)
            for i in range(self.scene_model.ncam)
        }
        for required_cam in sim_cfg["image_forward"]:
            self.assertIn(required_cam, cam_names)
        for external_cam in ("front", "angle", "side", "top"):
            self.assertIn(external_cam, cam_names)

    def test_standby_pose_stability_and_omnipicker_mimics(self) -> None:
        assert mujoco is not None
        data = mujoco.MjData(self.scene_model)
        for i, jname in enumerate(AGIBOT_G2_ACTUATOR_ORDER):
            val = float(AGIBOT_G2_DEFAULT_STANDBY_POSE[jname])
            if jname in ("idx31_gripper_l_inner_joint1", "idx71_gripper_r_inner_joint1"):
                val = -0.60
            data.ctrl[i] = val
            jid = mujoco.mj_name2id(
                self.scene_model, mujoco.mjtObj.mjOBJ_JOINT, f"item_1/{jname}"
            )
            data.qpos[self.scene_model.jnt_qposadr[jid]] = val

        mujoco.mj_forward(self.scene_model, data)
        for _ in range(300):
            mujoco.mj_step(self.scene_model, data)

        self.assertTrue(np.all(np.isfinite(data.qpos)))
        self.assertTrue(np.all(np.isfinite(data.qvel)))
        self.assertLess(float(np.max(np.abs(data.qvel))), 1.0)

        for slave, master, mult in OMNIPICKER_MIMICS:
            m_jid = mujoco.mj_name2id(
                self.scene_model, mujoco.mjtObj.mjOBJ_JOINT, f"item_1/{master}"
            )
            s_jid = mujoco.mj_name2id(
                self.scene_model, mujoco.mjtObj.mjOBJ_JOINT, f"item_1/{slave}"
            )
            q_m = float(data.qpos[self.scene_model.jnt_qposadr[m_jid]])
            q_s = float(data.qpos[self.scene_model.jnt_qposadr[s_jid]])
            self.assertAlmostEqual(q_s, mult * q_m, delta=0.02, msg=slave)

        self.assertEqual(data.ncon, 0, "Standby pose should have zero spurious collisions")

    def test_convex_collision_detects_floor_and_torso_self_collision(self) -> None:
        assert mujoco is not None
        data = mujoco.MjData(self.scene_model)

        def _set_and_forward(overrides: dict[str, float]) -> int:
            mujoco.mj_resetData(self.scene_model, data)
            pose = dict(AGIBOT_G2_DEFAULT_STANDBY_POSE)
            pose.update(overrides)
            for jname, val in pose.items():
                jid = mujoco.mj_name2id(
                    self.scene_model, mujoco.mjtObj.mjOBJ_JOINT, f"item_1/{jname}"
                )
                data.qpos[self.scene_model.jnt_qposadr[jid]] = val
            mujoco.mj_forward(self.scene_model, data)
            return int(data.ncon)

        # Clean standby has zero contacts
        self.assertEqual(_set_and_forward({}), 0)
        # Dangerous uncoupled waist fold hits floor/chassis
        self.assertGreater(_set_and_forward({"idx02_body_joint2": 2.653}), 0)
        # Dangerous inward left shoulder hits torso
        self.assertGreater(_set_and_forward({"idx22_arm_l_joint2": -2.05}), 0)


if __name__ == "__main__":
    unittest.main()
