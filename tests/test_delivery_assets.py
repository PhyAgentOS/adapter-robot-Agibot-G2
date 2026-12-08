# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import importlib.util
import json
import struct
import sys
import types
import unittest
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "tests"))

from _forge_test_shim import ensure_forge_available

ensure_forge_available()

from robots_agibot_g2.config import AGIBOT_G2_ACTUATOR_ORDER, resolve_joint_specs
from robots_agibot_g2.safety import DEFAULT_MAX_TORSO_PITCH_RAD, check_coupled_constraints

GLB_PATH = REPO_ROOT / "assets" / "glb" / "g2.glb"


class DeliveryAssetsAndWorkflowsTest(unittest.TestCase):
    def test_glb_is_valid_gltf2_binary_with_yup_ground_alignment(self) -> None:
        self.assertTrue(GLB_PATH.is_file(), f"Missing {GLB_PATH}")
        raw = GLB_PATH.read_bytes()
        magic, version, declared_len = struct.unpack("<4sII", raw[:12])
        self.assertEqual(magic, b"glTF")
        self.assertEqual(version, 2)
        self.assertEqual(declared_len, len(raw))

        json_len, json_type = struct.unpack("<I4s", raw[12:20])
        self.assertEqual(json_type, b"JSON")
        doc = json.loads(raw[20 : 20 + json_len].decode("utf-8"))

        bin_off = 20 + json_len
        bin_len, bin_type = struct.unpack("<I4s", raw[bin_off : bin_off + 8])
        self.assertEqual(bin_type, b"BIN\x00")
        self.assertEqual(bin_off + 8 + bin_len, len(raw))

        self.assertEqual(doc["asset"]["version"], "2.0")
        self.assertGreaterEqual(len(doc["meshes"]), 50)
        self.assertEqual(len(doc["materials"]), 5)

        pos_accs = [a for a in doc["accessors"] if a.get("type") == "VEC3" and "min" in a]
        self.assertEqual(len(pos_accs), len(doc["meshes"]))
        y_min = min(a["min"][1] for a in pos_accs)
        y_max = max(a["max"][1] for a in pos_accs)
        self.assertAlmostEqual(y_min, 0.0, delta=0.01)
        self.assertGreater(y_max, 1.4)

    def test_all_dora_test_and_workflow_yamls_are_valid(self) -> None:
        required_dataflows = [
            REPO_ROOT / "examples" / "02_dora_tests" / "dataflow_mock_state.yaml",
            REPO_ROOT / "examples" / "02_dora_tests" / "dataflow_real_readonly.yaml",
            REPO_ROOT / "examples" / "02_dora_tests" / "dataflow_action_subscriber.yaml",
            REPO_ROOT / "examples" / "02_dora_tests" / "dataflow_end_effector.yaml",
            REPO_ROOT / "examples" / "02_dora_tests" / "dataflow_camera_topic.yaml",
            REPO_ROOT / "examples" / "03_workflows" / "simulation" / "mujoco_g2" / "dataflow.yaml",
            REPO_ROOT / "examples" / "03_workflows" / "real_basic_motion" / "dataflow.yaml",
            REPO_ROOT / "examples" / "03_workflows" / "homomorphic_control" / "dataflow_sim.yaml",
            REPO_ROOT / "examples" / "03_workflows" / "homomorphic_control" / "dataflow_real.yaml",
            REPO_ROOT / "examples" / "03_workflows" / "vr_teleoperation" / "dataflow_sim.yaml",
            REPO_ROOT / "examples" / "03_workflows" / "vr_teleoperation" / "dataflow_real.yaml",
        ]
        for df in required_dataflows:
            self.assertTrue(df.is_file(), f"Missing dataflow: {df}")
            parsed = yaml.safe_load(df.read_text(encoding="utf-8"))
            self.assertIn("nodes", parsed, str(df))
            self.assertGreaterEqual(len(parsed["nodes"]), 2, str(df))
            for node in parsed["nodes"]:
                path_str = str(node["path"])
                if not path_str.startswith("${"):
                    resolved = (df.parent / path_str).resolve()
                    self.assertTrue(resolved.is_file(), f"{df}: missing local node {resolved}")

    def test_stream_viewer_matches_24_joints_and_cameras(self) -> None:
        sim_dir = REPO_ROOT / "examples" / "03_workflows" / "simulation" / "mujoco_g2"
        sv = yaml.safe_load((sim_dir / "stream_viewer.yaml").read_text(encoding="utf-8"))
        sim = yaml.safe_load((sim_dir / "simulator.yaml").read_text(encoding="utf-8"))
        self.assertEqual(sv["joint_order"], AGIBOT_G2_ACTUATOR_ORDER)
        expected_imgs = [v["output"] for v in sim["image_forward"].values()]
        self.assertEqual(sv["image_input_ids"], expected_imgs)

    def test_mujoco_dora_sweep_source_stays_within_safe_envelope(self) -> None:
        # Shim `dora` so we can import pure command generator without dora-rs installed
        if "dora" not in sys.modules:
            dora_mod = types.ModuleType("dora")
            dora_mod.Node = object  # type: ignore[attr-defined]
            sys.modules["dora"] = dora_mod

        src_path = (
            REPO_ROOT
            / "examples"
            / "03_workflows"
            / "simulation"
            / "mujoco_g2"
            / "test_action_source.py"
        )
        spec = importlib.util.spec_from_file_location("g2_test_action_source", src_path)
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        safe_specs = {s.name: s for s in resolve_joint_specs(safety_profile="safe")}
        for t in (0.0, 0.75, 1.5, 2.25, 4.0, 10.5, 25.0, 42.0, 60.0):
            cmd = mod.build_safe_sweep_command(t, stage_seconds=3.0)
            self.assertEqual(cmd.name, AGIBOT_G2_ACTUATOR_ORDER)
            pose = dict(zip(cmd.name, cmd.position, strict=True))
            for jname, val in pose.items():
                s = safe_specs[jname]
                self.assertGreaterEqual(val, s.min_position - 1e-4, jname)
                self.assertLessEqual(val, s.max_position + 1e-4, jname)
            self.assertEqual(
                check_coupled_constraints(
                    pose,
                    enforce_coupled_bounds=True,
                    max_torso_pitch_rad=DEFAULT_MAX_TORSO_PITCH_RAD,
                ),
                [],
            )


if __name__ == "__main__":
    unittest.main()
