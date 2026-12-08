# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "tests"))

from _forge_test_shim import ensure_forge_available

ensure_forge_available()

try:
    from typer.testing import CliRunner

    from robots_agibot_g2.main import app

    _HAS_TYPER = True
except ImportError:
    _HAS_TYPER = False


@unittest.skipUnless(_HAS_TYPER, "typer is not installed in this Python environment")
class CliTest(unittest.TestCase):
    def test_version_exits_without_running_node(self) -> None:
        with patch("robots_agibot_g2.main._run_node") as run_node:
            result = CliRunner().invoke(app, ["--version"])
        self.assertEqual(result.exit_code, 0)
        self.assertIn("robots-agibot-g2", result.output)
        run_node.assert_not_called()

    def test_check_config_outputs_24_joints(self) -> None:
        cfg_path = str(REPO_ROOT / "config" / "agibot_g2_real.yaml.example")
        result = CliRunner().invoke(app, ["check-config", "--config", cfg_path])
        self.assertEqual(result.exit_code, 0, result.output)
        payload = json.loads(result.output)
        self.assertEqual(payload["joint_count"], 24)
        self.assertFalse(payload["output_enabled"])
        self.assertEqual(payload["safety_profile"], "safe")
        self.assertTrue(payload["enforce_coupled_bounds"])
        self.assertAlmostEqual(payload["max_torso_pitch_rad"], 0.30)


if __name__ == "__main__":
    unittest.main()
