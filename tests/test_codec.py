# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.codec import (
    OMNIPICKER_CLOSED_RAD,
    OMNIPICKER_OPEN_RAD,
    normalized_open_to_omnipicker_rad,
    omnipicker_rad_to_normalized_open,
    validate_finite,
    validate_omnipicker_rad,
)


class CodecTest(unittest.TestCase):
    def test_omnipicker_rad_bounds(self) -> None:
        self.assertEqual(validate_omnipicker_rad(0.0), 0.0)
        self.assertAlmostEqual(
            validate_omnipicker_rad(OMNIPICKER_OPEN_RAD), OMNIPICKER_OPEN_RAD
        )
        with self.assertRaises(ValueError):
            validate_omnipicker_rad(0.1)
        with self.assertRaises(ValueError):
            validate_omnipicker_rad(-1.0)
        with self.assertRaises(ValueError):
            validate_omnipicker_rad(math.nan)

    def test_normalized_roundtrip(self) -> None:
        self.assertEqual(normalized_open_to_omnipicker_rad(0.0), OMNIPICKER_CLOSED_RAD)
        self.assertAlmostEqual(
            normalized_open_to_omnipicker_rad(1.0), OMNIPICKER_OPEN_RAD
        )
        self.assertAlmostEqual(
            omnipicker_rad_to_normalized_open(OMNIPICKER_OPEN_RAD / 2.0), 0.5
        )
        with self.assertRaises(ValueError):
            normalized_open_to_omnipicker_rad(-0.01)
        with self.assertRaises(ValueError):
            normalized_open_to_omnipicker_rad(1.01)

    def test_validate_finite_rejects_bool_and_non_finite(self) -> None:
        with self.assertRaises(TypeError):
            validate_finite("j", True)
        with self.assertRaises(ValueError):
            validate_finite("j", math.inf)


if __name__ == "__main__":
    unittest.main()
