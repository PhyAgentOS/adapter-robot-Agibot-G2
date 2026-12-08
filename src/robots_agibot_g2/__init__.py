# SPDX-License-Identifier: Apache-2.0

"""Agibot G2 (G2_t2v2_crsB + OmniPicker) Forge 2.x robot adapter."""

from __future__ import annotations

__all__ = [
    "AGIBOT_G2_ACTUATOR_ORDER",
    "AGIBOT_G2_JOINT_SPECS",
    "AgibotG2NodeConfig",
    "load_config",
]

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_JOINT_SPECS,
    AgibotG2NodeConfig,
    load_config,
)
