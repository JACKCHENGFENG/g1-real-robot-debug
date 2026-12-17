from __future__ import annotations

import importlib.util
from pathlib import Path

from g1_agent.world.joints import BODY_JOINT_NAMES

WORKSPACE = Path(__file__).resolve().parents[3]


def test_body_joint_order_matches_save_pose():
    path = WORKSPACE / "tools" / "save_pose.py"
    spec = importlib.util.spec_from_file_location("g1_save_pose_under_test", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.ORDER == BODY_JOINT_NAMES
