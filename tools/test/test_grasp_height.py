"""Tests for the sag-compensated grasp height (I-55)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

pytest.importorskip("mujoco", reason="MuJoCo not installed")

import mujoco_bottle as mb  # noqa: E402


def _scene():
    return json.loads(
        (WS / "tools" / "fixtures" / "bottle_scene.json").read_text()
    )


def test_grasp_pose_height_override_moves_along_table_normal():
    scene = _scene()
    n = np.asarray(scene["table"]["plane_normal"], float)
    n /= np.linalg.norm(n)
    base_target, base_R = mb.grasp_pose(scene, None)
    default_target, default_R = mb.grasp_pose(
        scene, None, height=mb.GRASP_HEIGHT
    )
    raised_target, raised_R = mb.grasp_pose(scene, None, height=0.11)
    assert np.allclose(default_target, base_target)
    assert np.allclose(default_R, base_R)
    assert np.allclose(raised_R, base_R)
    # 10 mm higher above the table, i.e. along the table normal.
    delta = raised_target - base_target
    assert np.allclose(delta, n * 0.010, atol=1e-9)
    assert float(np.dot(delta, n)) == pytest.approx(0.010, abs=1e-9)
