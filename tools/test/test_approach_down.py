"""I-65: palm approach tilt override changes orientation, not the target."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

pytest.importorskip("mujoco", reason="MuJoCo not installed")

import ik  # noqa: E402
import mujoco_bottle as mb  # noqa: E402


def _scene():
    return {
        "table": {"plane_normal": [0.0, 0.0, 1.0], "plane_offset": -0.05},
        "bottle": {"axis_base_xy": [0.43, 0.0]},
    }


def test_grasp_pose_tilt_override_keeps_the_target_and_sets_the_palm_angle():
    scene = _scene()
    base = np.array([0.43, 0.0, -0.05])
    t30, R30 = mb.grasp_pose(scene, base, height=0.10, approach_down_deg=30.0)
    t15, R15 = mb.grasp_pose(scene, base, height=0.10, approach_down_deg=15.0)
    # TARGET_DY is along the pinch axis (+y), so the tilt only rotates the hand.
    assert t30.tolist() == pytest.approx(t15.tolist())
    assert math.degrees(math.asin(-float(R30[2, 2]))) == pytest.approx(30.0)
    assert math.degrees(math.asin(-float(R15[2, 2]))) == pytest.approx(15.0)
    # The pinch axis stays +Y (no 180-degree flip) for both angles.
    assert R30[:, 1].tolist() == pytest.approx([0.0, 1.0, 0.0])
    assert R15[:, 1].tolist() == pytest.approx([0.0, 1.0, 0.0])
    # The rotation stays orthonormal and right-handed.
    for R in (R30, R15):
        assert R.T @ R == pytest.approx(np.eye(3), abs=1e-9)
        assert np.linalg.det(R) == pytest.approx(1.0)


def test_grasp_pose_rejects_an_out_of_range_tilt():
    """I-65/I-66: 0..30 deg is the single shared range (planner/session/geom)."""
    scene = _scene()
    base = np.array([0.43, 0.0, -0.05])
    for bad in (-1.0, 31.0, float("nan")):
        with pytest.raises(ValueError, match="approach down"):
            mb.grasp_pose(scene, base, approach_down_deg=bad)


def test_upright_palm_keeps_the_finger_spread_axis_parallel_to_the_bottle():
    """I-66: down=0 makes the index/middle stack vertical like the bottle."""
    scene = _scene()
    target, R = mb.grasp_pose(scene, None, height=0.09, approach_down_deg=0.0)
    # Finger-spread axis (+x of the grasp frame) is antiparallel to +Z, the
    # bottle axis; the palm approach axis (+z) is horizontal.
    assert R[:, 0].tolist() == pytest.approx([0.0, 0.0, -1.0], abs=1e-9)
    assert R[:, 2].tolist() == pytest.approx([1.0, 0.0, 0.0], abs=1e-9)
    assert R[:, 1].tolist() == pytest.approx([0.0, 1.0, 0.0], abs=1e-9)
    # 9 cm above the table plane at the bottle axis.
    assert target.tolist() == pytest.approx([0.43, -0.045, 0.04], abs=1e-9)
