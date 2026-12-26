"""Regression tests for the offline 2D-bbox -> 3D-centroid baseline.

Locks the numerical findings from comparing ``kahramanmk/unitree_g1_dex3_stack``'s
``project_to_3d_node.cpp`` against this workspace's real D435i intrinsics and
the frozen 2026-12-24 bottle scene.  Pure numpy; no ROS, no DDS, no robot.
"""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import project_to_3d_baseline as ptb  # noqa: E402


@pytest.fixture(scope="module")
def scene():
    return ptb.synthetic_bottle_scene()


@pytest.fixture(scope="module")
def cases():
    return ptb.run_cases()


def test_optical_to_body_matches_node_cpp():
    assert np.allclose(ptb.optical_to_body([1.0, 2.0, 3.0]), [3.0, -1.0, -2.0])
    assert np.allclose(ptb.optical_to_body([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]),
                       [[3.0, -1.0, -2.0], [6.0, -4.0, -5.0]])


def test_intrinsics_read_from_camera_yaml():
    assert ptb.load_intrinsics() == pytest.approx(ptb.DEFAULT_INTRINSICS)


def test_camera_pose_and_view_direction(scene):
    # D435i optical origin above the pelvis, pitched ~47.6 deg down and forward
    cam_pos = scene["T_pelvis_opt"][:3, 3]
    view = scene["T_pelvis_opt"][:3, 2]
    assert np.allclose(cam_pos, [0.0576, 0.0176, 0.4299], atol=1e-3)
    assert view[0] > 0.6 and view[2] < -0.7
    assert math.isclose(np.linalg.norm(view), 1.0, abs_tol=1e-9)


def test_bottle_bbox_and_depth_coverage(scene):
    xmin, ymin, xmax, ymax = scene["bbox"]
    assert 250 < xmin < 320 and 350 < xmax < 400
    assert 130 < ymin < 210 and 300 < ymax < 390
    assert scene["coverage"] > ptb.COVERAGE_GATE  # node would not skip this detection


def test_ideal_depth_xy_accurate_but_z_is_surface_centroid(cases):
    row = cases["ideal"][0]
    assert row["xy_err_mm"] < 2.0
    # Centroid of visible depth != bottle axis midpoint (z biased low by ~14 mm)
    assert 10.0 < row["d3_err_mm"] < 20.0


def test_systematic_depth_bias_exceeds_i29_gate(cases):
    # Transparent-PET systematic bias (I-30/I-31) + 25% dropouts: worst cases
    # breach the I-29 live bottle-centre gate (<=20 mm).
    errs = {r["tag"]: r["xy_err_mm"] for r in cases["bias_dropout"]}
    assert errs["bias=+40mm + 25% dropouts"] > 25.0
    assert errs["bias=+30mm + 25% dropouts"] > 20.0
    assert errs["bias=-30mm + 25% dropouts"] > 15.0


def test_random_noise_is_harmless_in_xy(cases):
    for row in cases["noise"]:
        assert row["xy_err_mm"] < 3.0


def test_table_background_leak_degrades_centroid(cases):
    errs = [r["xy_err_mm"] for r in cases["table_leak"]]
    assert errs[0] > 50.0  # only 10% table pixels in empty bbox
    assert errs == sorted(errs)  # monotonically worse with more leakage


def test_coverage_gate_drops_sparse_depth(scene):
    # Halving the visible bottle pixels drops coverage below the node's 0.10 gate.
    depth, mask = scene["depth"], scene["mask"]
    xmin, ymin, xmax, ymax = scene["bbox"]
    rng = np.random.default_rng(0)
    for keep in (0.75, 0.50):
        d = depth.copy()
        idx = np.where(mask)
        drop = rng.random(mask.sum()) >= keep
        d[idx[0][drop], idx[1][drop]] = 0
        roi = d[ymin:ymax + 1, xmin:xmax + 1]
        coverage = (roi > 0).sum() / roi.size
        if keep == 0.75:
            assert coverage > ptb.COVERAGE_GATE
        else:
            assert coverage < ptb.COVERAGE_GATE
