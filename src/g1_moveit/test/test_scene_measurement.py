"""Regression tests for the known-radius bottle-centre fit."""

from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np
import pytest

_TOOLS = Path(__file__).resolve().parents[3] / "tools"
if str(_TOOLS) not in sys.path:
    sys.path.insert(0, str(_TOOLS))

import measure_scene as ms  # noqa: E402


def _arc(radius, centre, half_angle_deg, count=80, noise=0.001, seed=0):
    rng = np.random.default_rng(seed)
    angles = np.deg2rad(np.linspace(-half_angle_deg, half_angle_deg, count))
    points = np.column_stack([radius * np.cos(angles), radius * np.sin(angles)])
    points += np.asarray(centre, float)
    points += rng.normal(0.0, noise, points.shape)
    return points


def test_fixed_radius_fit_recovers_centre_from_partial_arc():
    radius = 0.0332
    centre = np.array([0.402, -0.009])
    points = _arc(radius, centre, 60.0)
    fit = ms._circle_fit_fixed_radius(points, radius)
    assert np.linalg.norm(np.asarray(fit) - centre) < 0.0015


def test_fixed_radius_fit_has_no_free_radius_bias():
    true_radius = 0.0332
    centre = np.array([0.4, 0.0])
    # A noisy partial arc whose algebraic free fit reports the ~32 mm radius
    # seen on the transparent bottle; the known-radius fit should stay near
    # the true centre.
    points = _arc(0.032, centre, 55.0, noise=0.0007, seed=1)
    free = np.asarray(ms._circle_fit(points)[:2])
    fixed = np.asarray(ms._circle_fit_fixed_radius(points, true_radius))
    assert np.linalg.norm(fixed - centre) <= np.linalg.norm(free - centre) + 0.001
    assert np.linalg.norm(fixed - centre) < 0.002


def test_fixed_radius_fit_rejects_non_positive_radius():
    with pytest.raises(ValueError, match="positive"):
        ms._circle_fit_fixed_radius(np.zeros((10, 2)), 0.0)


def test_refine_plane_recovers_table_from_noisy_ransac_plane():
    rng = np.random.default_rng(3)
    true_normal = np.array([-0.06, 0.01, 1.0])
    true_normal /= np.linalg.norm(true_normal)
    true_offset = -0.05
    xy = np.column_stack([
        rng.uniform(0.2, 0.8, 5000),
        rng.uniform(-0.4, 0.4, 5000),
    ])
    z = (true_offset - true_normal[0] * xy[:, 0]
         - true_normal[1] * xy[:, 1]) / true_normal[2]
    points = np.column_stack([xy, z])
    points += rng.normal(0.0, 0.0015, points.shape)
    # A few gross outliers must not move the least-squares refinement.
    outliers = np.column_stack([
        rng.uniform(0.2, 0.8, 100),
        rng.uniform(-0.4, 0.4, 100),
        rng.uniform(0.1, 0.2, 100),
    ])
    points = np.vstack([points, outliers])
    found = ms._plane(points)
    assert found is not None
    _, normal, offset = found
    normal, offset = ms._refine_plane(points, normal, offset)
    assert np.linalg.norm(normal - true_normal) < 0.001
    assert abs(offset - true_offset) < 0.001


def test_ransac_plane_subsamples_large_cloud_deterministically():
    rng = np.random.default_rng(7)
    true_normal = np.array([-0.06, 0.01, 1.0])
    true_normal /= np.linalg.norm(true_normal)
    true_offset = -0.05
    count = 120000
    xy = np.column_stack([
        rng.uniform(0.2, 0.8, count),
        rng.uniform(-0.4, 0.4, count),
    ])
    z = (
        true_offset - true_normal[0] * xy[:, 0]
        - true_normal[1] * xy[:, 1]
    ) / true_normal[2]
    points = np.column_stack([xy, z])
    points += rng.normal(0.0, 0.0015, points.shape)
    outliers = np.column_stack([
        rng.uniform(0.2, 0.8, 1000),
        rng.uniform(-0.4, 0.4, 1000),
        rng.uniform(0.1, 0.2, 1000),
    ])
    points = np.vstack([points, outliers])

    first = ms._plane(points, max_points=30000)
    second = ms._plane(points, max_points=30000)
    assert first is not None
    assert second is not None
    # The sampled search is deterministic.
    assert np.array_equal(first[1], second[1])
    assert first[2] == second[2]
    # The returned count is still measured against the complete cloud.
    assert first[0] > count * 0.9
    normal, offset = ms._refine_plane(points, first[1], first[2])
    assert np.linalg.norm(normal - true_normal) < 0.001
    assert abs(offset - true_offset) < 0.001


def test_plane_rejects_invalid_subsample_size():
    rng = np.random.default_rng(8)
    points = rng.normal(size=(100, 3))
    with pytest.raises(ValueError, match="at least 3"):
        ms._plane(points, max_points=2)
    assert ms._plane(np.empty((0, 3))) is None


def test_measurement_module_forces_single_thread_blas_environment():
    for key in (
        "OPENBLAS_NUM_THREADS",
        "OMP_NUM_THREADS",
        "MKL_NUM_THREADS",
        "NUMEXPR_NUM_THREADS",
        "VECLIB_MAXIMUM_THREADS",
    ):
        assert os.environ.get(key) == "1"


def test_orange_cap_axis_uses_opaque_top_center_not_side_or_label():
    rng = np.random.default_rng(4)
    centre = np.array([0.36, -0.08])
    top = np.column_stack([
        centre[0] + rng.uniform(-0.015, 0.015, 2000),
        centre[1] + rng.uniform(-0.015, 0.015, 2000),
        np.full(2000, 0.180),
    ])
    # The visible cap side and an orange label are both lower and off-centre.
    side = np.column_stack([
        centre[0] - 0.020 + rng.uniform(-0.014, 0.014, 300),
        centre[1] - 0.010 + rng.uniform(-0.014, 0.014, 300),
        rng.uniform(0.163, 0.176, 300),
    ])
    label = np.column_stack([
        centre[0] + 0.035 + rng.uniform(-0.02, 0.02, 250),
        centre[1] + 0.025 + rng.uniform(-0.02, 0.02, 250),
        rng.uniform(0.04, 0.10, 250),
    ])
    points = np.vstack([top, side, label])
    heights = points[:, 2]
    orange = np.tile(np.array([0, 120, 255], dtype=np.uint8),
                     (len(points), 1, 1))
    # White body points are not an orange cap.
    result = ms._orange_cap_axis(points, heights, orange)
    assert result is not None
    assert np.linalg.norm(result["center"][:2] - centre) < 0.001

    grey = np.tile(np.array([180, 180, 180], dtype=np.uint8),
                   (len(points), 1, 1))
    assert ms._orange_cap_axis(points, heights, grey) is None
