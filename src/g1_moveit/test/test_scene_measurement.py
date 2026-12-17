"""Regression tests for the known-radius bottle-centre fit."""

from __future__ import annotations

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
