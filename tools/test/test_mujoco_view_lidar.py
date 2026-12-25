"""Tests for the MuJoCo LiDAR point-cloud viewer (tools/mujoco_view_lidar.py)."""

from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import pytest

WS = Path(__file__).resolve().parents[2]
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))

import mujoco_view_lidar as mvl  # noqa: E402


def test_build_cloud_view_injects_visual_only_points():
    model, data, info = mvl.build_cloud_view(n_az=60, n_el=4)
    assert info["rays"] == 240
    assert info["filter"]["kept"] == info["drawn"]
    assert info["drawn"] > 0
    bid = model.body("lidar_points").id
    n_pts = sum(1 for g in range(model.ngeom) if model.geom_bodyid[g] == bid)
    assert n_pts == info["drawn"]
    # Visual-only: never participates in collision.
    for g in range(model.ngeom):
        if model.geom_bodyid[g] == bid:
            assert model.geom_contype[g] == 0
            assert model.geom_conaffinity[g] == 0
            assert model.geom_group[g] == 2
    mujoco.mj_forward(model, data)


def test_include_head_with_show_dropped_draws_all_rays():
    model, data, info = mvl.build_cloud_view(
        n_az=60, n_el=4, include_head=True, show_dropped=True
    )
    assert info["rays"] == 240
    assert info["filter"]["kept"] == 0
    assert info["drawn"] == 240
    assert info["by_colour"]["dropped"] == 240


def test_render_still_writes_png(tmp_path):
    pytest.importorskip("PIL")
    model, data, _info = mvl.build_cloud_view(n_az=30, n_el=3)
    out = tmp_path / "lidar.png"
    mvl.render_still(model, data, out, "wide", 320, 200)
    assert out.exists() and out.stat().st_size > 1000
