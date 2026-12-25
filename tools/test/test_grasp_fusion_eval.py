"""Tests for the offline LiDAR + D435i grasp fusion evaluation."""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import grasp_fusion_eval as gfe  # noqa: E402
import mujoco_lidar as ml  # noqa: E402


def _circle_pts(cx, cy, r, n=36, z=0.0):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a), np.full(n, z)], axis=1)


def test_fit_circle_known_radius_exact():
    c = gfe.fit_circle_known_radius(_circle_pts(0.3812, 0.0162, 0.0332, n=24), 0.0332)
    assert np.allclose(c, [0.3812, 0.0162], atol=1e-6)


def test_fit_circle_known_radius_partial_arc():
    # only a 90-degree arc (as the single-sided LiDAR sees the bottle)
    a = np.linspace(0, np.pi / 2, 20)
    pts = np.stack([0.38 + 0.0332 * np.cos(a), 0.016 + 0.0332 * np.sin(a),
                    np.zeros(20)], axis=1)
    c = gfe.fit_circle_known_radius(pts, 0.0332)
    assert np.allclose(c, [0.38, 0.016], atol=1e-6)


def test_fit_circle_rejects_too_few_points():
    with pytest.raises(ValueError):
        gfe.fit_circle_known_radius(np.array([[0.0, 0.0, 0.0]]), 0.03)


def test_fit_plane_up_and_z_at():
    n_true = np.array([-0.0708, -0.0118, 0.9974])
    d_true = -0.0605
    rng = np.random.default_rng(0)
    xy = rng.uniform(-0.3, 0.7, size=(60, 2))
    z = (d_true - n_true[0] * xy[:, 0] - n_true[1] * xy[:, 1]) / n_true[2]
    pts = np.column_stack([xy, z])
    n, d = gfe.fit_plane_up(pts)
    n_unit = n_true / np.linalg.norm(n_true)
    assert n[2] > 0
    assert np.allclose(n, n_unit, atol=1e-8)
    assert abs(d - d_true / np.linalg.norm(n_true)) < 1e-8
    assert abs(gfe.plane_z_at(n, d, np.array([0.3812, 0.0162]))
               - gfe.plane_z_at(n_true, d_true, np.array([0.3812, 0.0162]))) < 1e-8


def test_fit_plane_rejects_too_few_points():
    with pytest.raises(ValueError):
        gfe.fit_plane_up(np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]))


@pytest.fixture(scope="module")
def scan():
    return ml.scan_scene(n_az=720, n_el=20, apply_self_filter=True)


def test_fit_bottle_axis_base_handles_tilt():
    # circle in a plane tilted by the table normal, then projected back to plane
    n = np.array([-0.0708, -0.0118, 0.9974])
    n = n / np.linalg.norm(n)
    d = -0.0605
    e1 = np.cross(n, [0, 1, 0]); e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    centre = np.array([0.3812, 0.0162, -0.03339])
    pts = _circle_pts(0.0, 0.0, 0.0332, n=30, z=0.0)
    world = np.array([centre + p[0] * e1 + p[1] * e2 + p[2] * n for p in pts])
    base = gfe.fit_bottle_axis_base(world, n, d)
    assert np.allclose(base[:2], centre[:2], atol=1e-6)


def test_zero_noise_localisation_matches_geometry(scan):
    lid = gfe.lidar_localisation_distribution(
        scan, trials=20, range_sigma=0.0, angular_sigma_deg=0.0
    )
    assert lid["bottle_xy_err_m"].mean() < 0.004   # < 4 mm (end-cap hit bias)
    assert lid["table_normal_err_deg"].mean() < 0.5  # table box sidewall bias
    assert lid["table_z_err_m"].mean() < 0.001


def test_official_noise_degrades_bottle_more_than_table(scan):
    lid = gfe.lidar_localisation_distribution(
        scan, trials=200, range_sigma=gfe.MID360_RANGE_SIGMA_M,
        angular_sigma_deg=gfe.MID360_ANGULAR_SIGMA_DEG, seed=11,
    )
    assert lid["bottle_xy_err_m"].mean() > 0.008   # > 8 mm, cannot do fine grasp
    assert lid["table_z_err_m"].mean() < lid["bottle_xy_err_m"].mean()
    assert lid["table_normal_err_deg"].mean() < 1.25  # within project live gate


def test_strategies_weighted_fusion_does_not_help(scan):
    lid = gfe.lidar_localisation_distribution(scan, trials=200, seed=11)
    st = gfe.compare_strategies(lid, trials=4000, seed=3)
    assert st["camera_weight_share"] > 0.997
    n = st["weighted_fusion"]["normal"]
    d = st["weighted_fusion"]["degraded"]
    assert abs(n["fused_mm"]["mean"] - n["camera_only_mm"]["mean"]) < 0.1
    assert abs(d["fused_mm"]["mean"] - d["camera_only_mm"]["mean"]) < 0.1


def test_strategies_gate_tradeoff(scan):
    lid = gfe.lidar_localisation_distribution(scan, trials=200, seed=11)
    st = gfe.compare_strategies(lid, trials=4000, seed=3)
    rows = st["consistency_gate"]
    assert [r["tau_mm"] for r in rows] == [25, 30, 35, 40, 45]
    # detection drops monotonically with looser threshold
    det = [r["degraded_detect_pct"] for r in rows]
    assert det == sorted(det, reverse=True)
    # there is a threshold with low false alarm and meaningful detection
    assert any(r["normal_false_alarm_pct"] < 1.0 and r["degraded_detect_pct"] > 50
               for r in rows)
    # gate+fallback never hurts normal frames
    fb = st["gate_with_lidar_fallback"]
    assert fb["normal"]["err_mm"]["mean"] < 2.0


def test_evaluate_and_format_and_main(tmp_path):
    rep = gfe.evaluate(n_az=360, n_el=10, mc_trials=40, strategy_trials=1000)
    txt = gfe.format_report(rep)
    assert "VERDICT" in txt and "does NOT improve" in txt
    assert "bottle xy error" in txt
    out = tmp_path / "report.json"
    assert gfe.main(["--az", "360", "--el", "10", "--mc-trials", "40",
                     "--strategy-trials", "1000", "--json", str(out)]) == 0
    assert json.loads(out.read_text(encoding="utf-8"))["strategies"]["weighted_fusion"]
