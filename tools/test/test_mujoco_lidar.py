"""Tests for the offline MID-360 MuJoCo raycast simulator (tools/mujoco_lidar.py)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

WS = Path(__file__).resolve().parents[2]
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))

import mujoco  # noqa: E402
import mujoco_bottle as mb  # noqa: E402
from g1_lidar import cloud  # noqa: E402
import mujoco_lidar as ml  # noqa: E402


@pytest.fixture(scope="module")
def scene():
    model, data, _scene, _base, _q = mb.build_scene()
    mujoco.mj_forward(model, data)
    return model, data


def test_scan_pattern_shape_units_and_elevation():
    dirs = ml.scan_pattern(36, 5)
    assert dirs.shape == (180, 3)
    np.testing.assert_allclose(np.linalg.norm(dirs, axis=1), 1.0, atol=1e-12)
    el_deg = np.rad2deg(np.arcsin(dirs[:, 2]))
    assert np.isclose(el_deg.min(), ml.MID360_EL_MIN_DEG)
    assert np.isclose(el_deg.max(), ml.MID360_EL_MAX_DEG)
    assert np.isclose(ml.MID360_EL_MAX_DEG - ml.MID360_EL_MIN_DEG, 59.0)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"n_az": 0},
        {"n_el": -1},
        {"el_min_deg": 60.0, "el_max_deg": 50.0},
        {"el_min_deg": -95.0},
        {"el_max_deg": 95.0},
    ],
)
def test_scan_pattern_rejects_invalid_params(kwargs):
    with pytest.raises(ValueError):
        ml.scan_pattern(**kwargs)


def test_lidar_pose_matches_urdf_mount(scene):
    model, data = scene
    origin, rot, bid = ml.lidar_pose(model, data)
    assert model.body(bid).name == "mid360_link"
    np.testing.assert_allclose(origin, [-0.00368, 0.00003, 0.472434], atol=1e-4)
    np.testing.assert_allclose(rot @ rot.T, np.eye(3), atol=1e-10)
    # rpy=(pi, ...) -> +Z of the LiDAR body points mostly downward in world.
    assert rot[2, 2] < -0.9


def test_trace_rays_hits_table_and_bottle(scene):
    model, data = scene
    rays = ml.trace_rays(model, data, ml.scan_pattern(360, 10))
    assert rays["hit"].sum() > 100
    assert "bottle_body" in set(rays["geom_name"][rays["hit"]])
    assert "table_geom" in set(rays["geom_name"][rays["hit"]])
    assert np.all(np.isinf(rays["dist"][~rays["hit"]]))
    assert np.all(np.isinf(rays["xyz_lidar"][~rays["hit"]]))
    assert np.all(np.isinf(rays["xyz_world"][~rays["hit"]]))
    assert rays["excluded_body"] == model.body("head_link").id
    # World points equal origin + rotated lidar-frame points.
    good = rays["hit"]
    expected = rays["origin"] + rays["xyz_lidar"][good] @ rays["rot"].T
    np.testing.assert_allclose(rays["xyz_world"][good], expected, atol=1e-9)


def test_include_head_reproduces_self_scan_and_filter_wipes_cloud(scene):
    model, data = scene
    rays = ml.trace_rays(model, data, ml.scan_pattern(180, 5), exclude_body=-1)
    assert rays["hit"].all()
    # All rays hit the coarse head_link box at 2.5..7.8 cm.
    assert set(rays["geom_name"]) == {""}  # head_link geom is unnamed in MJCF
    assert rays["dist"].min() > 0.02 and rays["dist"].max() < 0.09
    keep, _ = cloud.filter_cloud(rays["xyz_lidar"])
    assert keep.sum() == 0


def test_scan_scene_reuses_g1_lidar_filter_and_stats():
    res = ml.scan_scene()
    rays = res["rays"]
    keep, stats = cloud.filter_cloud(rays["xyz_lidar"])
    np.testing.assert_array_equal(res["keep"], keep)
    assert res["filter_stats"] == stats
    assert res["summary"]["count"] == int(keep.sum())
    assert res["geom_counts"]["bottle_body"] >= 1
    assert res["geom_counts"]["table_geom"] >= 1
    diag = ml.diagnostics(res)
    json.dumps(diag)  # must be serialisable


def test_env_only_removes_robot_self_scan():
    res = ml.scan_scene(geomgroup=ml.ENV_ONLY_GROUPS, apply_self_filter=False)
    assert set(res["geom_counts"]).issubset(
        {"table_geom", "bottle_body", "bottle_shoulder", "bottle_neck", "bottle_cap"}
    )
    assert res["geom_counts"]["bottle_body"] >= 1


def test_pack_pointxyzrtlt_roundtrip_through_cloud_decode():
    xyz = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float64)
    intensity = np.array([0.25, 0.75])
    raw = ml.pack_pointxyzrtlt(xyz, intensity, timestamp=7)
    assert len(raw) == len(xyz) * ml.POINTXYZRTLT_STEP
    pts = cloud.decode_points(raw, ml.POINTXYZRTLT_FIELDS, ml.POINTXYZRTLT_STEP, len(xyz))
    got_xyz, got_int = cloud.xyz_intensity(pts)
    np.testing.assert_allclose(got_xyz, xyz, atol=1e-6)
    np.testing.assert_allclose(got_int, intensity, atol=1e-6)
    assert list(pts["timestamp"]) == [7, 7]


def test_write_ply_drops_misses(tmp_path):
    xyz = np.array([[1.0, 2.0, 3.0], [np.inf, np.inf, np.inf]])
    out = tmp_path / "cloud.ply"
    n = ml.write_ply(out, xyz)
    assert n == 1
    lines = out.read_text(encoding="utf-8").splitlines()
    assert "element vertex 1" in lines
    assert lines[-1] == "1.000000 2.000000 3.000000"


def test_to_ros_pointcloud2_when_rclpy_available():
    rclpy = pytest.importorskip("rclpy")
    try:
        from sensor_msgs.msg import PointCloud2
    except ImportError:
        pytest.skip("sensor_msgs not installed")
    rclpy.init()
    try:
        msg = ml.to_ros_pointcloud2(np.array([[1.0, 2.0, 3.0]]))
        assert isinstance(msg, PointCloud2)
        assert msg.point_step == ml.POINTXYZRTLT_STEP
        assert msg.width == 1 and msg.row_step == ml.POINTXYZRTLT_STEP
        assert msg.header.frame_id == "livox_frame"
        assert [f.name for f in msg.fields] == ["x", "y", "z", "intensity", "tag", "line", "timestamp"]
    finally:
        rclpy.shutdown()


def test_cli_json_and_ply(tmp_path):
    j = tmp_path / "diag.json"
    p = tmp_path / "scan.ply"
    assert ml.main(["--az", "60", "--el", "4", "--json", str(j), "--ply", str(p)]) == 0
    diag = json.loads(j.read_text(encoding="utf-8"))
    assert diag["rays"] == 240
    assert diag["summary"]["count"] > 0
    assert p.exists() and p.stat().st_size > 0


def test_sim_pointcloud_feeds_real_g1_lidar_node():
    """End-to-end data flow: MuJoCo raycast -> PointCloud2 -> g1_lidar node."""
    rclpy = pytest.importorskip("rclpy", reason="rclpy not available")
    try:
        from sensor_msgs.msg import PointCloud2
    except ImportError:
        pytest.skip("sensor_msgs not installed")
    from rclpy.parameter import Parameter
    from g1_lidar import node as lidar_node

    res = ml.scan_scene()
    msg = ml.to_ros_pointcloud2(res["rays"]["xyz_lidar"])
    assert isinstance(msg, PointCloud2)

    rclpy.init()
    node = lidar_node.G1LidarNode(
        parameter_overrides=[
            Parameter(k, value=v)
            for k, v in {"publish_cloud": True, "publish_status": True, "publish_tf": False}.items()
        ]
    )
    published = []
    node._cloud_pub.publish = lambda m: published.append(m)
    try:
        node._on_cloud(msg)
        assert node.frames_received == 1
        assert node.frames_published == 1
        assert node.last_status["state"] == "ok"
        # The real node's filter is the single source of truth: identical stats.
        assert node.last_status["filter"] == res["filter_stats"]
        assert node.last_status["summary"]["count"] == res["summary"]["count"]
        assert len(published) == 1
        assert published[0].width == res["filter_stats"]["kept"]
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
