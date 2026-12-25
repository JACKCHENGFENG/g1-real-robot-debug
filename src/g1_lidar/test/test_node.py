"""Tests for the read-only g1_lidar node -- need rclpy.

Skipped automatically when ROS is not sourced. Run with ROS sourced:

    set +u; source /opt/ros/humble/setup.bash
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/g1_lidar/test -q
"""

from __future__ import annotations

import array
import json
import sys

import pytest

pytest.importorskip("rclpy", reason="rclpy not available; source a ROS 2 environment")

from builtin_interfaces.msg import Time  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import PointCloud2, PointField  # noqa: E402

from g1_lidar import node as lidar_node  # noqa: E402

FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
]
STEP = 16


def _make_cloud(points: list[tuple[float, float, float, float]]) -> PointCloud2:
    import numpy as np

    dtype = np.dtype(
        {
            "names": ["x", "y", "z", "intensity"],
            "formats": ["f4", "f4", "f4", "f4"],
            "offsets": [0, 4, 8, 12],
            "itemsize": STEP,
        }
    )
    buf = np.zeros(len(points), dtype=dtype)
    for i, (x, y, z, intensity) in enumerate(points):
        buf[i] = (x, y, z, intensity)
    msg = PointCloud2()
    msg.header.frame_id = "livox_frame"
    msg.header.stamp = Time(sec=1, nanosec=0)
    msg.fields = FIELDS
    msg.point_step = STEP
    msg.row_step = STEP * len(points)
    msg.height = 1
    msg.width = len(points)
    msg.is_dense = False
    msg.data = array.array("B", buf.tobytes())
    return msg


def _make_node(**overrides):
    params = {
        "publish_cloud": True,
        "publish_status": True,
        "publish_tf": False,
    }
    params.update(overrides)
    return lidar_node.G1LidarNode(
        parameter_overrides=[Parameter(k, value=v) for k, v in params.items()]
    )


@pytest.fixture
def ros():
    import rclpy

    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_node_is_read_only_and_declares_expected_parameters(ros):
    node = _make_node(self_radius=0, self_z_half=0)
    try:
        assert node.get_name() == "g1_lidar"
        assert node.self_radius == pytest.approx(0.0)
        # No arm/hand publishers or subscriptions: only cloud + imu + outputs.
        assert node._cloud_sub.topic_name == "/livox/lidar"
        assert node._imu_sub.topic_name == "/livox/imu"
    finally:
        node.shutdown()
        node.destroy_node()


def test_integer_override_for_double_parameter_does_not_crash(ros):
    """`-p self_radius:=0` (INTEGER) must not crash on a DOUBLE parameter."""
    node = _make_node(self_radius=0)
    try:
        assert float(node.get_parameter("self_radius").value) == pytest.approx(0.0)
    finally:
        node.shutdown()
        node.destroy_node()


def test_on_cloud_filters_self_scan_and_publishes_filtered_layout(ros):
    published = []
    node = _make_node(self_radius=0.30, self_z_half=0.24)
    node._cloud_pub.publish = lambda msg: published.append(msg)
    try:
        cloud = _make_cloud(
            [
                (0.05, 0.0, 0.0, 10.0),   # self-scan -> drop
                (1.0, 0.0, 0.0, 20.0),    # keep
                (2.0, 0.0, 0.0, 30.0),    # keep
            ]
        )
        node._on_cloud(cloud)
        assert len(published) == 1
        out = published[0]
        assert out.width == 2
        assert out.height == 1
        assert out.row_step == 2 * STEP
        assert [f.name for f in out.fields] == ["x", "y", "z", "intensity"]
        assert len(out.data) == 2 * STEP
        assert node.frames_received == 1
        assert node.frames_published == 1
        assert node.last_status["filter"]["dropped_self"] == 1
        assert node.last_status["filter"]["kept"] == 2
        assert node.last_status["summary"]["centroid"] == pytest.approx([1.5, 0.0, 0.0])
    finally:
        node.shutdown()
        node.destroy_node()


def test_status_is_valid_json_and_reports_rate(ros):
    statuses = []
    node = _make_node(status_period_s=0.0)
    node._status_pub.publish = lambda msg: statuses.append(msg)
    try:
        node._on_cloud(_make_cloud([(1.0, 0.0, 0.0, 5.0)]))
        node._on_cloud(_make_cloud([(1.0, 0.0, 0.0, 5.0)]))
        assert len(statuses) >= 1
        parsed = json.loads(statuses[-1].data)
        assert parsed["state"] == "ok"
        assert parsed["frames_received"] == 2
        assert parsed["rate_hz"] is not None
    finally:
        node.shutdown()
        node.destroy_node()


def test_bad_cloud_does_not_crash_node(ros):
    node = _make_node()
    try:
        bad = PointCloud2()
        bad.header.frame_id = "livox_frame"
        bad.width = 0
        bad.height = 0
        bad.point_step = STEP
        node._on_cloud(bad)
        assert node.frames_received == 0
        assert node.last_status == {"state": "no_data"}
    finally:
        node.shutdown()
        node.destroy_node()


def test_publish_cloud_can_be_disabled(ros):
    node = _make_node(publish_cloud=False)
    try:
        assert node._cloud_pub is None
        node._on_cloud(_make_cloud([(1.0, 0.0, 0.0, 5.0)]))
        assert node.frames_received == 1
        assert node.frames_published == 0
    finally:
        node.shutdown()
        node.destroy_node()
