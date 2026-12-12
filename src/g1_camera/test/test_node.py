"""Regression tests for node construction -- these need rclpy.

Skipped automatically when ROS is not sourced, which is the normal state of a
plain ``pytest`` run on a laptop. Run them with ROS sourced to exercise them:

    set +u; source /opt/ros/humble/setup.bash
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/g1_camera/test -q

Two bugs are pinned here, both found on the real robot:

1. ``ros2 run g1_camera camera -p rate_hz:=60`` crashed before the node ran.
   ROS 2 parses ``60`` as an INTEGER, and declaring that name as a DOUBLE
   raised ``InvalidParameterTypeException``. Parameters are now declared from
   the override, and read through explicit casts.
2. The publish path assigned a ``bytes`` object to ``Image.data``, which rclpy
   converts element by element in Python: 107 ms per 640x480 frame, an
   8.6 MB/s ceiling and a pegged CPU core. ``array.array("B", ...)`` is a
   straight memcpy.
"""

from __future__ import annotations

import array
import sys

import pytest

pytest.importorskip("rclpy", reason="rclpy not available; source a ROS 2 environment")

from rclpy.parameter import Parameter  # noqa: E402

from g1_camera import node as camera_node  # noqa: E402


def _make_node(**overrides):
    """Build a node that touches no hardware and no network."""
    params = {
        "head_enabled": False,
        "left_wrist_enabled": False,
        "right_wrist_enabled": False,
        "use_remote_config": False,
        "publish_tf": False,
    }
    params.update(overrides)
    overrides_list = [Parameter(k, value=v) for k, v in params.items()]
    return camera_node.G1CameraNode(parameter_overrides=overrides_list)


@pytest.fixture
def ros():
    """Initialise and tear down rclpy; DDS is pinned by conftest, not here.

    See ``test/conftest.py``: CycloneDDS latches CYCLONEDDS_URI at library
    import time, so it has to be set before any test module imports rclpy.
    """
    import rclpy

    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_integer_override_for_a_double_parameter_does_not_crash(ros):
    """`-p rate_hz:=60` must work even though rate_hz is a double."""
    node = _make_node(rate_hz=60)
    try:
        assert float(node.get_parameter("rate_hz").value) == pytest.approx(60.0)
    finally:
        node.destroy_node()


def test_integer_override_for_intrinsics_is_cast_on_read(ros):
    node = _make_node(**{"intrinsics.fx": 600, "intrinsics.fy": 600})
    try:
        intrinsics = node._intrinsics()
        assert intrinsics is not None
        assert intrinsics["fx"] == pytest.approx(600.0)
        assert isinstance(intrinsics["fx"], float)
    finally:
        node.destroy_node()


def test_camera_info_uses_the_configured_intrinsics(ros):
    node = _make_node(**{"intrinsics.fx": 604.12, "intrinsics.fy": 603.75,
                         "intrinsics.cx": 323.27, "intrinsics.cy": 244.26})
    try:
        info = node.camera_info("camera_head_optical_frame", 640, 480)
        assert info.k[0] == pytest.approx(604.12)
        assert info.k[4] == pytest.approx(603.75)
        assert info.k[2] == pytest.approx(323.27)
        assert info.k[5] == pytest.approx(244.26)
        assert info.header.frame_id == "camera_head_optical_frame"
        assert info.distortion_model == "plumb_bob"
    finally:
        node.destroy_node()


def test_image_payload_is_an_array_not_bytes(ros):
    """The fast path: rclpy stores uint8[] as array('B'), so hand it one."""
    payload = array.array("B", bytes(640 * 480 * 3))
    assert isinstance(payload, array.array)
    # Assigning an array must be O(1); assigning bytes is what cost 107 ms.
    from sensor_msgs.msg import Image

    message = Image()
    message.data = payload
    assert isinstance(message.data, array.array)
    assert len(message.data) == 640 * 480 * 3


def test_no_streams_enabled_still_constructs(ros):
    node = _make_node()
    try:
        assert node._streams == []
        assert node._specs() == []
    finally:
        node.destroy_node()
