"""``g1_lidar`` node: Livox MID-360 point cloud -> filtered cloud + status.

What it does
------------
1. Subscribes to ``/livox/lidar`` (``sensor_msgs/PointCloud2``, published by
   ``livox_ros_driver2`` with ``xfer_format=0``) and, optionally, ``/livox/imu``.
2. Decodes x/y/z/intensity, drops the LiDAR's self-scan dead band and
   out-of-range / non-finite points, then republishes the *same* field layout
   on ``/lidar/cloud``.
3. Publishes a compact JSON status on ``/lidar/status`` (counts, filter stats,
   geometry summary, message age, rate) so any read-only tool can check the
   sensor without opening RViz.
4. Optionally broadcasts a static transform ``parent_frame -> livox_frame``.

Safety
------
This node is **read-only with respect to the robot**: it only subscribes to
sensor topics and publishes sensor/status topics. It never touches
``/arm_sdk``, joint states, hand topics, ``/lowstate`` or MoveIt, and it is
NOT part of the grasp safety gate. Its maximum influence is an extra
``PointCloud2`` topic on the DDS bus. The LiDAR footprint is also small
enough that it must not be relied on for the centimetre-level bottle grasp --
see ``docs/lidar-integration.md``.
"""

from __future__ import annotations

import argparse
import array
import json
import math
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from .cloud import (
    DEFAULT_MAX_RANGE,
    DEFAULT_SELF_FILTER_RADIUS,
    DEFAULT_SELF_FILTER_Z,
    decode_points,
    filter_cloud,
    filter_rows,
    rpy_to_quaternion,
    summarise_cloud,
    xyz_intensity,
)

#: ``name, default, description`` -- flat so ``ros2 param`` stays readable.
PARAMETERS: Tuple[Tuple[str, Any, str], ...] = (
    ("cloud_topic", "/livox/lidar", "input PointCloud2 from livox_ros_driver2"),
    ("imu_topic", "/livox/imu", "input Imu from livox_ros_driver2"),
    ("output_cloud_topic", "/lidar/cloud", "published filtered PointCloud2"),
    ("status_topic", "/lidar/status", "published JSON status (std_msgs/String)"),
    ("frame_id", "livox_frame", "frame_id of the incoming cloud"),
    ("publish_cloud", True, "republish the filtered PointCloud2"),
    ("publish_status", True, "publish the JSON status string"),
    ("status_period_s", 1.0, "minimum seconds between status messages"),
    ("self_radius", DEFAULT_SELF_FILTER_RADIUS, "self-scan horizontal dead-band radius, m; <=0 disables"),
    ("self_z_half", DEFAULT_SELF_FILTER_Z, "self-scan vertical dead-band half-height, m; <=0 disables"),
    ("min_range", 0.0, "drop points closer than this, m"),
    ("max_range", DEFAULT_MAX_RANGE, "drop points farther than this, m"),
    ("publish_tf", False, "broadcast static transform (OFF by default: mount extrinsics uncalibrated)"),
    ("parent_frame", "mid360_link", "URDF link the MID-360 is mounted on"),
    ("mount_xyz", [0.0, 0.0, 0.0], "LiDAR frame origin in parent_frame, m"),
    ("mount_rpy", [0.0, 0.0, 0.0], "LiDAR frame orientation in parent_frame, rad"),
)

#: Best effort / depth 1: a stale point cloud is worse than no cloud.
SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def _field_dicts(fields: Sequence[Any]) -> List[Dict[str, Any]]:
    """Convert ROS ``PointField`` objects to the plain dicts ``cloud`` expects."""
    result = []
    for field in fields:
        if isinstance(field, dict):
            result.append(field)
        else:
            result.append(
                {
                    "name": field.name,
                    "offset": field.offset,
                    "datatype": field.datatype,
                    "count": getattr(field, "count", 1),
                }
            )
    return result


def _parse_cloud(msg: PointCloud2, node: "G1LidarNode") -> Optional[Dict[str, Any]]:
    """Decode one ``PointCloud2`` into filtered data + stats.

    Returns ``None`` on any malformed message (logged with throttle) so a
    single bad frame never takes the node down.
    """
    count = int(msg.width) * int(msg.height)
    if count <= 0 or int(msg.point_step) <= 0:
        node.get_logger().warning(
            f"empty/invalid PointCloud2: {msg.width}x{msg.height} step={msg.point_step}",
            throttle_duration_sec=5.0,
        )
        return None
    try:
        fields = _field_dicts(msg.fields)
        points = decode_points(bytes(msg.data), fields, msg.point_step, count)
        xyz, intensity = xyz_intensity(points)
    except (ValueError, TypeError) as exc:
        node.get_logger().warning(
            f"cannot decode PointCloud2: {exc}", throttle_duration_sec=5.0
        )
        return None

    keep, filter_stats = filter_cloud(
        xyz,
        self_radius=node.self_radius,
        self_z_half=node.self_z_half,
        min_range=node.min_range,
        max_range=node.max_range,
    )
    summary = summarise_cloud(xyz[keep], None if intensity is None else intensity[keep])
    return {
        "header": msg.header,
        "fields": msg.fields,
        "point_step": int(msg.point_step),
        "count": count,
        "keep": keep,
        "filter": filter_stats,
        "summary": summary,
    }


class G1LidarNode(Node):
    """Read-only MID-360 subscriber/relay; never commands the robot."""

    def __init__(self, parameter_overrides: Optional[List[Parameter]] = None) -> None:
        # Same ROS 2 dynamic-typing guard as g1_camera.node: declare from
        # overrides so `-p self_radius:=0` (INTEGER) does not crash on a
        # DOUBLE parameter, and cast explicitly on every read.
        super().__init__(
            "g1_lidar",
            parameter_overrides=parameter_overrides,
            automatically_declare_parameters_from_overrides=True,
        )
        for name, default, _description in PARAMETERS:
            if not self.has_parameter(name):
                self.declare_parameter(name, default)

        self.cloud_topic = str(self.get_parameter("cloud_topic").value)
        self.imu_topic = str(self.get_parameter("imu_topic").value)
        self.output_cloud_topic = str(self.get_parameter("output_cloud_topic").value)
        self.status_topic = str(self.get_parameter("status_topic").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.publish_cloud = bool(self.get_parameter("publish_cloud").value)
        self.publish_status = bool(self.get_parameter("publish_status").value)
        self.status_period_s = float(self.get_parameter("status_period_s").value)
        self.self_radius = float(self.get_parameter("self_radius").value)
        self.self_z_half = float(self.get_parameter("self_z_half").value)
        self.min_range = float(self.get_parameter("min_range").value)
        self.max_range = float(self.get_parameter("max_range").value)

        self._cloud_pub = (
            self.create_publisher(PointCloud2, self.output_cloud_topic, SENSOR_QOS)
            if self.publish_cloud
            else None
        )
        self._status_pub = (
            self.create_publisher(String, self.status_topic, SENSOR_QOS)
            if self.publish_status
            else None
        )
        self._cloud_sub = self.create_subscription(
            PointCloud2, self.cloud_topic, self._on_cloud, SENSOR_QOS
        )
        self._imu_sub = self.create_subscription(
            Imu, self.imu_topic, self._on_imu, SENSOR_QOS
        )

        # Read-only diagnostics for same-process consumers / tests.
        self.frames_received = 0
        self.frames_published = 0
        self.imu_received = 0
        self.last_frame_stamp: Optional[float] = None
        self.last_imu_stamp: Optional[float] = None
        self.last_status: Dict[str, Any] = {"state": "no_data"}
        self._last_status_pub_monotonic = 0.0
        self._last_frame_monotonic: Optional[float] = None
        self._rate_hz: Optional[float] = None

        self._tf_broadcaster = None
        if bool(self.get_parameter("publish_tf").value):
            self._tf_broadcaster = StaticTransformBroadcaster(self)
            self._publish_transform()
            self.get_logger().warning(
                "[g1_lidar] publish_tf=true with mount_xyz/mount_rpy defaults of "
                "zero: extrinsics are NOT calibrated. Measure the MID-360 pose "
                "before trusting any transformed cloud."
            )

        self.get_logger().info(
            f"[g1_lidar] READ-ONLY: {self.cloud_topic} -> "
            f"{self.output_cloud_topic if self.publish_cloud else '(disabled)'} | "
            f"status={self.status_topic if self.publish_status else '(disabled)'} | "
            f"self_filter r={self.self_radius:.2f}m z=±{self.self_z_half:.2f}m | "
            f"range=[{self.min_range:.2f}, {self.max_range:.2f}]m | "
            f"tf={bool(self.get_parameter('publish_tf').value)}"
        )

    def _publish_transform(self) -> None:
        if self._tf_broadcaster is None:
            return
        parent = str(self.get_parameter("parent_frame").value)
        mount_xyz = [float(v) for v in self.get_parameter("mount_xyz").value]
        mount_rpy = [float(v) for v in self.get_parameter("mount_rpy").value]
        if len(mount_xyz) != 3 or len(mount_rpy) != 3:
            self.get_logger().error("mount_xyz and mount_rpy must each have 3 elements")
            return
        quat = rpy_to_quaternion(*mount_rpy)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = self.frame_id
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = mount_xyz
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = quat
        self._tf_broadcaster.sendTransform([t])

    def _on_imu(self, msg: Imu) -> None:
        self.imu_received += 1
        self.last_imu_stamp = _stamp_seconds(msg.header.stamp)

    def _on_cloud(self, msg: PointCloud2) -> None:
        parsed = _parse_cloud(msg, self)
        if parsed is None:
            return
        now_mono = time.monotonic()
        if self._last_frame_monotonic is not None:
            dt = now_mono - self._last_frame_monotonic
            if dt > 0:
                self._rate_hz = 1.0 / dt
        self._last_frame_monotonic = now_mono
        self.frames_received += 1
        stamp = _stamp_seconds(msg.header.stamp)
        self.last_frame_stamp = stamp

        if self._cloud_pub is not None:
            out = PointCloud2()
            out.header = parsed["header"]
            out.fields = parsed["fields"]
            out.point_step = parsed["point_step"]
            out.height = 1
            out.width = int(parsed["keep"].sum())
            out.row_step = out.width * out.point_step
            out.is_dense = False  # filtered cloud is not a full regular grid
            out.data = array.array(
                "B",
                filter_rows(bytes(msg.data), out.point_step, parsed["keep"]),
            )
            self._cloud_pub.publish(out)
            self.frames_published += 1

        status = {
            "state": "ok",
            "frame_id": msg.header.frame_id,
            "stamp": stamp,
            "age_s": None if stamp is None else _age_seconds(stamp),
            "rate_hz": None if self._rate_hz is None else round(self._rate_hz, 2),
            "frames_received": self.frames_received,
            "frames_published": self.frames_published,
            "imu_received": self.imu_received,
            "filter": parsed["filter"],
            "summary": parsed["summary"],
            "self_filter": {
                "radius_m": self.self_radius,
                "z_half_m": self.self_z_half,
            },
            "range_m": {"min": self.min_range, "max": self.max_range},
        }
        self.last_status = status
        if self._status_pub is not None and (
            now_mono - self._last_status_pub_monotonic >= self.status_period_s
        ):
            self._last_status_pub_monotonic = now_mono
            out_status = String()
            out_status.data = json.dumps(status, sort_keys=True)
            self._status_pub.publish(out_status)

    def shutdown(self) -> None:
        """Release subscribers/publishers (no hardware resources to close)."""
        self.destroy_subscription(self._cloud_sub)
        self.destroy_subscription(self._imu_sub)
        if self._cloud_pub is not None:
            self.destroy_publisher(self._cloud_pub)
        if self._status_pub is not None:
            self.destroy_publisher(self._status_pub)


def _stamp_seconds(stamp: Any) -> Optional[float]:
    """ROS ``builtin_interfaces/Time`` -> float seconds, or ``None``."""
    try:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9
    except (AttributeError, TypeError, ValueError):
        return None


def _age_seconds(stamp: float) -> Optional[float]:
    """Age of a ROS stamp against wall clock, or ``None`` when meaningless."""
    age = time.time() - stamp
    if not math.isfinite(age) or age < -1.0 or age > 1e6:
        return None
    return round(age, 3)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--cloud-topic", default=None, help="override input cloud topic")
    parser.add_argument("--status-period", type=float, default=None, help="status period, s")
    args, ros_args = parser.parse_known_args(argv)

    overrides: List[Parameter] = []
    if args.cloud_topic:
        overrides.append(Parameter("cloud_topic", value=args.cloud_topic))
    if args.status_period is not None:
        overrides.append(Parameter("status_period_s", value=float(args.status_period)))

    rclpy.init(args=ros_args)
    node = G1LidarNode(parameter_overrides=overrides or None)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
