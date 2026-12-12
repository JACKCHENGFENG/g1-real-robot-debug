"""``g1_camera`` node: teleimager JPEG stream -> ``sensor_msgs/Image``.

What it does
------------
1. Asks teleimager for its camera configuration (port 60000), falling back to
   the local ``config/camera.yaml`` when the robot is not reachable.
2. Opens one ZMQ ``SUB`` per enabled camera and keeps only the newest frame.
3. Decodes the JPEG, splits the binocular head frame into left/right, and
   publishes ``Image`` + ``CameraInfo`` pairs at a fixed rate.
4. Broadcasts the static transforms that tie the cameras to the robot model,
   so the images land in TF without any extra ``static_transform_publisher``.

Topics (defaults)
-----------------
=======================  ==========================================================
``/camera/head/left/image_raw``    head sensor, left half
``/camera/head/right/image_raw``   head sensor, right half
``/camera/head/image_raw``         head sensor, only when ``binocular:=false``
``/camera/<name>/image_raw``       any non-binocular camera (e.g. a wrist unit)
``/camera/<name>/camera_info``     matching ``CameraInfo``
=======================  ==========================================================

Nothing here writes to the robot: this node is read-only, and it is safe to
run alongside the arm stack.
"""

from __future__ import annotations

import argparse
import array
import math
import sys
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

from .frames import (
    camera_info_fields,
    decode_jpeg,
    optical_pose,
    split_binocular,
    to_message_payload,
)
from .source import (
    DEFAULT_CONFIG_PORT,
    CameraSpec,
    JpegSubscriber,
    fetch_camera_config,
    specs_from_config,
)

#: ``name, default, description`` -- kept flat so ``ros2 param`` is readable.
PARAMETERS: Tuple[Tuple[str, object, str], ...] = (
    ("host", "192.168.123.164", "robot address running teleimager"),
    ("config_port", DEFAULT_CONFIG_PORT, "teleimager configuration REP port"),
    ("use_remote_config", True, "ask teleimager for ports/shapes, else use this file"),
    ("rate_hz", 30.0, "publish rate (frames newer than the last tick are used)"),
    ("publish_tf", True, "broadcast static transforms for each camera"),
    ("parent_frame", "head_link", "URDF link the head camera is mounted on"),
    ("mount_xyz", [0.0, 0.0, 0.0], "head camera body origin in parent_frame"),
    ("mount_rpy", [0.0, 0.0, 0.0], "head camera body orientation in parent_frame"),
    ("baseline", 0.06, "stereo baseline of the head unit, metres"),
    ("head_enabled", True, "subscribe to the head camera"),
    ("head_zmq_port", 55555, "head camera ZMQ port when not using remote config"),
    ("head_width", 1280, "head frame width (both sensors side by side)"),
    ("head_height", 480, "head frame height"),
    ("head_binocular", True, "head frame is two sensors side by side"),
    ("left_wrist_enabled", False, "subscribe to the left wrist camera"),
    ("left_wrist_zmq_port", 55556, "left wrist ZMQ port"),
    ("left_wrist_width", 640, "left wrist frame width"),
    ("left_wrist_height", 480, "left wrist frame height"),
    ("right_wrist_enabled", False, "subscribe to the right wrist camera"),
    ("right_wrist_zmq_port", 55557, "right wrist ZMQ port"),
    ("right_wrist_width", 640, "right wrist frame width"),
    ("right_wrist_height", 480, "right wrist frame height"),
    ("intrinsics.fx", 0.0, "shared focal length; 0 = uncalibrated"),
    ("intrinsics.fy", 0.0, "vertical focal length; 0 = follow fx"),
    ("intrinsics.cx", 0.0, "principal point x; 0 = image centre"),
    ("intrinsics.cy", 0.0, "principal point y; 0 = image centre"),
)


class CameraStream:
    """One ZMQ stream plus the publishers that mirror it into ROS."""

    def __init__(self, node: "G1CameraNode", spec: CameraSpec) -> None:
        self.node = node
        self.spec = spec
        self.subscriber = JpegSubscriber(node.host, spec.zmq_port, name=spec.name)
        self.publishers: Dict[str, any] = {}
        self.info_publishers: Dict[str, any] = {}
        self.frame_ids: Dict[str, str] = {}
        self.shapes: Dict[str, Tuple[int, int]] = {}

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,  # a stale frame is worse than no frame
        )

        if spec.binocular:
            for side in ("left", "right"):
                topic = f"/camera/{spec.name}/{side}/image_raw"
                self.publishers[side] = node.create_publisher(Image, topic, qos)
                self.info_publishers[side] = node.create_publisher(
                    CameraInfo, f"/camera/{spec.name}/{side}/camera_info", qos
                )
                self.frame_ids[side] = f"camera_{spec.name}_{side}_optical_frame"
                self.shapes[side] = (spec.width // 2, spec.height)
        else:
            topic = f"/camera/{spec.name}/image_raw"
            self.publishers["mono"] = node.create_publisher(Image, topic, qos)
            self.info_publishers["mono"] = node.create_publisher(
                CameraInfo, f"/camera/{spec.name}/camera_info", qos
            )
            self.frame_ids["mono"] = f"camera_{spec.name}_optical_frame"
            self.shapes["mono"] = (spec.width, spec.height)

    def start(self) -> bool:
        return self.subscriber.start()

    def stop(self) -> None:
        self.subscriber.stop()

    def publish(self, stamp) -> int:
        """Decode and publish the newest frame. Returns how many images went out."""
        data = self.subscriber.latest()
        if not data:
            return 0
        try:
            frame = decode_jpeg(data)
        except ValueError as exc:
            self.node.get_logger().warning(
                f"[{self.spec.name}] {exc}", throttle_duration_sec=5.0
            )
            return 0

        if self.spec.binocular:
            halves = dict(zip(("left", "right"), split_binocular(frame)))
        else:
            halves = {"mono": frame}

        sent = 0
        for key, image in halves.items():
            payload, height, width = to_message_payload(image)
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_ids[key]
            msg.height = height
            msg.width = width
            msg.encoding = "bgr8"
            msg.is_bigendian = 0
            msg.step = width * 3
            # rclpy types Image.data as array.array("B"). Assigning a
            # ``bytes`` object makes it convert element by element in Python:
            # measured at 107 ms for one 640x480 frame (an 8.6 MB/s ceiling
            # that burned a whole core and capped the stream at 8.6 fps).
            # array("B", <bytes>) is a single C-level memcpy, after which
            # publish() costs ~1.1 ms (819 MB/s measured).
            msg.data = array.array("B", payload)
            self.publishers[key].publish(msg)

            info = self.node.camera_info(self.frame_ids[key], width, height)
            info.header.stamp = stamp
            self.info_publishers[key].publish(info)
            sent += 1
        return sent


class G1CameraNode(Node):
    def __init__(self, parameter_overrides: Optional[List] = None) -> None:
        # `automatically_declare_parameters_from_overrides` avoids a nasty
        # startup crash: ROS 2 parses `-p rate_hz:=60` as an INTEGER, and
        # declaring that name as a DOUBLE raises InvalidParameterTypeException
        # before the node ever runs. Declaring from the override keeps the
        # value the operator actually typed, and every read below casts
        # explicitly (float()/int()/bool()), so either literal works.
        super().__init__(
            "g1_camera",
            parameter_overrides=parameter_overrides,
            automatically_declare_parameters_from_overrides=True,
        )
        for name, default, _description in PARAMETERS:
            if not self.has_parameter(name):
                self.declare_parameter(name, default)

        self.host: str = str(self.get_parameter("host").value)
        self._streams: List[CameraStream] = []
        self._cached_specs: Optional[List[CameraSpec]] = None
        self._tf_broadcaster = (
            StaticTransformBroadcaster(self) if bool(self.get_parameter("publish_tf").value) else None
        )
        self._calibrated = self._intrinsics()
        if self._calibrated is None:
            self.get_logger().warning(
                "no intrinsics configured: CameraInfo will be published with zero "
                "matrices. Fill in config/camera.yaml (or set intrinsics.fx) after "
                "calibrating if you need projections or point clouds."
            )

        for spec in self._specs():
            stream = CameraStream(self, spec)
            if not stream.start():
                self.get_logger().error(
                    f"could not open ZMQ subscriber for {spec.name} on port {spec.zmq_port}"
                )
                continue
            self._streams.append(stream)
            self.get_logger().info(
                f"{spec.name}: tcp://{self.host}:{spec.zmq_port} "
                f"{spec.width}x{spec.height} binocular={spec.binocular}"
            )

        if not self._streams:
            self.get_logger().error("no camera streams enabled; nothing will be published")
            return

        self._publish_transforms()

        rate = float(self.get_parameter("rate_hz").value)
        self._timer = self.create_timer(1.0 / max(rate, 1.0), self._tick)

    # -- setup helpers -----------------------------------------------------
    def _intrinsics(self) -> Optional[dict]:
        fx = float(self.get_parameter("intrinsics.fx").value)
        if fx <= 0.0:
            return None
        fy = float(self.get_parameter("intrinsics.fy").value) or fx
        cx = float(self.get_parameter("intrinsics.cx").value) or None
        cy = float(self.get_parameter("intrinsics.cy").value) or None
        intrinsics = {"fx": fx, "fy": fy}
        if cx is not None:
            intrinsics["cx"] = cx
        if cy is not None:
            intrinsics["cy"] = cy
        return intrinsics

    def camera_info(self, frame_id: str, width: int, height: int) -> CameraInfo:
        fields = camera_info_fields(width, height, self._calibrated)
        msg = CameraInfo()
        msg.header.frame_id = frame_id
        msg.width = fields["width"]
        msg.height = fields["height"]
        msg.distortion_model = "plumb_bob"
        msg.d = [float(v) for v in fields["d"]]
        msg.k = [float(v) for v in fields["k"]]
        msg.r = [float(v) for v in fields["r"]]
        msg.p = [float(v) for v in fields["p"]]
        return msg

    def _local_defaults(self) -> Dict[str, CameraSpec]:
        return {
            "head": CameraSpec(
                name="head",
                zmq_port=int(self.get_parameter("head_zmq_port").value),
                width=int(self.get_parameter("head_width").value),
                height=int(self.get_parameter("head_height").value),
                binocular=bool(self.get_parameter("head_binocular").value),
                enabled=bool(self.get_parameter("head_enabled").value),
            ),
            "left_wrist": CameraSpec(
                name="left_wrist",
                zmq_port=int(self.get_parameter("left_wrist_zmq_port").value),
                width=int(self.get_parameter("left_wrist_width").value),
                height=int(self.get_parameter("left_wrist_height").value),
                enabled=bool(self.get_parameter("left_wrist_enabled").value),
            ),
            "right_wrist": CameraSpec(
                name="right_wrist",
                zmq_port=int(self.get_parameter("right_wrist_zmq_port").value),
                width=int(self.get_parameter("right_wrist_width").value),
                height=int(self.get_parameter("right_wrist_height").value),
                enabled=bool(self.get_parameter("right_wrist_enabled").value),
            ),
        }

    def _specs(self) -> List[CameraSpec]:
        """Resolve the stream list once; remote lookup is a network round trip."""
        if self._cached_specs is not None:
            return self._cached_specs

        defaults = self._local_defaults()
        remote = None
        if bool(self.get_parameter("use_remote_config").value):
            remote = fetch_camera_config(
                self.host, int(self.get_parameter("config_port").value)
            )
            if remote is None:
                self.get_logger().warning(
                    f"teleimager did not answer on {self.host}:"
                    f"{self.get_parameter('config_port').value}; using local camera config"
                )
        specs = specs_from_config(remote, defaults)
        if remote is not None:
            # A camera disabled in this node's config stays disabled even if
            # the robot offers it: the operator's choice wins.
            for spec in specs:
                node_default = defaults.get(spec.name)
                if node_default is not None and not node_default.enabled:
                    spec.enabled = False
        self._cached_specs = [spec for spec in specs if spec.enabled]
        return self._cached_specs

    def _publish_transforms(self) -> None:
        if self._tf_broadcaster is None:
            return
        parent = str(self.get_parameter("parent_frame").value)
        mount_xyz = list(self.get_parameter("mount_xyz").value)
        mount_rpy = list(self.get_parameter("mount_rpy").value)
        baseline = float(self.get_parameter("baseline").value)
        stamp = self.get_clock().now().to_msg()

        transforms: List[TransformStamped] = []
        for spec in self._specs():
            # Body frame: x forward, y left, z up. The left sensor therefore
            # sits at +baseline/2 on y, the right one at -baseline/2.
            offsets = (
                {"left": (0.0, baseline / 2.0, 0.0), "right": (0.0, -baseline / 2.0, 0.0)}
                if spec.binocular
                else {"mono": (0.0, 0.0, 0.0)}
            )
            for key, offset in offsets.items():
                frame = (
                    f"camera_{spec.name}_{key}_optical_frame"
                    if spec.binocular and key != "mono"
                    else f"camera_{spec.name}_optical_frame"
                )
                translation, quaternion = optical_pose(mount_xyz, mount_rpy, offset)
                t = TransformStamped()
                t.header.stamp = stamp
                t.header.frame_id = parent
                t.child_frame_id = frame
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = translation
                t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = quaternion
                transforms.append(t)

        if transforms:
            self._tf_broadcaster.sendTransform(transforms)
            self.get_logger().info(
                "camera frames: " + ", ".join(t.child_frame_id for t in transforms)
            )

    # -- main loop ---------------------------------------------------------
    def _tick(self) -> None:
        stamp = self.get_clock().now().to_msg()
        published = 0
        for stream in self._streams:
            published += stream.publish(stamp)
            age = stream.subscriber.peek_age()
            if age > 5.0:
                # peek_age() is inf until the first frame, and "no frames for
                # infs" is not a sentence.
                silence = "no frames yet" if math.isinf(age) else f"no frames for {age:.1f}s"
                self.get_logger().warning(
                    f"[{stream.spec.name}] {silence} "
                    f"(received {stream.subscriber.stats.received})",
                    throttle_duration_sec=10.0,
                )

    def shutdown(self) -> None:
        for stream in self._streams:
            stream.stop()
        self._streams.clear()


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--host", default=None, help="override the robot address")
    parser.add_argument("--rate", type=float, default=None, help="publish rate, Hz")
    args, ros_args = parser.parse_known_args(argv)

    overrides = []
    if args.host:
        overrides.append(Parameter("host", value=args.host))
    if args.rate:
        overrides.append(Parameter("rate_hz", value=float(args.rate)))

    rclpy.init(args=ros_args)
    node = G1CameraNode(parameter_overrides=overrides or None)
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
