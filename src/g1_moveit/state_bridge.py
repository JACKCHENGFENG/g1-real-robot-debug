"""Bridge Unitree G1 low state into the ROS 2 / MoveIt2 world.

``unitree_hg/LowState`` arrives over DDS (``rt/lowstate``) at up to 500 Hz and
carries 29 or 35 motor slots. MoveIt2 wants ``sensor_msgs/JointState`` keyed by
*URDF joint name*. This node does that translation and nothing else.

Why it exists: there is no ros2_control hardware interface for the G1 here, so
``robot_state_publisher`` and MoveIt2 have no idea where the robot is until
something republishes the DDS state under the model's joint names.

Run it::

    ros2 run g1_moveit state_bridge --ros-args -p dof:=29
    # or straight from the checkout, no build:
    PYTHONPATH=src python3 -m g1_moveit.state_bridge --dof 29

The pure conversion helpers (``active_indices``, ``build_joint_state``) are
plain functions so they can be tested without a robot, a clock or a spin loop.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

# The 29-DoF G1 motor order, as used by unitree_hg/LowCmd and /LowState.
URDF_JOINT_NAMES: Tuple[str, ...] = (
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
)

NUM_G1_MOTORS = 29
MOTOR_ARRAY_SIZE = 35  # unitree_hg fixed-size arrays

# A 23-DoF G1 has no waist roll/pitch and no wrist pitch/yaw on either arm:
# 12 leg + waist_yaw + (shoulder x3 + elbow + wrist_roll) x 2 = 23.
DOF_23_INDICES: Tuple[int, ...] = tuple(range(0, 13)) + tuple(range(15, 20)) + tuple(range(22, 27))
DOF_29_INDICES: Tuple[int, ...] = tuple(range(0, NUM_G1_MOTORS))

DEFAULT_STATE_TOPIC = "/lowstate"
DEFAULT_JOINT_STATE_TOPIC = "/joint_states"
DEFAULT_IMU_TOPIC = "/imu/data"


@dataclass
class JointStateSample:
    """Plain-data form of one ``sensor_msgs/JointState`` we intend to publish."""

    names: List[str] = field(default_factory=list)
    position: np.ndarray = field(default_factory=lambda: np.zeros(0))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(0))
    effort: np.ndarray = field(default_factory=lambda: np.zeros(0))

    def __len__(self) -> int:
        return len(self.names)


@dataclass
class ImuSample:
    """Plain-data form of one ``sensor_msgs/Imu``."""

    quaternion: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    gyroscope: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    accelerometer: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)


# --------------------------------------------------------------------------
# Pure helpers
# --------------------------------------------------------------------------

def active_indices(dof: int = NUM_G1_MOTORS) -> Tuple[int, ...]:
    """Motor indices that exist on a G1 with ``dof`` degrees of freedom."""
    if dof == 23:
        return DOF_23_INDICES
    if dof == 29:
        return DOF_29_INDICES
    raise ValueError(f"dof must be 23 or 29, got {dof!r}")


def active_joint_names(dof: int = NUM_G1_MOTORS) -> List[str]:
    """URDF joint names for the given DoF, in motor order."""
    return [URDF_JOINT_NAMES[i] for i in active_indices(dof)]


def build_joint_state(
    motor_q: Sequence[float],
    motor_dq: Optional[Sequence[float]] = None,
    motor_tau: Optional[Sequence[float]] = None,
    dof: int = NUM_G1_MOTORS,
) -> JointStateSample:
    """Convert raw motor arrays into a named ``JointState`` payload.

    ``motor_q`` may be any sequence with at least ``max(active_indices(dof))+1``
    entries, which lets the same code handle the 35-slot hg array.
    """
    indices = active_indices(dof)
    names = [URDF_JOINT_NAMES[i] for i in indices]
    q = np.asarray(motor_q, dtype=float)
    if q.size < max(indices) + 1:
        raise ValueError(
            f"expected at least {max(indices) + 1} motor slots, got {q.size}"
        )
    dq = np.zeros(len(indices)) if motor_dq is None else np.asarray(motor_dq, dtype=float)[list(indices)]
    tau = (
        np.zeros(len(indices))
        if motor_tau is None
        else np.asarray(motor_tau, dtype=float)[list(indices)]
    )
    return JointStateSample(
        names=names,
        position=np.asarray([q[i] for i in indices], dtype=float),
        velocity=np.asarray(dq, dtype=float),
        effort=np.asarray(tau, dtype=float),
    )


def build_imu(motor_state_msg) -> ImuSample:
    """Extract the IMU block; missing fields degrade to identity/zero."""
    imu = getattr(motor_state_msg, "imu_state", None)
    if imu is None:
        return ImuSample()
    quat = tuple(float(v) for v in getattr(imu, "quaternion", (1.0, 0.0, 0.0, 0.0)))
    gyro = tuple(float(v) for v in getattr(imu, "gyroscope", (0.0, 0.0, 0.0)))
    acc = tuple(float(v) for v in getattr(imu, "accelerometer", (0.0, 0.0, 0.0)))
    rpy = tuple(float(v) for v in getattr(imu, "rpy", (0.0, 0.0, 0.0)))
    if len(quat) != 4:
        quat = (1.0, 0.0, 0.0, 0.0)
    return ImuSample(
        quaternion=quat,  # type: ignore[arg-type]
        gyroscope=gyro,  # type: ignore[arg-type]
        accelerometer=acc,  # type: ignore[arg-type]
        rpy=rpy,  # type: ignore[arg-type]
    )


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """ROS-order (x, y, z, w) quaternion from fixed-axis roll/pitch/yaw."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


# --------------------------------------------------------------------------
# ROS 2 node
# --------------------------------------------------------------------------

def _ros_imports():
    """Import ROS 2 lazily so the pure helpers stay importable everywhere."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, JointState
    from unitree_hg.msg import LowState

    return rclpy, Node, QoSProfile, HistoryPolicy, ReliabilityPolicy, JointState, Imu, LowState


class G1StateBridgeBase:  # replaced at runtime by the rclpy Node subclass
    """Placeholder so type checkers and imports behave without ROS present."""


def make_node_class():
    """Build the node class on first use (keeps module import ROS-free)."""
    rclpy, Node, QoSProfile, HistoryPolicy, ReliabilityPolicy, JointState, Imu, LowState = _ros_imports()

    class G1StateBridge(Node):
        """Publishes ``/joint_states`` (and ``/imu/data``) from G1 low state."""

        def __init__(self, **kwargs) -> None:
            super().__init__("g1_state_bridge", **kwargs)
            self.declare_parameter("dof", NUM_G1_MOTORS)
            self.declare_parameter("state_topic", DEFAULT_STATE_TOPIC)
            self.declare_parameter("joint_states_topic", DEFAULT_JOINT_STATE_TOPIC)
            self.declare_parameter("imu_topic", DEFAULT_IMU_TOPIC)
            self.declare_parameter("publish_imu", True)
            self.declare_parameter("use_imu_rpy", False)
            self.declare_parameter("stale_timeout", 1.0)

            self.dof = int(self.get_parameter("dof").value)
            self.state_topic = str(self.get_parameter("state_topic").value)
            self.js_topic = str(self.get_parameter("joint_states_topic").value)
            self.imu_topic = str(self.get_parameter("imu_topic").value)
            self.publish_imu = bool(self.get_parameter("publish_imu").value)
            self.use_imu_rpy = bool(self.get_parameter("use_imu_rpy").value)
            self.stale_timeout = float(self.get_parameter("stale_timeout").value)

            self.indices = active_indices(self.dof)
            self.names = active_joint_names(self.dof)

            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
            )

            self.js_pub = self.create_publisher(JointState, self.js_topic, qos)
            self.imu_pub = (
                self.create_publisher(Imu, self.imu_topic, qos) if self.publish_imu else None
            )
            self.sub = self.create_subscription(LowState, self.state_topic, self._on_low_state, qos)

            self.samples = 0
            self.last_state_time: Optional[float] = None
            self._stale_warned = False
            self.create_timer(0.5, self._check_stale)

            self.get_logger().info(
                f"bridging {self.state_topic} -> {self.js_topic} "
                f"({self.dof} DoF, {len(self.names)} joints)"
                + (f", imu -> {self.imu_topic}" if self.imu_pub else "")
            )

        # -- callbacks -----------------------------------------------------

        def _on_low_state(self, msg) -> None:
            now = self.get_clock().now()
            self.last_state_time = now.nanoseconds / 1e9
            self._stale_warned = False

            q = [float(m.q) for m in msg.motor_state]
            dq = [float(m.dq) for m in msg.motor_state]
            tau = [float(m.tau_est) for m in msg.motor_state]
            sample = build_joint_state(q, dq, tau, dof=self.dof)

            js = JointState()
            js.header.stamp = now.to_msg()
            js.name = list(sample.names)
            js.position = [float(v) for v in sample.position]
            js.velocity = [float(v) for v in sample.velocity]
            js.effort = [float(v) for v in sample.effort]
            self.js_pub.publish(js)

            if self.imu_pub is not None:
                self.imu_pub.publish(self._build_imu_msg(msg, now.to_msg()))

            self.samples += 1

        def _build_imu_msg(self, msg, stamp):
            imu_msg = Imu()
            imu_msg.header.stamp = stamp
            imu_msg.header.frame_id = "imu_link"
            sample = build_imu(msg)
            if self.use_imu_rpy:
                x, y, z, w = rpy_to_quaternion(*sample.rpy)
            else:
                x, y, z, w = sample.quaternion
            imu_msg.orientation.x = float(x)
            imu_msg.orientation.y = float(y)
            imu_msg.orientation.z = float(z)
            imu_msg.orientation.w = float(w)
            imu_msg.angular_velocity.x = float(sample.gyroscope[0])
            imu_msg.angular_velocity.y = float(sample.gyroscope[1])
            imu_msg.angular_velocity.z = float(sample.gyroscope[2])
            imu_msg.linear_acceleration.x = float(sample.accelerometer[0])
            imu_msg.linear_acceleration.y = float(sample.accelerometer[1])
            imu_msg.linear_acceleration.z = float(sample.accelerometer[2])
            return imu_msg

        def _check_stale(self) -> None:
            if self.last_state_time is None or self._stale_warned:
                return
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self.last_state_time > self.stale_timeout:
                self._stale_warned = True
                self.get_logger().warn(
                    f"no {self.state_topic} for {now - self.last_state_time:.2f}s "
                    f"-- is the robot or simulator running, and is RMW_IMPLEMENTATION "
                    f"set to rmw_cyclonedds_cpp?"
                )

    return G1StateBridge


G1StateBridge = None  # populated by get_node_class() for callers that want it


def get_node_class():
    global G1StateBridge
    if G1StateBridge is None:
        G1StateBridge = make_node_class()
    return G1StateBridge


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--dof", type=int, choices=(23, 29), default=29)
    p.add_argument("--state-topic", default=DEFAULT_STATE_TOPIC)
    p.add_argument("--joint-states-topic", default=DEFAULT_JOINT_STATE_TOPIC)
    p.add_argument("--no-imu", action="store_true")
    p.add_argument("--print-once", action="store_true", help="print the joint name map and exit")
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.print_once:
        for i, name in zip(active_indices(args.dof), active_joint_names(args.dof)):
            print(f"{i:2d}  {name}")
        return 0

    rclpy = _ros_imports()[0]
    node_class = get_node_class()
    rclpy.init()
    # Overrides at construction time: the node reads its parameters in
    # __init__, so setting them afterwards would change nothing.
    overrides = [
        _make_param("dof", args.dof),
        _make_param("state_topic", args.state_topic),
        _make_param("joint_states_topic", args.joint_states_topic),
        _make_param("publish_imu", not args.no_imu),
    ]
    node = node_class(parameter_overrides=overrides)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def _make_param(name: str, value):
    from rclpy.parameter import Parameter

    return Parameter(name, value=value)


if __name__ == "__main__":
    sys.exit(main())
