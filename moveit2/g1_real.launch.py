"""Real-robot launch: G1 on the network -> ROS 2 -> MoveIt2.

Same node graph as ``g1.launch.py``, but the defaults point at hardware and the
safety parameters are tightened. This launches nothing that moves the robot by
itself: the arms only move once a trajectory arrives *and* the ``/arm_sdk``
weight has ramped in.

Differences from the simulation launch:

==========================  =============  ================
parameter                   g1.launch.py   g1_real.launch.py
==========================  =============  ================
``domain_id``               1              0
``interface``               lo             eth0
``max_velocity``            0.5 rad/s      0.3 rad/s
``weight_rate``             0.5 /s         0.25 /s  (4 s hand-over)
``auto_release_after``      5 s            2 s
==========================  =============  ================

    ip link show eth0                       # confirm the NIC first
    ros2 launch moveit2/g1_real.launch.py
    ros2 launch moveit2/g1_real.launch.py interface:=enp3s0 dof:=23
"""

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parent
DEFAULT_URDF = WORKSPACE / "unitree_ros/robots/g1_description/g1_29dof_rev_1_0.urdf"
RVIZ_CONFIG = HERE / "g1.rviz"

LAUNCH_ARGS = (
    ("dof", "29", "Degrees of freedom: 23 or 29"),
    ("domain_id", "0", "DDS domain id of the robot"),
    ("interface", "eth0", "NIC connected to the robot"),
    ("state_topic", "/lowstate", "unitree_hg/LowState topic"),
    ("arm_sdk_topic", "/arm_sdk", "unitree_hg/LowCmd topic for the arms"),
    ("trajectory_topic", "/g1_arm_trajectory", "trajectory_msgs/JointTrajectory input"),
    ("rate_hz", "500.0", "publish rate on /arm_sdk"),
    ("max_velocity", "0.3", "per-joint slew limit, rad/s"),
    ("weight_rate", "0.25", "arm_sdk hand-over ramp, 1/s"),
    ("auto_release_after", "2.0", "release the arms after N s without a goal"),
    ("rviz", "true", "start RViz2"),
    ("urdf", str(DEFAULT_URDF), "G1 URDF to publish"),
)


def load_robot_description(urdf_path: str | Path) -> str:
    """Read the URDF and make every relative mesh path absolute."""
    path = Path(urdf_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"URDF not found: {path}")
    root = ET.parse(path).getroot()
    mesh_dir = path.parent
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename")
        if not filename or filename.startswith(("package://", "file://", "/")):
            continue
        mesh.set("filename", (mesh_dir / filename).as_uri())
    return ET.tostring(root, encoding="unicode")


def _python(script: str) -> list[str]:
    return [sys.executable or "python3", str(HERE / script)]


def _launch_setup(context: LaunchContext) -> list:
    arg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in LAUNCH_ARGS}
    domain_id = str(arg["domain_id"])
    child_env = {**os.environ, "ROS_DOMAIN_ID": domain_id}

    banner = LogInfo(
        msg=(
            "\n"
            "=========================================================\n"
            " G1 REAL ROBOT\n"
            f"   interface   : {arg['interface']}\n"
            f"   domain id   : {domain_id}\n"
            f"   DoF         : {arg['dof']}\n"
            f"   slew limit  : {arg['max_velocity']} rad/s\n"
            f"   hand-over   : {arg['weight_rate']} /s\n"
            " Make sure the robot is standing and the arms are clear.\n"
            " The arms stay limp until a trajectory arrives.\n"
            "========================================================="
        )
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": load_robot_description(arg["urdf"]),
                "use_sim_time": False,
                "publish_frequency": 100.0,
                "ignore_timestamp": True,
            }
        ],
    )

    state_bridge = ExecuteProcess(
        cmd=_python("g1_state_bridge.py")
        + [
            "--dof", arg["dof"],
            "--state-topic", arg["state_topic"],
            "--joint-states-topic", "/joint_states",
        ],
        output="screen",
        emulate_tty=True,
        env=child_env,
    )

    trajectory_executor = ExecuteProcess(
        cmd=_python("g1_trajectory.py")
        + [
            "--dof", arg["dof"],
            "--trajectory-topic", arg["trajectory_topic"],
            "--arm-sdk-topic", arg["arm_sdk_topic"],
            "--rate-hz", arg["rate_hz"],
            "--max-velocity", arg["max_velocity"],
            "--weight-rate", arg["weight_rate"],
            "--auto-release-after", arg["auto_release_after"],
        ],
        output="screen",
        emulate_tty=True,
        env=child_env,
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(RVIZ_CONFIG)],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return [banner, robot_state_publisher, state_bridge, trajectory_executor, rviz_node]


def generate_launch_description() -> LaunchDescription:
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=desc)
        for name, default, desc in LAUNCH_ARGS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch_setup)])
