"""Simulation-side launch: MuJoCo G1 -> RViz2 -> MoveIt2.

Brings up everything that lives on the ROS 2 side of the simulator:

* ``robot_state_publisher`` -- the G1 model, meshes resolved to absolute paths
* ``g1_state_bridge.py``    -- DDS ``rt/lowstate`` -> ``/joint_states``
* ``g1_trajectory.py``      -- FollowJointTrajectory -> DDS ``rt/arm_sdk``
* ``rviz2``                 -- optional, with ``g1.rviz``

The MuJoCo side is *not* started here; run ``unitree_mujoco`` separately with
``robot: "g1"`` and the same domain id / interface.

    ros2 launch moveit2/g1.launch.py
    ros2 launch moveit2/g1.launch.py dof:=23 rviz:=false
"""

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parent
DEFAULT_URDF = WORKSPACE / "unitree_ros/robots/g1_description/g1_29dof_rev_1_0.urdf"
RVIZ_CONFIG = HERE / "g1.rviz"

LAUNCH_ARGS = (
    ("dof", "29", "Degrees of freedom: 23 or 29"),
    ("domain_id", "1", "DDS domain id shared with MuJoCo"),
    ("interface", "lo", "DDS network interface"),
    ("state_topic", "/lowstate", "unitree_hg/LowState topic"),
    ("arm_sdk_topic", "/arm_sdk", "unitree_hg/LowCmd topic for the arms"),
    ("trajectory_topic", "/g1_arm_trajectory", "trajectory_msgs/JointTrajectory input"),
    ("rviz", "true", "start RViz2"),
    ("urdf", str(DEFAULT_URDF), "G1 URDF to publish"),
    ("max_velocity", "0.5", "per-joint slew limit for the arm executor, rad/s"),
    ("weight_rate", "0.5", "arm_sdk hand-over ramp, 1/s"),
    ("auto_release_after", "5.0", "release the arms after N s without a goal (0 disables)"),
    ("max_excursion", "0.6", "max rad any joint may travel from its current pose"),
    ("max_plan_velocity", "0.6", "max implied rad/s in an accepted trajectory"),
)


def load_robot_description(urdf_path: str | Path) -> str:
    """Read the URDF and make every relative mesh path absolute.

    ``robot_description`` is handed to the resource retriever as a string, which
    has no notion of "the directory the URDF came from". Relative
    ``meshes/xyz.STL`` references therefore only resolve if we rewrite them.
    """
    path = Path(urdf_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"URDF not found: {path}")
    root = ET.parse(path).getroot()
    mesh_dir = path.parent
    rewritten = 0
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename")
        if not filename or filename.startswith(("package://", "file://", "/")):
            continue
        mesh.set("filename", (mesh_dir / filename).as_uri())
        rewritten += 1
    print(f"[g1.launch] {path.name}: {rewritten} mesh paths resolved")
    return ET.tostring(root, encoding="unicode")


def _python(script: str) -> list[str]:
    return [sys.executable or "python3", str(HERE / script)]


def _launch_setup(context: LaunchContext) -> list:
    """Build the nodes once the substitutions have been resolved."""
    arg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in LAUNCH_ARGS}

    robot_description = load_robot_description(arg["urdf"])
    child_env = {**os.environ, "ROS_DOMAIN_ID": str(arg["domain_id"])}

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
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
            "--max-velocity", arg["max_velocity"],
            "--weight-rate", arg["weight_rate"],
            "--auto-release-after", arg["auto_release_after"],
            "--max-excursion", arg["max_excursion"],
            "--max-plan-velocity", arg["max_plan_velocity"],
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

    return [robot_state_publisher, state_bridge, trajectory_executor, rviz_node]


def generate_launch_description() -> LaunchDescription:
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=desc)
        for name, default, desc in LAUNCH_ARGS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch_setup)])
