"""Offline MoveIt planning stack with the measured table and bottle.

This is deliberately **not** ``g1_moveit.launch.py``: it starts no state bridge,
no hand bridge and no trajectory executor, so nothing can publish ``/arm_sdk``.
It also refuses to run on ROS_DOMAIN_ID 0 and must be launched on an isolated
domain, e.g.::

    ROS_DOMAIN_ID=77 CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>\\
      <NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>' \\
      ros2 launch g1_moveit g1_plan.launch.py

The current-robot state is the saved fixture (tools/fixtures/current_pose.json +
current_hands.json).  ``right_hand:=open`` (the default) publishes the planning
assumption used by the original grasp plan; ``right_hand:=real`` publishes the
measured, closed right hand, which is required for planning the closed-hand
approach to the pre-grasp pose.  tools/moveit_plan_state.py also adds the
measured table and bottle collision objects to the planning scene.
"""

from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
SRC = PKG.parent
IN_SOURCE_TREE = SRC.name == "src"

if IN_SOURCE_TREE:
    sys.path.insert(0, str(SRC))
from g1_moveit import model  # noqa: E402

# Reuse the already-tested MoveIt parameter assembly from g1_moveit.launch.py.
_spec = importlib.util.spec_from_file_location(
    "g1_moveit_full_launch", HERE / "g1_moveit.launch.py"
)
_full = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_full)

WORKSPACE = _full.WORKSPACE
RVIZ_CONFIG = PKG / "rviz" / "g1_plan.rviz"
PLAN_STATE = WORKSPACE / "tools" / "moveit_plan_state.py"

LAUNCH_ARGS = (
    ("rviz", "true", "start RViz2 with the right_arm planning display and scene geometry"),
    ("urdf", str(_full.URDF), "G1 URDF to publish"),
    ("right_hand", "open",
     "right hand state in /joint_states: open (planning assumption) or real (measured closed)"),
)


def _launch_setup(context: LaunchContext) -> list:
    arg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in LAUNCH_ARGS}

    domain = os.environ.get("ROS_DOMAIN_ID", "0")
    if domain in ("", "0"):
        raise RuntimeError(
            "g1_plan.launch.py is an OFFLINE planning stack and refuses to run on "
            "ROS_DOMAIN_ID=0 (the real robot). Use an isolated domain such as "
            "ROS_DOMAIN_ID=77."
        )

    robot_description = model.load_robot_description(arg["urdf"])
    params = _full.build_move_group_parameters(Path(arg["urdf"]))

    env = {**os.environ}
    src = str(SRC) if IN_SOURCE_TREE else ""
    env["PYTHONPATH"] = os.pathsep.join(p for p in (src, os.environ.get("PYTHONPATH", "")) if p)

    actions: list = []
    actions.append(LogInfo(
        msg=(f"[g1_plan] OFFLINE planning on ROS_DOMAIN_ID={domain}: "
             "no state bridge, no hand bridge, no /arm_sdk executor")
    ))
    actions.append(Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": False,
            "publish_frequency": 100.0,
            "ignore_timestamp": True,
        }],
    ))
    actions.append(ExecuteProcess(
        cmd=[sys.executable, str(PLAN_STATE), "--right-hand", arg["right_hand"]],
        output="screen",
        emulate_tty=True,
        env=env,
    ))
    actions.append(Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[params, {"use_sim_time": False}],
    ))
    actions.append(Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(RVIZ_CONFIG)],
        parameters=[params, {"use_sim_time": False}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
    ))
    return actions


def generate_launch_description() -> LaunchDescription:
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=desc)
        for name, default, desc in LAUNCH_ARGS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch_setup)])
