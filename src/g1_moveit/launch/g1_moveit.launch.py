"""Full stack: G1 in MuJoCo -> bridge -> MoveIt2 (move_group) -> /arm_sdk.

This is the launch you want when you actually plan and execute arm motions. It
is ``g1.launch.py`` (state bridge + trajectory executor) plus ``move_group``
loaded with the configuration in ``config/``:

    config/g1.srdf                 planning groups, named states, collision pairs
    config/kinematics.yaml         KDL for the two 7-DoF arms
    config/joint_limits.yaml       limits taken from the URDF
    config/moveit_controllers.yaml move_group -> /g1_arm_controller/...
    config/ompl_planning.yaml      RRTConnect and friends

    ros2 launch g1_moveit g1_moveit.launch.py
    ros2 launch g1_moveit g1_moveit.launch.py rviz:=false bridge:=false
"""

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# src/g1_moveit/launch/<this file>
HERE = Path(__file__).resolve().parent
PKG = HERE.parent  # src/g1_moveit when run from a checkout
SRC = PKG.parent  # src/ in a checkout, share/ when installed
IN_SOURCE_TREE = SRC.name == "src"  # "share" once installed by colcon

if IN_SOURCE_TREE:
    sys.path.insert(0, str(SRC))
from g1_moveit import model  # noqa: E402  (needs the path above)
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE as _SAFETY  # noqa: E402


def _workspace_root() -> Path:
    """The repository root, i.e. the directory that holds ``third_party/``.

    Running from a checkout this is found by walking up from the launch file.
    Running from an installed colcon overlay the URDF is not next to the
    package, so set ``G1_WS`` to the checkout root (or pass ``urdf:=``).
    """
    override = os.environ.get("G1_WS")
    if override:
        return Path(override).expanduser().resolve()
    for candidate in (SRC.parent, *SRC.parents):
        if (candidate / "third_party" / "unitree_ros").is_dir():
            return candidate
    raise RuntimeError(
        "cannot find the workspace root (the directory containing "
        "third_party/unitree_ros). Run the launch file from a checkout, or "
        "export G1_WS=/path/to/g1-real-robot-debug, or pass urdf:=/path/to/g1.urdf."
    )


WORKSPACE = _workspace_root()
CONFIG = PKG / "config"
URDF = WORKSPACE / "third_party/unitree_ros/robots/g1_description" / model.HAND_URDF
RVIZ_CONFIG = PKG / "rviz" / "g1_moveit.rviz"

LAUNCH_ARGS = (
    ("dof", "29", "Degrees of freedom: 23 or 29"),
    ("domain_id", "1", "DDS domain id shared with MuJoCo"),
    ("interface", "lo", "DDS network interface"),
    ("hand", "true", "start the Dex3 hand bridge"),
    ("hand_close_velocity", "0.5",
     "Dex3 finger closing speed, rad/s (opening stays at 1.0)"),
    ("hand_close_max_lead", "0.35",
     "Dex3 close contact limit: max rad the command may lead a blocked finger"),
    ("hand_grasp_hold_preload", "0.25",
     "Dex3 hold preload after grasp contact, rad beyond measured"),
    ("hand_close_thumb_delay", "0.0",
     "I-64: hold the thumb back this many seconds during a close so the "
     "fingers close first (0 keeps the simultaneous close)"),
    ("rviz", "true", "start RViz2 with the planning display"),
    ("bridge", "true", "also start the state bridge and trajectory executor"),
    ("max_velocity", str(_SAFETY.command_velocity_rad_s),
     "per-joint slew limit for the arm executor, rad/s"),
    ("weight_rate", str(_SAFETY.weight_rate_per_s),
     "arm_sdk hand-over ramp, 1/s"),
    ("auto_release_after", "5.0", "release the arms after N s without a goal"),
    ("max_excursion", str(_SAFETY.max_excursion_rad),
     "max rad any joint may travel from its current pose"),
    ("max_plan_velocity", str(_SAFETY.max_plan_velocity_rad_s),
     "max implied rad/s in an accepted trajectory"),
    ("handover_rest_tolerance", str(_SAFETY.handover_rest_tolerance_rad),
     "max rad arm-sdk joint may differ from rest before a fresh handover is refused"),
    ("gravity_ff", "false", "feed model gravity torque into motor_cmd[].tau (both arms)"),
    ("gravity_waist", "false", "with gravity_ff, also feed gravity torque at waist joints 12-14"),
    ("gravity_scale", "1.0", "scale in (0, 1] on the model gravity feed-forward"),
)


def load_urdf(urdf_path: Path = URDF) -> str:
    """URDF with relative mesh paths rewritten to absolute file:// URIs."""
    return model.load_robot_description(urdf_path)


def load_yaml(name: str) -> dict:
    path = CONFIG / name
    if not path.is_file():
        raise FileNotFoundError(f"missing MoveIt config file: {path}")
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def build_move_group_parameters(urdf_path: Path = URDF) -> dict:
    """Assemble the flat parameter dict move_group expects.

    A flat dict is what ``MoveItConfigs.to_dict()`` produces: the nested YAML
    files are keyed at the top level, not under a wrapper. Getting this wrong is
    the usual reason move_group starts with zero planning groups.
    """
    params: dict = {
        "robot_description": load_urdf(urdf_path),
        "robot_description_semantic": (CONFIG / "g1.srdf").read_text(encoding="utf-8"),
        "robot_description_kinematics": load_yaml("kinematics.yaml"),
        "robot_description_planning": load_yaml("joint_limits.yaml"),
        "planning_pipelines": {
            "pipeline_names": ["ompl"],
            "default_planning_pipeline": "ompl",
        },
        "ompl": load_yaml("ompl_planning.yaml"),
        "trajectory_execution": {
            # The arm_sdk weight ramp and the servo loop need some slack, and we
            # do our own timing in g1_moveit/trajectory.py.
            "allowed_execution_duration_scaling": 1.5,
            "allowed_goal_duration_margin": 1.0,
            "allowed_start_tolerance": 0.05,
            "execution_duration_monitoring": False,
        },
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "monitor_dynamics": False,
    }
    # moveit_controllers.yaml holds `moveit_controller_manager` and
    # `moveit_simple_controller_manager` at the top level -- merge, don't nest.
    params.update(load_yaml("moveit_controllers.yaml"))
    return params


def _launch_setup(context: LaunchContext) -> list:
    arg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in LAUNCH_ARGS}
    actions: list = []

    if arg["bridge"] == "true":
        # Scoped: IncludeLaunchDescription writes its launch_arguments into the
        # SHARED LaunchContext, so passing rviz:=false here used to clobber the
        # parent's rviz value and silently skip our own RViz node below.
        actions.append(
            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(str(HERE / "g1.launch.py")),
                        launch_arguments={
                            "dof": arg["dof"],
                            "domain_id": arg["domain_id"],
                            "interface": arg["interface"],
                            "hand": arg["hand"],
                            "hand_close_velocity": arg["hand_close_velocity"],
                            "hand_close_max_lead": arg["hand_close_max_lead"],
                            "hand_grasp_hold_preload": arg["hand_grasp_hold_preload"],
                            "hand_close_thumb_delay": arg["hand_close_thumb_delay"],
                            "rviz": "false",
                            "max_velocity": arg["max_velocity"],
                            "weight_rate": arg["weight_rate"],
                            "auto_release_after": arg["auto_release_after"],
                            "max_excursion": arg["max_excursion"],
                            "max_plan_velocity": arg["max_plan_velocity"],
                            "handover_rest_tolerance": arg["handover_rest_tolerance"],
                            "gravity_ff": arg["gravity_ff"],
                            "gravity_waist": arg["gravity_waist"],
                            "gravity_scale": arg["gravity_scale"],
                        }.items(),
                    )
                ],
            )
        )

    params = build_move_group_parameters()
    actions.append(
        LogInfo(
            msg=(
                "[g1_moveit] groups: left_arm, right_arm, waist, upper_body, "
                "left_hand, right_hand | "
                "pipeline: ompl | controller: g1_arm_controller | "
                f"rviz={arg['rviz']} bridge={arg['bridge']} "
                f"slew={arg['max_velocity']}rad/s excursion={arg['max_excursion']}rad"
            )
        )
    )
    actions.append(
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            name="move_group",
            output="screen",
            parameters=[params, {"use_sim_time": False}],
        )
    )
    # Decide from the resolved value, not from LaunchConfiguration: the
    # included launch file may already have overwritten it in the context.
    if arg["rviz"] == "true":
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", str(RVIZ_CONFIG)],
                parameters=[params, {"use_sim_time": False}],
                output="screen",
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=desc)
        for name, default, desc in LAUNCH_ARGS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch_setup)])
