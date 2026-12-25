"""Simulation-side launch: MuJoCo G1 -> RViz2 -> MoveIt2.

Brings up everything that lives on the ROS 2 side of the simulator:

* ``robot_state_publisher`` -- the G1 model, meshes resolved to absolute paths
* ``g1_moveit.state_bridge`` -- DDS ``rt/lowstate`` -> ``/joint_states``
* ``g1_moveit.trajectory``   -- FollowJointTrajectory -> DDS ``rt/arm_sdk``
* ``rviz2``                 -- optional, with ``g1.rviz``

The MuJoCo side is *not* started here; run ``unitree_mujoco`` separately with
``robot: "g1"`` and the same domain id / interface.

    ros2 launch g1_moveit g1.launch.py
    ros2 launch g1_moveit g1.launch.py dof:=23 rviz:=false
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
NODES = "g1_moveit"  # python package holding the node modules
DEFAULT_URDF = (
    WORKSPACE / "third_party/unitree_ros/robots/g1_description" / model.HAND_URDF
)
RVIZ_CONFIG = PKG / "rviz" / "g1.rviz"

LAUNCH_ARGS = (
    ("dof", "29", "Degrees of freedom: 23 or 29"),
    ("domain_id", "1", "DDS domain id shared with MuJoCo"),
    ("interface", "lo", "DDS network interface"),
    ("state_topic", "/lowstate", "unitree_hg/LowState topic"),
    ("arm_sdk_topic", "/arm_sdk", "unitree_hg/LowCmd topic for the arms"),
    ("trajectory_topic", "/g1_arm_trajectory", "trajectory_msgs/JointTrajectory input"),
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
    ("rviz", "true", "start RViz2"),
    ("urdf", str(DEFAULT_URDF), "G1 URDF to publish"),
    ("max_velocity", str(_SAFETY.command_velocity_rad_s),
     "per-joint slew limit for the arm executor, rad/s"),
    ("weight_rate", str(_SAFETY.weight_rate_per_s),
     "arm_sdk hand-over ramp, 1/s"),
    ("auto_release_after", "5.0", "release the arms after N s without a goal (0 disables)"),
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


def load_robot_description(urdf_path: str | Path) -> str:
    """Read the URDF and make every relative mesh path absolute.

    ``robot_description`` is handed to the resource retriever as a string, which
    has no notion of "the directory the URDF came from". Relative
    ``meshes/xyz.STL`` references therefore only resolve if we rewrite them.
    """
    return model.load_robot_description(urdf_path)


def _node(module: str) -> list[str]:
    """``python3 -m g1_moveit.<module>``, resolved from src/ via PYTHONPATH."""
    return [sys.executable or "python3", "-m", f"{NODES}.{module}"]


def _env(**extra: str) -> dict:
    """Child environment: the package importable, plus whatever the caller adds.

    In a checkout the nodes are imported straight from ``src/``; in an
    installed overlay the package is already on the path, so ``SRC`` is
    deliberately not added.
    """
    parts = [str(SRC) if IN_SOURCE_TREE else "", os.environ.get("PYTHONPATH", "")]
    pythonpath = os.pathsep.join(p for p in parts if p)
    child = {**os.environ, **extra}
    if pythonpath:
        child["PYTHONPATH"] = pythonpath
    return child


def _launch_setup(context: LaunchContext) -> list:
    """Build the nodes once the substitutions have been resolved."""
    arg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in LAUNCH_ARGS}

    robot_description = load_robot_description(arg["urdf"])
    child_env = _env(ROS_DOMAIN_ID=str(arg["domain_id"]))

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
        cmd=_node("state_bridge")
        + [
            "--dof", arg["dof"],
            "--state-topic", arg["state_topic"],
            "--joint-states-topic", "/joint_states",
        ],
        output="screen",
        emulate_tty=True,
        env=child_env,
    )

    trajectory_cmd = _node("trajectory") + [
        "--dof", arg["dof"],
        "--trajectory-topic", arg["trajectory_topic"],
        "--arm-sdk-topic", arg["arm_sdk_topic"],
    ]
    if arg["gravity_ff"].lower() == "true":
        trajectory_cmd += ["--gravity-ff", "--gravity-scale", arg["gravity_scale"]]
        if arg["gravity_waist"].lower() == "true":
            trajectory_cmd += ["--gravity-waist"]
    trajectory_executor = ExecuteProcess(
        cmd=trajectory_cmd
        + [
            "--max-velocity", arg["max_velocity"],
            "--weight-rate", arg["weight_rate"],
            "--auto-release-after", arg["auto_release_after"],
            "--max-excursion", arg["max_excursion"],
            "--max-plan-velocity", arg["max_plan_velocity"],
            "--handover-rest-tolerance", arg["handover_rest_tolerance"],
        ],
        output="screen",
        emulate_tty=True,
        env=child_env,
    )

    hand_bridge = ExecuteProcess(
        cmd=_node("hand_bridge") + [
            "--ros-args", "-p",
            f"close_velocity:={arg['hand_close_velocity']}",
            "-p", f"close_max_lead:={arg['hand_close_max_lead']}",
            "-p", f"grasp_hold_preload:={arg['hand_grasp_hold_preload']}",
            "-p", f"close_thumb_delay:={arg['hand_close_thumb_delay']}",
        ],
        output="screen",
        emulate_tty=True,
        env=child_env,
        condition=IfCondition(LaunchConfiguration("hand")),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(RVIZ_CONFIG)],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return [robot_state_publisher, state_bridge, trajectory_executor,
            hand_bridge, rviz_node]


def generate_launch_description() -> LaunchDescription:
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=desc)
        for name, default, desc in LAUNCH_ARGS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch_setup)])
