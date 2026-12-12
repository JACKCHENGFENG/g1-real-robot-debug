"""Start the whole G1 workspace: arm stack + head camera in one command.

    ros2 launch g1_bringup g1_bringup.launch.py
    ros2 launch g1_bringup g1_bringup.launch.py camera:=false
    ros2 launch g1_bringup g1_bringup.launch.py moveit:=false          # camera only
    ros2 launch g1_bringup g1_bringup.launch.py interface:=enp7s0f1 domain_id:=0

This file contains no logic of its own; it includes

* ``g1_moveit/launch/g1_moveit.launch.py`` -- bridge, executor, move_group, RViz
* ``g1_camera/launch/camera.launch.py``     -- teleimager ZMQ bridge and TF

Each include runs inside a ``GroupAction(scoped=True)``. That matters: an
``IncludeLaunchDescription`` writes its launch arguments into the *shared*
launch context, so an unscoped include that sets ``rviz:=false`` for its own
child would silently turn off the other one's RViz too.
"""

from __future__ import annotations

from pathlib import Path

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

# src/g1_bringup/launch/<this file>
HERE = Path(__file__).resolve().parent
PKG = HERE.parent
SRC = PKG.parent  # src/ in a checkout, share/ when installed

LAUNCH_ARGS = (
    ("moveit", "true", "start the MoveIt2 arm stack"),
    ("camera", "true", "start the head camera bridge"),
    ("hand", "true", "start the Dex3 hand bridge"),
    # --- arm stack pass-through -------------------------------------------
    ("dof", "29", "Degrees of freedom: 23 or 29"),
    ("domain_id", "1", "DDS domain id"),
    ("interface", "lo", "DDS network interface"),
    ("rviz", "true", "start RViz2"),
    ("max_velocity", "0.15", "arm executor slew limit, rad/s"),
    ("weight_rate", "0.3", "arm_sdk hand-over ramp, 1/s"),
    ("auto_release_after", "15.0", "release the arms after N s without a goal"),
    ("max_excursion", "0.6", "max rad any joint may travel from its current pose"),
    ("max_plan_velocity", "0.6", "max implied rad/s in an accepted trajectory"),
    # --- camera pass-through ---------------------------------------------
    ("host", "192.168.123.164", "robot address for the camera bridge"),
    ("camera_rate", "30.0", "camera publish rate, Hz"),
    ("publish_tf", "true", "broadcast the static camera transforms"),
    ("parent_frame", "d435_link", "URDF link the camera is mounted on"),
    ("baseline", "0.06", "stereo baseline, metres"),
)


def _launch_file(package: str, filename: str) -> Path:
    """Locate another package's launch file, in a checkout or an overlay."""
    candidate = SRC / package / "launch" / filename
    if candidate.is_file():
        return candidate
    try:  # installed by colcon
        from ament_index_python.packages import get_package_share_directory

        installed = Path(get_package_share_directory(package)) / "launch" / filename
        if installed.is_file():
            return installed
    except Exception:  # ament_index_python missing, or package not built
        pass
    raise FileNotFoundError(
        f"cannot find {package}/launch/{filename}. Run from a checkout of the "
        "workspace, or build the packages with colcon first."
    )


def _launch_setup(context: LaunchContext) -> list:
    arg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in LAUNCH_ARGS}
    actions: list = []

    if arg["moveit"] != "true" and arg["camera"] != "true":
        return [LogInfo(msg="[g1_bringup] moveit:=false and camera:=false: nothing to do")]

    actions.append(
        LogInfo(
            msg=(
                f"[g1_bringup] moveit={arg['moveit']} camera={arg['camera']} "
                f"interface={arg['interface']} domain_id={arg['domain_id']} "
                f"rviz={arg['rviz']}"
            )
        )
    )

    if arg["moveit"] == "true":
        actions.append(
            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            str(_launch_file("g1_moveit", "g1_moveit.launch.py"))
                        ),
                        launch_arguments={
                            "dof": arg["dof"],
                            "domain_id": arg["domain_id"],
                            "interface": arg["interface"],
                            "hand": arg["hand"],
                            "rviz": arg["rviz"],
                            "max_velocity": arg["max_velocity"],
                            "weight_rate": arg["weight_rate"],
                            "auto_release_after": arg["auto_release_after"],
                            "max_excursion": arg["max_excursion"],
                            "max_plan_velocity": arg["max_plan_velocity"],
                        }.items(),
                    )
                ],
            )
        )

    if arg["camera"] == "true":
        actions.append(
            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            str(_launch_file("g1_camera", "camera.launch.py"))
                        ),
                        launch_arguments={
                            "host": arg["host"],
                            "rate": arg["camera_rate"],
                            "publish_tf": arg["publish_tf"],
                            "parent_frame": arg["parent_frame"],
                            "baseline": arg["baseline"],
                        }.items(),
                    )
                ],
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=desc)
        for name, default, desc in LAUNCH_ARGS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch_setup)])
