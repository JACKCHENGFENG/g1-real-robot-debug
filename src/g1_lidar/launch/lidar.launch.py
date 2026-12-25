"""Start the read-only G1 MID-360 LiDAR interface.

    ros2 launch g1_lidar lidar.launch.py
    ros2 launch g1_lidar lidar.launch.py cloud_topic:=/livox/lidar
    ros2 launch g1_lidar lidar.launch.py publish_tf:=true parent_frame:=mid360_link

Prerequisites
-------------
The upstream ``livox_ros_driver2`` (ROS 2 Humble) must already be running and
configured with ``xfer_format=0`` so it publishes a standard
``sensor_msgs/PointCloud2`` on ``/livox/lidar`` (see ``config/MID360_config.json``
and ``docs/lidar-integration.md``):

    source ~/ws_livox/install/setup.bash
    ros2 launch livox_ros_driver2 msg_MID360_launch.py

This launch file starts ONLY the read-only ``g1_lidar`` relay. It never starts
the arm stack, never writes to ``/arm_sdk``, and is safe to run next to it.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
SRC = PKG.parent
IN_SOURCE_TREE = SRC.name == "src"
PARAMS_FILE = PKG / "config" / "lidar.yaml"

LAUNCH_ARGS = (
    ("params_file", str(PARAMS_FILE), "parameter file with the remaining defaults"),
    ("cloud_topic", "/livox/lidar", "input PointCloud2 from livox_ros_driver2"),
    ("output_cloud_topic", "/lidar/cloud", "published filtered PointCloud2"),
    ("status_topic", "/lidar/status", "published JSON status"),
    ("self_radius", "0.30", "self-scan horizontal dead-band radius, m; <=0 disables"),
    ("self_z_half", "0.24", "self-scan vertical dead-band half-height, m; <=0 disables"),
    ("publish_tf", "false", "broadcast static transform (OFF: extrinsics uncalibrated)"),
    ("parent_frame", "mid360_link", "URDF link the MID-360 is mounted on"),
)


def _env() -> dict:
    parts = [str(SRC) if IN_SOURCE_TREE else "", os.environ.get("PYTHONPATH", "")]
    pythonpath = os.pathsep.join(p for p in parts if p)
    child = {**os.environ}
    if pythonpath:
        child["PYTHONPATH"] = pythonpath
    return child


def _launch_setup(context: LaunchContext) -> list:
    arg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in LAUNCH_ARGS}

    cmd = [sys.executable or "python3", "-m", "g1_lidar.node"]
    cmd += [
        "--ros-args",
        "--params-file", arg["params_file"],
        "-p", f"cloud_topic:={arg['cloud_topic']}",
        "-p", f"output_cloud_topic:={arg['output_cloud_topic']}",
        "-p", f"status_topic:={arg['status_topic']}",
        "-p", f"self_radius:={arg['self_radius']}",
        "-p", f"self_z_half:={arg['self_z_half']}",
        "-p", f"publish_tf:={arg['publish_tf']}",
        "-p", f"parent_frame:={arg['parent_frame']}",
    ]

    banner = LogInfo(
        msg=(
            f"[g1_lidar] READ-ONLY: {arg['cloud_topic']} -> "
            f"{arg['output_cloud_topic']} | status={arg['status_topic']} | "
            f"self_filter r={arg['self_radius']} z=±{arg['self_z_half']} | "
            f"tf={arg['publish_tf']}"
        )
    )
    return [
        banner,
        ExecuteProcess(
            cmd=cmd,
            name="g1_lidar",
            output="screen",
            emulate_tty=True,
            env=_env(),
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    declarations = [
        DeclareLaunchArgument(name, default_value=default, description=desc)
        for name, default, desc in LAUNCH_ARGS
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch_setup)])
