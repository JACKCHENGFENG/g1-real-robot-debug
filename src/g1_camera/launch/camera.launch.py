"""Start the G1 head-camera bridge (teleimager ZMQ -> ROS 2 images).

    ros2 launch g1_camera camera.launch.py
    ros2 launch g1_camera camera.launch.py host:=192.168.10.183
    ros2 launch g1_camera camera.launch.py rate:=15 publish_tf:=false

The node only reads: it subscribes to teleimager and publishes images plus
static transforms. It never writes to the robot, so it is safe to run next to
the arm stack.

Expects ``teleimager`` to be running on the robot:

    ssh unitree@192.168.123.164
    conda activate teleimager
    teleimager-server

Look at the result with either

    ros2 run rqt_image_view rqt_image_view /camera/head/left/image_raw
    ros2 launch g1_moveit g1_moveit.launch.py      # tick "Camera" in g1.rviz
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

# src/g1_camera/launch/<this file>
HERE = Path(__file__).resolve().parent
PKG = HERE.parent  # src/g1_camera when run from a checkout
SRC = PKG.parent  # src/ in a checkout, share/ when installed
IN_SOURCE_TREE = SRC.name == "src"  # "share" once installed by colcon
PARAMS_FILE = PKG / "config" / "camera.yaml"

LAUNCH_ARGS = (
    ("host", "192.168.123.164", "robot address running teleimager"),
    ("rate", "30.0", "publish rate, Hz"),
    ("remote_config", "true", "ask teleimager for ports and shapes"),
    ("publish_tf", "true", "broadcast static camera transforms"),
    ("parent_frame", "d435_link", "URDF link the camera is mounted on"),
    ("baseline", "0.06", "stereo baseline, metres"),
    ("params_file", str(PARAMS_FILE), "parameter file with the remaining defaults"),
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

    cmd = [sys.executable or "python3", "-m", "g1_camera.node"]
    cmd += [
        "--ros-args",
        "--params-file", arg["params_file"],
        "-p", f"host:={arg['host']}",
        "-p", f"rate_hz:={arg['rate']}",
        "-p", f"use_remote_config:={arg['remote_config']}",
        "-p", f"publish_tf:={arg['publish_tf']}",
        "-p", f"parent_frame:={arg['parent_frame']}",
        "-p", f"baseline:={arg['baseline']}",
    ]

    banner = LogInfo(
        msg=(
            f"[g1_camera] teleimager at {arg['host']}:60000 | "
            f"{arg['rate']} Hz | parent_frame={arg['parent_frame']} | "
            f"tf={arg['publish_tf']} | remote_config={arg['remote_config']}"
        )
    )

    return [
        banner,
        ExecuteProcess(
            cmd=cmd,
            name="g1_camera",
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
