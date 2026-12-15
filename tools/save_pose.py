#!/usr/bin/env python3
"""Save the robot's current 29 joint angles to tools/fixtures/current_pose.json.

    set +u
    source /opt/ros/humble/setup.bash
    source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
    set -u
    export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
      <NetworkInterface name="enp7s0f1"/></Interfaces></General></Domain></CycloneDDS>'
    export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 tools/save_pose.py

Read-only: it subscribes to /lowstate, writes one JSON file, exits.  The IK
tool, the camera->pelvis transform and the MuJoCo replays all default to this
file, so it is the one thing to refresh when the robot is asked to stand in a
new pose.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

WS = Path(__file__).resolve().parent.parent
DEFAULT_OUT = WS / "tools/fixtures/current_pose.json"

#: body motor order (the 29 real slots of the 35-slot LowState)
ORDER = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_roll_joint",
    "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
    "right_wrist_pitch_joint", "right_wrist_yaw_joint",
)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--timeout", type=float, default=5.0)
    ap.add_argument("--state-topic", default="/lowstate")
    args = ap.parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
    from unitree_hg.msg import LowState

    rclpy.init()
    node = Node("g1_save_pose")
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                     reliability=ReliabilityPolicy.RELIABLE)
    got = []

    def on_state(msg):
        if not got:
            got.append([float(m.q) for m in msg.motor_state])

    node.create_subscription(LowState, args.state_topic, on_state, qos)
    deadline = time.time() + args.timeout
    while not got and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if not got:
        print(f"no {args.state_topic} within {args.timeout:.0f}s -- is the robot on "
              f"and RMW_IMPLEMENTATION=rmw_cyclonedds_cpp?")
        return 1
    q = got[0][:29]
    args.out.write_text(json.dumps({"q": q}, indent=1))
    print(f"saved {len(q)} joints -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
