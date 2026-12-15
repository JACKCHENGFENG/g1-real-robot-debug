#!/usr/bin/env python3
"""Save both Dex3-1 hands' current 7 joint angles to tools/fixtures/current_hands.json.

The hands are not part of /lowstate; the real values come from the robot's
``/dex3/{left,right}/state`` topics (the same ones hand_bridge subscribes to and
re-publishes to /joint_states for RViz).

    set +u
    source /opt/ros/humble/setup.bash
    source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
    set -u
    export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
      <NetworkInterface name="enp7s0f1"/></Interfaces></General></Domain></CycloneDDS>'
    export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 tools/save_hand_state.py

Read-only: it subscribes to the state topics, writes one JSON file, exits.
The MuJoCo tools use this file for the initial left/right hand pose, so the
simulation starts from the same closed-hand rest pose the real robot is in.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

WS = Path(__file__).resolve().parent.parent
DEFAULT_OUT = WS / "tools/fixtures/current_hands.json"

#: unitree_hg/HandState.motor_state order, same as hand_bridge's FINGERS
FINGERS = ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--timeout", type=float, default=5.0)
    ap.add_argument("--left-topic", default="/dex3/left/state")
    ap.add_argument("--right-topic", default="/dex3/right/state")
    args = ap.parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from unitree_hg.msg import HandState

    rclpy.init()
    node = Node("g1_save_hand_state")
    got = {}

    def make_cb(side):
        def cb(msg):
            if side not in got:
                got[side] = [float(m.q) for m in msg.motor_state]
        return cb

    node.create_subscription(HandState, args.left_topic, make_cb("left"), 10)
    node.create_subscription(HandState, args.right_topic, make_cb("right"), 10)
    deadline = time.time() + args.timeout
    while len(got) < 2 and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if len(got) < 2:
        missing = [s for s in ("left", "right") if s not in got]
        print(f"missing hand state {missing} within {args.timeout:.0f}s -- is the robot on "
              f"and RMW_IMPLEMENTATION=rmw_cyclonedds_cpp?")
        return 1
    data = {
        "saved_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "source": f"{args.left_topic}, {args.right_topic} (DDS HandState.motor_state[i].q)",
        "fingers": list(FINGERS),
        "left": [round(v, 6) for v in got["left"]],
        "right": [round(v, 6) for v in got["right"]],
        "note": "measured rest pose; the hands are not in /lowstate, so this file is the "
                "hand counterpart of current_pose.json",
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(data, indent=1))
    print(json.dumps(data, indent=1))
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
