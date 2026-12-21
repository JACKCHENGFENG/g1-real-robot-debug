#!/usr/bin/env python3
"""Save both Dex3-1 hands' current pose and motor health to current_hands.json.

The hands are not part of /lowstate; the real values come from the robot's
``/dex3/{left,right}/state`` topics (the same ones hand_bridge subscribes to and
re-publishes to /joint_states for RViz).

Besides the 7 joint angles, the file records each motor's ``mode`` /
``motorstate`` and any ``motor_faults`` (a healthy motor is ``mode=1,
motorstate=0``).  ``prepare``, preflight and ``home_hands`` use this to refuse
a hand whose motor has tripped its protection (e.g. thumb_2 mode=0
motorstate=512, I-57).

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
import sys
import time
from pathlib import Path

WS = Path(__file__).resolve().parent.parent
DEFAULT_OUT = WS / "tools/fixtures/current_hands.json"
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))

from g1_moveit.hand_bridge import motor_faults  # noqa: E402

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
                got[side] = {
                    "q": [float(m.q) for m in msg.motor_state],
                    "modes": [int(m.mode) for m in msg.motor_state],
                    "motorstates": [int(m.motorstate) for m in msg.motor_state],
                    "faults": [
                        fault.describe()
                        for fault in motor_faults(
                            [int(m.mode) for m in msg.motor_state],
                            [int(m.motorstate) for m in msg.motor_state],
                        )
                    ],
                }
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
        "left": [round(v, 6) for v in got["left"]["q"]],
        "right": [round(v, 6) for v in got["right"]["q"]],
        "motor_modes": {side: got[side]["modes"] for side in ("left", "right")},
        "motorstates": {
            side: got[side]["motorstates"] for side in ("left", "right")
        },
        "motor_faults": {side: got[side]["faults"] for side in ("left", "right")},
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
