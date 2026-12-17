#!/usr/bin/env python3
"""Feed an OFFLINE MoveIt planning scene: saved robot pose + measured table/bottle.

Run this in an isolated ROS domain (never domain 0) together with
``move_group``.  It:

* publishes ``/joint_states`` from ``current_pose.json`` + ``current_hands.json``
  (left hand = measured closed rest pose; ``--right-hand open`` sets the right
  hand to the planning assumption, ``--right-hand real`` publishes the measured
  closed hand for the closed-hand approach plan);
* adds the measured table and the four bottle cylinders to the MoveIt planning
  scene (ids ``table`` and ``bottle``, frame ``pelvis``).

It does not start any controller, does not subscribe to robot state, and cannot
publish ``/arm_sdk``.  It is the planning-side counterpart of the MuJoCo scene.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

WS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WS / "src"))

from g1_moveit.trajectory import URDF_JOINT_NAMES  # noqa: E402
from g1_moveit.hand_bridge import JOINT_NAMES  # noqa: E402
from g1_moveit.scene_objects import (  # noqa: E402,F401  (re-exported for tools)
    make_scene_objects,
    make_table_object,
    plane_z,
    quat_z_to,
)

FIXTURES = WS / "tools" / "fixtures"


# ------------------------------------------------------------------ node
class PlanState:
    def __init__(self, args):
        import rclpy
        from rclpy.node import Node
        from moveit_msgs.srv import ApplyPlanningScene

        self.args = args
        self.pose = json.loads(Path(args.pose).read_text())["q"]
        hands = json.loads(Path(args.hands).read_text())
        self.hands = hands
        self.scene = json.loads(Path(args.scene).read_text())
        self.node = Node("g1_plan_state")
        from sensor_msgs.msg import JointState

        self.state_pub = self.node.create_publisher(JointState, "/joint_states", 10)
        self.scene_client = self.node.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        self._applied = False
        self._pending = False
        self._objects, self._colors = make_scene_objects(self.scene)
        self.node.create_timer(1.0 / args.rate, self.publish_state)
        self.node.create_timer(1.0, self.apply_scene)
        self.node.get_logger().info(
            "planning state loaded: %d body joints, left hand closed (measured), "
            "right hand %s"
            % (len(self.pose),
               "OPEN (planning assumption)" if args.right_hand == "open"
               else "as measured (closed)")
        )
        self.publish_state()

    def publish_state(self):
        from sensor_msgs.msg import JointState

        vals = list(self.pose)
        for side in ("left", "right"):
            if side == "right" and self.args.right_hand == "open":
                vals.extend([0.0] * 7)
            else:
                vals.extend(float(v) for v in self.hands[side])
        names = list(URDF_JOINT_NAMES) + list(JOINT_NAMES["left"]) + list(JOINT_NAMES["right"])
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = names
        msg.position = [float(v) for v in vals]
        self.state_pub.publish(msg)

    def apply_scene(self):
        if self._applied or self._pending:
            return
        if not self.scene_client.service_is_ready():
            return
        from moveit_msgs.msg import PlanningScene, PlanningSceneWorld
        from moveit_msgs.srv import ApplyPlanningScene

        self._pending = True
        stamp = self.node.get_clock().now().to_msg()
        for obj in self._objects:
            obj.header.stamp = stamp
        scene = PlanningScene(
            is_diff=True,
            world=PlanningSceneWorld(collision_objects=self._objects),
            object_colors=self._colors,
        )
        req = ApplyPlanningScene.Request()
        req.scene = scene
        future = self.scene_client.call_async(req)
        future.add_done_callback(self._scene_done)

    def _scene_done(self, future):
        self._pending = False
        try:
            resp = future.result()
            if resp is not None and resp.success:
                self._applied = True
                self.node.get_logger().info(
                    "planning scene: added table + bottle to /apply_planning_scene"
                )
            else:
                self.node.get_logger().error("planning scene: apply_planning_scene failed")
        except Exception as exc:  # noqa: BLE001
            self.node.get_logger().error(f"planning scene: {exc}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pose", type=Path, default=FIXTURES / "current_pose.json")
    ap.add_argument("--hands", type=Path, default=FIXTURES / "current_hands.json")
    ap.add_argument("--scene", type=Path, default=FIXTURES / "bottle_scene.json")
    ap.add_argument("--right-hand", choices=("open", "real"), default="open",
                    help="right hand state published to MoveIt (default open = planning assumption)")
    ap.add_argument("--rate", type=float, default=10.0)
    args = ap.parse_args(argv)

    if __import__("os").environ.get("ROS_DOMAIN_ID", "0") == "0":
        print("refusing to run on ROS_DOMAIN_ID=0 (the real robot's domain). "
              "Use an isolated domain, e.g. ROS_DOMAIN_ID=77.", file=sys.stderr)
        return 2

    import rclpy

    rclpy.init()
    state = PlanState(args)
    try:
        rclpy.spin(state.node)
    except KeyboardInterrupt:
        pass
    finally:
        state.node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
