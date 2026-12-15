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

FIXTURES = WS / "tools" / "fixtures"


# ------------------------------------------------------------------ geometry
def quat_z_to(n):
    """geometry_msgs Quaternion (x,y,z,w) rotating +z onto the unit vector n."""
    n = np.asarray(n, float)
    n = n / np.linalg.norm(n)
    axis = np.cross([0.0, 0.0, 1.0], n)
    s = float(np.linalg.norm(axis))
    if s < 1e-9:
        return (0.0, 0.0, 0.0, 1.0) if n[2] > 0 else (1.0, 0.0, 0.0, 0.0)
    axis = axis / s
    angle = math.acos(max(-1.0, min(1.0, float(n[2]))))
    q = axis * math.sin(angle / 2.0)
    return (float(q[0]), float(q[1]), float(q[2]), float(math.cos(angle / 2.0)))


def plane_z(scene, x, y):
    t = scene["table"]
    n = np.asarray(t["plane_normal"], float)
    n = n / np.linalg.norm(n)
    return (float(t["plane_offset"]) - n[0] * x - n[1] * y) / n[2]


def make_scene_objects(scene):
    """Return (collision_objects, object_colors) for the measured scene."""
    from geometry_msgs.msg import Point, Pose, Quaternion
    from moveit_msgs.msg import CollisionObject, ObjectColor
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import ColorRGBA

    t = scene["table"]
    n = np.asarray(t["plane_normal"], float)
    n = n / np.linalg.norm(n)
    q = quat_z_to(n)

    x0, x1 = float(t["x_min"]), float(t["x_max"])
    y0, y1 = float(t.get("y_min", -0.35)), float(t.get("y_max", 0.35))
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    center = np.array([cx, cy, plane_z(scene, cx, cy)]) - n * 0.015

    table = CollisionObject()
    table.header.frame_id = "pelvis"
    table.id = "table"
    table.operation = CollisionObject.ADD
    table.primitives = [SolidPrimitive(
        type=SolidPrimitive.BOX,
        dimensions=[x1 - x0, y1 - y0, 0.030],
    )]
    table.primitive_poses = [Pose(
        position=Point(x=float(center[0]), y=float(center[1]), z=float(center[2])),
        orientation=Quaternion(x=q[0], y=q[1], z=q[2], w=q[3]),
    )]

    b = scene["bottle"]
    bx, by = (float(v) for v in b["axis_base_xy"])
    base = np.array([bx, by, plane_z(scene, bx, by)])
    h_body = float(b["body_top_h_m"])
    h_sh = float(b["shoulder_top_h_m"])
    h_cap = float(b["cap_top_h_m"])
    h_cap_only = 0.0176
    h_cap_base = h_cap - h_cap_only
    r_body = float(b["body_radius_m"])
    pieces = (
        ("body", r_body, h_body, h_body / 2.0),
        ("shoulder", 0.026, h_sh - h_body, (h_body + h_sh) / 2.0),
        ("neck", float(b["neck_radius_m"]), h_cap_base - h_sh,
         (h_sh + h_cap_base) / 2.0),
        ("cap", 0.015, h_cap_only, h_cap_base + h_cap_only / 2.0),
    )
    bottle = CollisionObject()
    bottle.header.frame_id = "pelvis"
    bottle.id = "bottle"
    bottle.operation = CollisionObject.ADD
    for _, radius, height, zc in pieces:
        c = base + n * zc
        # shape_msgs/SolidPrimitive CYLINDER is [height, radius] (Humble).
        bottle.primitives.append(SolidPrimitive(
            type=SolidPrimitive.CYLINDER,
            dimensions=[float(height), float(radius)],
        ))
        bottle.primitive_poses.append(Pose(
            position=Point(x=float(c[0]), y=float(c[1]), z=float(c[2])),
            orientation=Quaternion(x=q[0], y=q[1], z=q[2], w=q[3]),
        ))

    colors = [
        ObjectColor(id="table", color=ColorRGBA(r=0.55, g=0.35, b=0.15, a=1.0)),
        ObjectColor(id="bottle", color=ColorRGBA(r=0.10, g=0.30, b=0.80, a=1.0)),
    ]
    return [table, bottle], colors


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
