"""MoveIt collision-object builders for the measured bottle scene.

The geometry comes from ``tools/fixtures/bottle_scene.json`` (or a fresh
measurement in the same schema).  The functions here only build ROS messages;
they do not talk to MoveIt.  ``tools/moveit_plan_state.py`` and the live
per-segment planner both use these builders so the offline plan and the
real-stack collision scene cannot drift apart.
"""

from __future__ import annotations

import math

import numpy as np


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


def make_table_object(
    scene,
    *,
    x_min=None,
    x_max=None,
    y_min=None,
    y_max=None,
    top_margin_m=0.0,
):
    """Build the table collision object, optionally over-approximating it.

    ``top_margin_m`` raises the tabletop plane along its normal.  A planner
    can use this to keep a real distance from the measured surface instead of
    planning a path that only just clears it.
    """
    from geometry_msgs.msg import Point, Pose, Quaternion
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive

    t = scene["table"]
    n = np.asarray(t["plane_normal"], float)
    n = n / np.linalg.norm(n)
    q = quat_z_to(n)

    x0 = float(t["x_min"] if x_min is None else x_min)
    x1 = float(t["x_max"] if x_max is None else x_max)
    y0 = float(t.get("y_min", -0.35) if y_min is None else y_min)
    y1 = float(t.get("y_max", 0.35) if y_max is None else y_max)
    if x1 <= x0 or y1 <= y0:
        raise ValueError("table guard rectangle is empty")
    offset = float(t["plane_offset"]) + float(top_margin_m)

    def plane_z_at(x, y):
        return (offset - n[0] * x - n[1] * y) / n[2]

    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    center = np.array([cx, cy, plane_z_at(cx, cy)]) - n * 0.015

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
    return table


def make_scene_objects(scene, *, table_guard=None):
    """Return (collision_objects, object_colors) for the measured scene.

    When ``table_guard`` is supplied it must be the plan's guard mapping with
    ``enabled``, ``x_min``/``x_max``/``y_min``/``y_max`` and ``top_margin_m``.
    The measured table is then replaced by that larger, raised planning box.
    """
    from geometry_msgs.msg import Point, Pose, Quaternion
    from moveit_msgs.msg import CollisionObject, ObjectColor
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import ColorRGBA

    t = scene["table"]
    n = np.asarray(t["plane_normal"], float)
    n = n / np.linalg.norm(n)
    q = quat_z_to(n)
    if table_guard is not None:
        if not table_guard.get("enabled"):
            raise ValueError("table_guard is present but disabled")
        table = make_table_object(
            scene,
            x_min=float(table_guard["x_min"]),
            x_max=float(table_guard["x_max"]),
            y_min=float(table_guard["y_min"]),
            y_max=float(table_guard["y_max"]),
            top_margin_m=float(table_guard["top_margin_m"]),
        )
    else:
        table = make_table_object(scene)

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
