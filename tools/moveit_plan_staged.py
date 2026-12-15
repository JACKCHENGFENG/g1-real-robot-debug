#!/usr/bin/env python3
"""Plan the safety-correct bottle grasp sequence with the OFFLINE MoveIt stack.

The original ``moveit_plan.py`` plans the whole motion with the right hand
OPEN, starting from the rest pose.  2026-12-15 19:30 showed that cannot be
executed: opening the right hand in the low rest pose makes the thumb collide
with the right hip, and the old trajectory starts from a pose that no longer
matches the robot.

This tool plans the corrected sequence against the same measured scene:

1. ``approach_closed``: OMPL from the measured pose to a pre-grasp with the
   right hand **closed**.  The 10 cm pre-grasp from the old plan is too low for
   a closed hand (it touches the bottle top); the default is 15 cm, which
   leaves about 35 mm closed-hand clearance in the MuJoCo geometry check.
2. Before opening the hand, ``/check_state_validity`` is asked about the
   pre-grasp with the hand OPEN.  The real execution must not open anywhere
   else.
3. ``descend_open``: Cartesian straight down from that pre-grasp to the grasp
   pose with the right hand **open**.

The right hand state comes from ``current_hands.json``.  The offline launch
must publish it as real (closed) for this tool::

    ROS_DOMAIN_ID=77 ... ros2 launch g1_moveit g1_plan.launch.py \
        rviz:=false right_hand:=real

The output contains the full stage trajectories and explicit, pre-segmented
pieces.  Every piece stays below 0.45 rad of motion from its own start, so the
real executor's unchanged 0.6 rad guard has margin for the arm settling.

This tool contains no real-robot interface: it never publishes /arm_sdk and
never opens the hand.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

WS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WS / "tools"))
sys.path.insert(0, str(WS / "src"))

import ik  # noqa: E402
import mujoco_bottle as mb  # noqa: E402

FIXTURES = WS / "tools" / "fixtures"
DEFAULT_SOURCE = FIXTURES / "moveit_plan.json"
DEFAULT_OUT = FIXTURES / "moveit_plan_staged.json"
ARM = list(ik.ARM_JOINTS["right"])
FINGERS = list(mb.FINGERS)


def rot_from_quat_xyzw(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose_errors(model, data, pose, base, quat, q, target, R):
    """FK errors of the right grasp frame for one arm configuration."""
    import mujoco

    mb.reset(model, data, pose, base, quat)
    for name, value in zip(ARM, q):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = float(value)
    mujoco.mj_forward(model, data)
    body = model.body("right_grasp_link").id
    pos = np.array(data.xpos[body])
    rot = np.array(data.xmat[body]).reshape(3, 3)
    return (
        float(np.linalg.norm(pos - target)),
        float(np.linalg.norm(ik._axis_angle(R @ rot.T))),
    )


def trajectory_points(trajectory):
    out = []
    for point in trajectory.joint_trajectory.points:
        t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
        out.append((float(t), [float(v) for v in point.positions]))
    return out


def canonical(points, names):
    """Return points in ARM order."""
    return [(t, [q[names.index(n)] for n in ARM]) for t, q in points]


def motion_stats(points):
    """Max excursion from the first point and peak implied velocity."""
    times = np.array([p["t"] for p in points], float)
    qs = np.array([p["q"] for p in points], float)
    deltas = np.abs(qs - qs[0])
    peak = float(deltas.max())
    point_i, joint_j = np.unravel_index(int(deltas.argmax()), deltas.shape)
    velocity = 0.0
    velocity_i = 0
    velocity_joint = ARM[0]
    for k in range(1, len(points)):
        dt = times[k] - times[k - 1]
        if dt <= 1e-12:
            continue
        for j, name in enumerate(ARM):
            value = abs(qs[k, j] - qs[k - 1, j]) / dt
            if value > velocity:
                velocity, velocity_i, velocity_joint = value, k, name
    return {
        "max_excursion_rad": peak,
        "max_excursion_joint": ARM[int(joint_j)],
        "max_excursion_point": int(point_i),
        "peak_velocity_rad_s": float(velocity),
        "peak_velocity_joint": velocity_joint,
        "peak_velocity_point": int(velocity_i),
    }


def split_stage(name, points, max_excursion, max_duration):
    """Split a stage so each piece starts at the previous piece's end.

    A piece includes both boundary points.  The check is deliberately made
    against every waypoint, not just the endpoint: a joint that goes out and
    comes back would otherwise look smaller than it really is.
    """
    n = len(points)
    if n < 2:
        raise ValueError(f"{name}: need at least two points")
    times = np.array([p["t"] for p in points], float)
    qs = np.array([p["q"] for p in points], float)
    pieces = []
    start = 0
    while start < n - 1:
        end = start + 1
        while end < n:
            if times[end] - times[start] > max_duration + 1e-9:
                break
            if np.max(np.abs(qs[start:end + 1] - qs[start])) > max_excursion + 1e-9:
                break
            end += 1
        stop = end - 1
        if stop <= start:
            worst = float(np.max(np.abs(qs[start + 1] - qs[start])))
            raise ValueError(
                f"{name}: one waypoint step moves {worst:.3f} rad, over the "
                f"{max_excursion:.3f} rad segment limit"
            )
        piece_points = [
            {"t": float(times[k] - times[start]), "q": [float(v) for v in qs[k]]}
            for k in range(start, stop + 1)
        ]
        info = motion_stats(piece_points)
        pieces.append({
            "name": f"{name}_{len(pieces) + 1}",
            "duration_s": float(piece_points[-1]["t"]),
            "start_q": piece_points[0]["q"],
            "end_q": piece_points[-1]["q"],
            "points": piece_points,
            "validation": info,
        })
        if stop == n - 1:
            break
        start = stop
    return pieces


def wait_until(predicate, seconds, what):
    import rclpy

    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        rclpy.spin_once(node, timeout_sec=0.1)
    raise SystemExit(f"timeout waiting for {what}")


def call(client, request, timeout, what):
    import rclpy

    if not client.wait_for_service(timeout_sec=10.0):
        raise SystemExit(f"{what}: service unavailable")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    response = future.result()
    if response is None:
        raise SystemExit(f"{what}: no response")
    return response


def make_state(full_names, full_positions, arm_q, right_hand, right_hand_names):
    from moveit_msgs.msg import RobotState

    values = list(full_positions)
    for name, value in zip(ARM, arm_q):
        values[full_names.index(name)] = float(value)
    for name, value in zip(right_hand_names, right_hand):
        values[full_names.index(name)] = float(value)
    state = RobotState()
    state.is_diff = False
    state.joint_state.name = list(full_names)
    state.joint_state.position = [float(v) for v in values]
    return state


def state_validity(state, label):
    from moveit_msgs.srv import GetStateValidity

    request = GetStateValidity.Request()
    request.robot_state = state
    request.group_name = ""
    response = call(validity_client, request, 15.0, label)
    contacts = [
        f"{c.contact_body_1} x {c.contact_body_2} ({c.depth * 1000:.1f} mm)"
        for c in response.contacts
    ]
    print(f"  {label}: valid={response.valid}, contacts={contacts or 'none'}")
    return response


def main(argv=None) -> int:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from moveit_msgs.msg import Constraints, JointConstraint, RobotState
    from moveit_msgs.srv import (
        GetCartesianPath,
        GetMotionPlan,
        GetPlanningScene,
        GetStateValidity,
    )
    from geometry_msgs.msg import Point, Pose, Quaternion
    from moveit_msgs.msg import PlanningSceneComponents

    global node, validity_client

    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--source-plan", type=Path, default=DEFAULT_SOURCE,
                        help="previous plan whose q_g/q_lift seed the current IK")
    parser.add_argument("--pre-grasp-height", type=float, default=0.15,
                        help="metres above the grasp target (default 0.15; "
                             "10 cm lets the closed hand touch the bottle)")
    parser.add_argument("--velocity-scale", type=float, default=0.1)
    parser.add_argument("--accel-scale", type=float, default=0.1)
    parser.add_argument("--attempts", type=int, default=30)
    parser.add_argument("--plan-time", type=float, default=30.0)
    parser.add_argument("--max-segment-excursion", type=float, default=0.45)
    parser.add_argument("--max-segment-duration", type=float, default=8.0)
    args = parser.parse_args(argv)

    os_env = __import__("os").environ
    if os_env.get("ROS_DOMAIN_ID", "0") in ("", "0"):
        raise SystemExit("refusing to run on ROS_DOMAIN_ID=0; use the offline domain")

    source = json.loads(args.source_plan.read_text())
    target = np.array(source["target"]["grasp_link_position_pelvis"], float)
    R = rot_from_quat_xyzw(source["target"]["grasp_link_orientation_xyzw"])
    q_g = np.array(source["target"]["q_g"], float)
    q_lift = np.array(source["target"]["q_lift"], float)

    rclpy.init()
    node = Node("g1_staged_plan_client")
    state_holder = {"js": None}

    def on_joint_states(msg):
        state_holder["js"] = msg

    node.create_subscription(JointState, "/joint_states", on_joint_states, 10)
    plan_client = node.create_client(GetMotionPlan, "/plan_kinematic_path")
    cart_client = node.create_client(GetCartesianPath, "/compute_cartesian_path")
    scene_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    validity_client = node.create_client(GetStateValidity, "/check_state_validity")

    try:
        wait_until(lambda: state_holder["js"] is not None, 60.0,
                   "/joint_states from g1_plan_state")
        wait_until(plan_client.service_is_ready, 60.0, "/plan_kinematic_path")
        wait_until(cart_client.service_is_ready, 60.0, "/compute_cartesian_path")
        wait_until(scene_client.service_is_ready, 60.0, "/get_planning_scene")
        wait_until(validity_client.service_is_ready, 60.0, "/check_state_validity")

        # Confirm the scene is the maintained table + bottle, not an empty one.
        scene_ids = set()
        for _ in range(30):
            request = GetPlanningScene.Request()
            request.components.components = (
                PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                | PlanningSceneComponents.WORLD_OBJECT_NAMES
            )
            response = call(scene_client, request, 5.0, "get_planning_scene")
            scene_ids = {o.id for o in response.scene.world.collision_objects}
            if {"table", "bottle"}.issubset(scene_ids):
                break
            rclpy.spin_once(node, timeout_sec=0.5)
        if not {"table", "bottle"}.issubset(scene_ids):
            raise SystemExit(f"planning scene lacks table/bottle: {sorted(scene_ids)}")
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)

        js = state_holder["js"]
        full_names = list(js.name)
        full_positions = list(js.position)
        if len(full_names) < 43 or set(ARM) - set(full_names):
            raise SystemExit("current /joint_states lacks the 43-joint state")

        right_hand_names = [f"right_hand_{f}_joint" for f in FINGERS]
        missing = [n for n in right_hand_names if n not in full_names]
        if missing:
            raise SystemExit(f"current /joint_states lacks hand joints: {missing}")
        measured_right_hand = [full_positions[full_names.index(n)]
                               for n in right_hand_names]
        hands = json.loads((FIXTURES / "current_hands.json").read_text())
        closed_right_hand = [float(v) for v in hands["right"]]
        hand_error = max(abs(a - b) for a, b in zip(measured_right_hand, closed_right_hand))
        if hand_error > 0.02:
            raise SystemExit(
                "offline /joint_states does not publish the closed right hand "
                f"(error {hand_error:.3f} rad). Start g1_plan.launch.py with "
                "right_hand:=real."
            )
        print(f"live right hand: closed fixture, max difference {hand_error:.4f} rad")

        pose = {n: float(v) for n, v in zip(ik.ORDER, full_positions[:29])}
        current_arm = np.array([pose[n] for n in ARM], float)
        print(f"current right arm: {np.round(current_arm, 4).tolist()}")

        # The scene target is fixed, but the waist (and therefore the arm base)
        # can drift between runs.  Re-solve the grasp/lift IK from the old
        # values as seeds; a small waist change then only nudges the branch
        # instead of silently using a target that no longer lands.
        model, data, scene, base, quat = mb.build_scene()
        target_now, R_now = mb.grasp_pose(scene, base)
        target_err = float(np.linalg.norm(target - target_now))
        rot_err = float(np.linalg.norm(ik._axis_angle(R @ R_now.T)))
        print(f"source target vs current scene: pos {target_err * 1000:.2f} mm, "
              f"rot {math.degrees(rot_err):.3f} deg")
        if target_err > 1e-3 or rot_err > 2e-3:
            raise SystemExit("source plan target no longer matches the scene")

        mb.reset(model, data, pose, base, quat)
        q_g, g_pos, g_rot = ik.solve(
            model, data, target, R, ARM, q_g, side="right", max_iter=600
        )
        print(f"re-solved q_g IK: pos {g_pos * 1000:.2f} mm, "
              f"rot {math.degrees(g_rot):.2f} deg")
        if g_pos > 5e-4 or g_rot > 2e-3:
            raise SystemExit("grasp IK did not converge at the current waist")

        q_lift, lift_pos, lift_rot = ik.solve(
            model, data, target + np.array([0.0, 0.0, 0.08]), R, ARM,
            q_lift, side="right", max_iter=600
        )
        print(f"re-solved q_lift IK: pos {lift_pos * 1000:.2f} mm, "
              f"rot {math.degrees(lift_rot):.2f} deg")
        if lift_pos > 5e-4 or lift_rot > 2e-3:
            raise SystemExit("lift IK did not converge at the current waist")

        pre_target = target + np.array([0.0, 0.0, args.pre_grasp_height])
        q_pre, pre_pos, pre_rot = ik.solve(
            model, data, pre_target, R, ARM, q_g, side="right", max_iter=600
        )
        print(f"pre-grasp {args.pre_grasp_height * 100:.1f} cm IK: "
              f"pos {pre_pos * 1000:.2f} mm, rot {math.degrees(pre_rot):.2f} deg")
        if pre_pos > 5e-4 or pre_rot > 2e-3:
            raise SystemExit("pre-grasp IK did not converge")
        pre_pos_err, pre_rot_err = pose_errors(
            model, data, pose, base, quat, q_pre, pre_target, R
        )
        print(f"pre-grasp FK: pos {pre_pos_err * 1000:.2f} mm, "
              f"rot {math.degrees(pre_rot_err):.2f} deg")

        open_hand = [0.0] * len(FINGERS)
        state_current_closed = make_state(
            full_names, full_positions, current_arm, closed_right_hand, right_hand_names
        )
        state_pre_closed = make_state(
            full_names, full_positions, q_pre, closed_right_hand, right_hand_names
        )
        state_pre_open = make_state(
            full_names, full_positions, q_pre, open_hand, right_hand_names
        )
        print("start-state collision check:")
        current_validity = state_validity(
            state_current_closed, "current state (hand closed)"
        )
        if not current_validity.valid:
            raise SystemExit(
                "current robot state is invalid in MoveIt; refusing to plan from "
                "an already-colliding pose (left-arm drift is one known cause, I-14)"
            )
        print("pre-grasp collision checks:")
        closed_validity = state_validity(state_pre_closed, "hand closed")
        open_validity = state_validity(state_pre_open, "hand open")
        if not closed_validity.valid:
            raise SystemExit("pre-grasp is invalid with the hand closed; refusing")
        if not open_validity.valid:
            raise SystemExit("pre-grasp is invalid with the hand open; refusing")

        # ---- OMPL with the hand closed
        print("planning closed-hand approach ...")
        request = GetMotionPlan.Request()
        mpr = request.motion_plan_request
        mpr.group_name = "right_arm"
        mpr.num_planning_attempts = args.attempts
        mpr.allowed_planning_time = args.plan_time
        mpr.max_velocity_scaling_factor = args.velocity_scale
        mpr.max_acceleration_scaling_factor = args.accel_scale
        mpr.start_state = state_current_closed
        goal = Constraints()
        for name, value in zip(ARM, q_pre):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(value)
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            goal.joint_constraints.append(constraint)
        mpr.goal_constraints = [goal]
        response = call(plan_client, request, args.plan_time + 60.0,
                        "plan_kinematic_path (closed-hand approach)")
        code = response.motion_plan_response.error_code.val
        if code != 1:
            raise SystemExit(f"plan_kinematic_path failed: error_code={code}")
        tr = response.motion_plan_response.trajectory
        names = list(tr.joint_trajectory.joint_names)
        if set(names) != set(ARM):
            raise SystemExit(f"OMPL joint mismatch: {names}")
        points = canonical(trajectory_points(tr), names)
        if len(points) < 2:
            raise SystemExit("OMPL plan has no usable points")
        start_dev = max(abs(a - b) for a, b in zip(points[0][1], current_arm))
        end_dev = max(abs(a - b) for a, b in zip(points[-1][1], q_pre))
        print(f"  OMPL: {len(points)} points, {points[-1][0]:.2f} s, "
              f"start_dev {start_dev:.4f} rad, end_dev {end_dev:.4f} rad")
        if start_dev > 0.05 or end_dev > 0.05:
            raise SystemExit("OMPL start/end does not match the measured state/goal")
        approach_points = [
            {"t": float(t), "q": [float(v) for v in q]} for t, q in points
        ]

        # ---- Cartesian descent with the hand open
        print("planning open-hand Cartesian descent ...")
        qx, qy, qz, qw = (
            float(source["target"]["grasp_link_orientation_xyzw"][0]),
            float(source["target"]["grasp_link_orientation_xyzw"][1]),
            float(source["target"]["grasp_link_orientation_xyzw"][2]),
            float(source["target"]["grasp_link_orientation_xyzw"][3]),
        )
        pose_goal = Pose(
            position=Point(x=float(target[0]), y=float(target[1]), z=float(target[2])),
            orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
        )
        creq = GetCartesianPath.Request()
        creq.header.frame_id = "pelvis"
        creq.start_state = state_pre_open
        creq.group_name = "right_arm"
        creq.link_name = "right_grasp_link"
        creq.waypoints = [pose_goal]
        creq.max_step = 0.005
        creq.jump_threshold = 0.0
        creq.avoid_collisions = True
        creq.max_velocity_scaling_factor = args.velocity_scale
        creq.max_acceleration_scaling_factor = args.accel_scale
        cresp = call(cart_client, creq, 90.0,
                     "compute_cartesian_path (open-hand descent)")
        if cresp.error_code.val != 1:
            raise SystemExit(
                f"compute_cartesian_path failed: error_code={cresp.error_code.val}"
            )
        if cresp.fraction < 0.999:
            raise SystemExit(
                f"Cartesian path only {cresp.fraction * 100:.1f}% (collision?)"
            )
        names2 = list(cresp.solution.joint_trajectory.joint_names)
        if set(names2) != set(ARM):
            raise SystemExit(f"Cartesian joint mismatch: {names2}")
        points2 = canonical(trajectory_points(cresp.solution), names2)
        descent_start = max(abs(a - b) for a, b in zip(points2[0][1], q_pre))
        descent_end = max(abs(a - b) for a, b in zip(points2[-1][1], q_g))
        print(f"  Cartesian: {len(points2)} points, {points2[-1][0]:.2f} s, "
              f"fraction {cresp.fraction:.3f}, start_dev {descent_start:.4f}, "
              f"end_dev {descent_end:.4f} rad")
        if descent_start > 0.05 or descent_end > 0.05:
            raise SystemExit("Cartesian start/end does not match q_pre/q_g")
        descent_points = [
            {"t": float(t), "q": [float(v) for v in q]} for t, q in points2
        ]

        stages = []
        for name, kind, hand, pts in (
            ("approach_closed", "joint_space", "closed", approach_points),
            ("descend_open", "cartesian", "open", descent_points),
        ):
            pieces = split_stage(
                name, pts,
                max_excursion=args.max_segment_excursion,
                max_duration=args.max_segment_duration,
            )
            stats = motion_stats(pts)
            stages.append({
                "name": name,
                "kind": kind,
                "hand": hand,
                "points": pts,
                "segments": pieces,
                "validation": stats,
            })
            print(f"{name}: {len(pts)} points, {pts[-1]['t']:.2f} s, "
                  f"{len(pieces)} piece(s); stage max_excursion "
                  f"{stats['max_excursion_rad']:.3f} rad")
            for piece in pieces:
                info = piece["validation"]
                print(f"  {piece['name']}: {len(piece['points'])} points, "
                      f"{piece['duration_s']:.2f} s, "
                      f"max_excursion {info['max_excursion_rad']:.3f} rad "
                      f"({info['max_excursion_joint']}), "
                      f"peak_v {info['peak_velocity_rad_s']:.3f} rad/s")

        out = {
            "created_at": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
            "method": "MoveIt2 offline stack: OMPL to pre-grasp with right hand "
                      "closed + /check_state_validity with hand open + "
                      "Cartesian descent with hand open",
            "domain": "isolated ROS_DOMAIN_ID (not 0)",
            "source_plan": str(args.source_plan),
            "target": {
                "grasp_height_above_table": float(source["target"]["grasp_height_above_table"]),
                "target_dy": float(source["target"]["target_dy"]),
                "grasp_link_position_pelvis": [float(v) for v in target],
                "grasp_link_orientation_xyzw": [float(v) for v in
                                                source["target"]["grasp_link_orientation_xyzw"]],
                "q_g": [float(v) for v in q_g],
                "pre_grasp_height_above_grasp_m": float(args.pre_grasp_height),
                "q_pre": [float(v) for v in q_pre],
                "q_lift": [float(v) for v in q_lift],
            },
            "hand": {
                "approach": "right closed (measured fixture)",
                "descent": "right open",
                "left": "measured closed",
            },
            "hand_actions": [
                {"after": "approach_closed", "side": "right", "action": "open"},
                {"after": "descend_open", "side": "right", "action": "close"},
            ],
            "scene": {
                "table": scene["table"],
                "bottle": scene["bottle"],
                "planning_scene_objects": sorted(scene_ids),
            },
            "joint_names": ARM,
            "stages": stages,
            "start_state": {
                "joint_names": list(full_names),
                "positions": [float(v) for v in full_positions],
                "checked_valid_in_moveit": bool(current_validity.valid),
            },
            "validation": {
                "current_arm": [float(v) for v in current_arm],
                "source_target_pos_err_m": target_err,
                "source_target_rot_err_rad": rot_err,
                "q_g_fk_err_m": g_pos,
                "q_g_fk_rot_err_rad": g_rot,
                "q_pre_fk_err_m": pre_pos_err,
                "q_pre_fk_rot_err_rad": pre_rot_err,
                "pre_grasp_closed_hand_valid": bool(closed_validity.valid),
                "pre_grasp_open_hand_valid": bool(open_validity.valid),
                "pre_grasp_closed_contacts": [
                    f"{c.contact_body_1} x {c.contact_body_2}" for c in closed_validity.contacts
                ],
                "pre_grasp_open_contacts": [
                    f"{c.contact_body_1} x {c.contact_body_2}" for c in open_validity.contacts
                ],
                "current_state_valid": bool(current_validity.valid),
                "current_state_contacts": [
                    f"{c.contact_body_1} x {c.contact_body_2}" for c in current_validity.contacts
                ],
                "max_segment_excursion_limit_rad": float(args.max_segment_excursion),
                "max_segment_duration_limit_s": float(args.max_segment_duration),
                "right_hand_fixture_error_rad": hand_error,
            },
        }
        args.out.write_text(json.dumps(out, indent=1))
        print(f"saved {args.out}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
