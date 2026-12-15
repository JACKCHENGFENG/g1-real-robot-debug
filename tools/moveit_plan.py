#!/usr/bin/env python3
"""Plan the bottle grasp with the OFFLINE MoveIt stack and save the trajectory.

Requires the offline planning stack (``g1_plan.launch.py``) in the same isolated
ROS domain.  It does NOT talk to the real robot and never publishes /arm_sdk.

The plan is two MoveIt calls:

1. ``/plan_kinematic_path`` (OMPL) from the current right-arm pose to the
   joint-space pre-grasp target (10 cm above the grasp target, same orientation);
2. ``/compute_cartesian_path`` straight down from that pre-grasp to the grasp
   target.

The table and bottle must already be in the planning scene (the state node adds
them).  The right hand is assumed OPEN for both plans.  Output:
``tools/fixtures/moveit_plan.json``, plus a DisplayTrajectory publish so RViz
shows the plan.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

WS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WS / "tools"))
sys.path.insert(0, str(WS / "src"))

import ik  # noqa: E402
import mujoco_bottle as mb  # noqa: E402
import urdf2mjcf  # noqa: E402

FIXTURES = WS / "tools" / "fixtures"
DEFAULT_OUT = FIXTURES / "moveit_plan.json"
ARM = list(ik.ARM_JOINTS["right"])


def quat_from_matrix(R):
    import mujoco

    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return float(q[1]), float(q[2]), float(q[3]), float(q[0])  # x,y,z,w


def trajectory_points(tr):
    out = []
    for p in tr.joint_trajectory.points:
        t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
        out.append((float(t), [float(v) for v in p.positions]))
    return out


def validate_arm_joint_names(tr, label):
    names = list(tr.joint_trajectory.joint_names)
    if set(names) != set(ARM):
        extra = set(names) - set(ARM)
        missing = set(ARM) - set(names)
        raise SystemExit(f"{label}: arm trajectory joint mismatch; extra={extra}, missing={missing}")
    return names


def choose_low_motion_ik(m, d, target, rotation, pre, current_arm,
                         seeds=96, rng_seed=0):
    """Pick an IK branch that grasps the target with the least joint motion.

    The 7-DoF arm has many branches that all place the hand at the same pose.
    ``ik.multi_start`` chooses the lowest *pose* error, which is a tie here and
    can pick a branch that twists the wrist unnecessarily.  For a moved bottle,
    prefer the branch closest to the current measured arm pose.  The pre-grasp
    point is solved from the same branch, because the trajectory goes through
    it; both are scored.

    Returns ``(q_g, q_pre, pos_g, rot_g, pos_p, rot_p, excursion)`` or ``None``.
    """
    joints = list(ARM)
    rng = np.random.default_rng(rng_seed)
    lo = m.jnt_range[[m.joint(n).id for n in joints], 0]
    hi = m.jnt_range[[m.joint(n).id for n in joints], 1]
    candidates = []

    def try_seed(seed):
        qg, pg, rg = ik.solve(m, d, target, rotation, joints, seed, side="right",
                              max_iter=120)
        if pg > 5e-4 or rg > 1e-3:
            return
        qp, pp, rp = ik.solve(m, d, pre, rotation, joints, qg, side="right",
                              max_iter=300)
        if pp > 5e-4 or rp > 1e-3:
            return
        ex = float(max(np.max(np.abs(qg - current_arm)),
                       np.max(np.abs(qp - current_arm))))
        candidates.append((ex, float(pg + pp + rg + rp), qg, qp, pg, rg, pp, rp))

    try_seed(current_arm)
    for _ in range(seeds):
        try_seed(rng.uniform(lo, hi))
    if not candidates:
        return None
    ex, _err, qg, qp, pg, rg, pp, rp = min(candidates, key=lambda c: (c[0], c[1]))
    return qg, qp, pg, rg, pp, rp, ex


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--velocity-scale", type=float, default=0.1)
    ap.add_argument("--accel-scale", type=float, default=0.1)
    ap.add_argument("--attempts", type=int, default=30)
    ap.add_argument("--plan-time", type=float, default=30.0)
    ap.add_argument("--low-motion", action="store_true",
                    help="prefer the IK branch closest to the current arm pose "
                         "(may be rejected: its OMPL path can clip the table; "
                         "the safe default is the lowest pose-error branch)")
    args = ap.parse_args(argv)

    # ---- targets from the measured scene (local MuJoCo/URDF model, no robot)
    m, d, scene, base, quat = mb.build_scene()
    pose = ik.load_pose()
    mb.reset(m, d, pose, base, quat)
    import mujoco
    R_rest = np.array(d.xmat[m.body("right_grasp_link").id]).reshape(3, 3)
    target, R = mb.grasp_pose(scene, base)
    cos_hand = (np.trace(R @ R_rest.T) - 1.0) / 2.0
    hand_rot_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos_hand))))
    current_arm = np.array([pose[n] for n in ARM])
    pre = target + np.array([0.0, 0.0, 0.10])
    low = choose_low_motion_ik(m, d, target, R, pre, current_arm) if args.low_motion else None
    if low is not None:
        q_g, q_pre, pos_g, rot_g, pos_p, rot_p, _ = low
        print("IK branch:  lowest joint motion among 97 seeds (--low-motion)")
    else:
        q_g, pos_g, rot_g = ik.multi_start(m, d, target, R, "right", seeds=48, seed_pose=pose)
        q_pre, pos_p, rot_p = ik.solve(m, d, pre, R, ARM, q_g, side="right", max_iter=300)
        if pos_p > 5e-4:
            q_pre, pos_p, rot_p = ik.multi_start(m, d, pre, R, "right", seeds=48, seed_pose=pose)
    q_lift, pos_l, rot_l = ik.solve(
        m, d, target + np.array([0.0, 0.0, 0.08]), R, ARM, q_g, side="right", max_iter=300
    )
    if pos_l > 5e-4:
        q_lift, pos_l, rot_l = ik.multi_start(
            m, d, target + np.array([0.0, 0.0, 0.08]), R, "right", seeds=24, seed_pose=pose
        )
    print(f"grasp IK:   pos {pos_g * 1e3:.2f} mm rot {math.degrees(rot_g):.2f} deg")
    print(f"pre IK:     pos {pos_p * 1e3:.2f} mm rot {math.degrees(rot_p):.2f} deg")
    print(f"lift IK:    pos {pos_l * 1e3:.2f} mm rot {math.degrees(rot_l):.2f} deg")
    print(f"max joint change current -> pre: {np.abs(q_pre - current_arm).max():.3f} rad")
    print(f"hand rotation current -> grasp: {hand_rot_deg:.1f} deg "
          f"(a 180-deg flip means the grasp +x/-y axis is reversed, see I-12)")
    if hand_rot_deg > 120.0:
        print("WARNING: hand rotates more than 120 deg from its current pose; "
              "check the xdir sign before planning/executing (I-12)")

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import Pose, Point, Quaternion
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from moveit_msgs.msg import (
        Constraints, DisplayTrajectory, JointConstraint, PlanningSceneComponents, RobotState,
        RobotTrajectory,
    )
    from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPlanningScene

    rclpy.init()
    node = Node("g1_plan_client")
    state = {"js": None}

    def on_js(msg):
        state["js"] = msg

    node.create_subscription(JointState, "/joint_states", on_js, 10)
    plan_client = node.create_client(GetMotionPlan, "/plan_kinematic_path")
    cart_client = node.create_client(GetCartesianPath, "/compute_cartesian_path")
    scene_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    display_pub = node.create_publisher(DisplayTrajectory, "/display_planned_path", 10)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)

    def wait_until(predicate, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if predicate():
                return True
            rclpy.spin_once(node, timeout_sec=0.1)
        raise SystemExit(f"timeout waiting for {what}")

    wait_until(lambda: state["js"] is not None, 60.0, "/joint_states from g1_plan_state")
    wait_until(plan_client.service_is_ready, 60.0, "/plan_kinematic_path")
    wait_until(cart_client.service_is_ready, 60.0, "/compute_cartesian_path")
    wait_until(scene_client.service_is_ready, 60.0, "/get_planning_scene")

    # Query the maintained scene directly.  The /monitored_planning_scene topic is
    # published by RViz's monitor; with rviz:=false it never appears, so headless
    # planning used to wait 60 s and fail even though table/bottle were loaded.
    scene_ids = set()
    deadline = time.monotonic() + 30.0
    while time.monotonic() < deadline:
        req = GetPlanningScene.Request()
        req.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            | PlanningSceneComponents.WORLD_OBJECT_NAMES
        )
        future = scene_client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        resp = future.result()
        if resp is not None:
            scene_ids = {o.id for o in resp.scene.world.collision_objects}
            if {"table", "bottle"}.issubset(scene_ids):
                break
        spin_for(0.5)
    if not {"table", "bottle"}.issubset(scene_ids):
        raise SystemExit(f"planning scene has no table/bottle: {sorted(scene_ids)}")
    spin_for(1.0)  # let MoveIt consume the current state

    # full current robot state (43 joints) for the Cartesian request
    js = state["js"]
    full_names = list(js.name)
    full_pos = list(js.position)
    if set(ARM) - set(full_names) or len(full_names) < 43:
        raise SystemExit("current /joint_states lacks the 43-joint state")

    # ---- 1. OMPL plan to the pre-grasp joint configuration
    request = GetMotionPlan.Request()
    mpr = request.motion_plan_request
    mpr.group_name = "right_arm"
    mpr.num_planning_attempts = args.attempts
    mpr.allowed_planning_time = args.plan_time
    mpr.max_velocity_scaling_factor = args.velocity_scale
    mpr.max_acceleration_scaling_factor = args.accel_scale
    goal = Constraints()
    for name, value in zip(ARM, q_pre):
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = float(value)
        jc.tolerance_above = 0.01
        jc.tolerance_below = 0.01
        jc.weight = 1.0
        goal.joint_constraints.append(jc)
    mpr.goal_constraints = [goal]

    future = plan_client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=args.plan_time + 60.0)
    response = future.result()
    if response is None:
        raise SystemExit("plan_kinematic_path returned nothing")
    code = response.motion_plan_response.error_code.val
    if code != 1:
        raise SystemExit(f"plan_kinematic_path failed: error_code={code}")
    tr1 = response.motion_plan_response.trajectory
    names1 = validate_arm_joint_names(tr1, "OMPL")
    pts1 = trajectory_points(tr1)
    if len(pts1) < 2:
        raise SystemExit("OMPL plan has no usable points")
    start_dev = max(abs(a - b) for a, b in zip(pts1[0][1], current_arm))
    if start_dev > 0.05:
        raise SystemExit(f"plan start differs from current arm by {start_dev:.3f} rad")
    print(f"OMPL:       {len(pts1)} points, {pts1[-1][0]:.1f} s, start_dev {start_dev:.4f} rad")

    # ---- 2. Cartesian descent from q_pre to the grasp target
    full_pos_pre = list(full_pos)
    for name, value in zip(ARM, q_pre):
        full_pos_pre[full_names.index(name)] = float(value)
    start_rs = RobotState()
    start_rs.is_diff = False
    start_rs.joint_state.name = list(full_names)
    start_rs.joint_state.position = [float(v) for v in full_pos_pre]

    qx, qy, qz, qw = quat_from_matrix(R)
    pose_goal = Pose(
        position=Point(x=float(target[0]), y=float(target[1]), z=float(target[2])),
        orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
    )
    creq = GetCartesianPath.Request()
    creq.header.frame_id = "pelvis"
    creq.start_state = start_rs
    creq.group_name = "right_arm"
    creq.link_name = "right_grasp_link"
    creq.waypoints = [pose_goal]
    creq.max_step = 0.005
    creq.jump_threshold = 0.0
    creq.avoid_collisions = True
    creq.max_velocity_scaling_factor = args.velocity_scale
    creq.max_acceleration_scaling_factor = args.accel_scale
    future = cart_client.call_async(creq)
    rclpy.spin_until_future_complete(node, future, timeout_sec=90.0)
    cresp = future.result()
    if cresp is None:
        raise SystemExit("compute_cartesian_path returned nothing")
    if cresp.error_code.val != 1:
        raise SystemExit(f"compute_cartesian_path failed: error_code={cresp.error_code.val}")
    if cresp.fraction < 0.999:
        raise SystemExit(f"Cartesian path only {cresp.fraction * 100:.1f}% (collision?)")
    tr2 = cresp.solution
    names2 = validate_arm_joint_names(tr2, "Cartesian")
    pts2 = trajectory_points(tr2)
    if len(pts2) < 2:
        raise SystemExit("Cartesian plan has no usable points")
    print(f"Cartesian:  {len(pts2)} points, {pts2[-1][0]:.1f} s, fraction {cresp.fraction:.3f}")

    # ---- concatenate the two plans, canonical joint order, times shifted
    def reorder(names, values):
        return [values[names.index(n)] for n in ARM]

    pts1 = [(t, reorder(names1, v)) for t, v in pts1]
    pts2 = [(t, reorder(names2, v)) for t, v in pts2]
    shift = pts1[-1][0]
    # drop the duplicate junction point at t~0 of the Cartesian segment
    pts2 = [(t + shift, v) for t, v in pts2 if t > 1e-6]
    combined = [{"t": float(t), "q": [float(x) for x in v]} for t, v in (pts1 + pts2)]
    if combined[-1]["t"] <= combined[0]["t"]:
        raise SystemExit("combined trajectory has no duration")
    end_err = float(np.max(np.abs(np.array(combined[-1]["q"]) - q_g)))
    if end_err > 0.05:
        raise SystemExit(f"Cartesian end differs from q_g by {end_err:.3f} rad")

    # ---- validate against the same spirit as execute_plan.py
    peak_v = 0.0
    peak_i = 0
    for i in range(1, len(combined)):
        dt = combined[i]["t"] - combined[i - 1]["t"]
        if dt <= 1e-9:
            continue
        v = float(np.max(np.abs(np.array(combined[i]["q"]) - np.array(combined[i - 1]["q"])))) / dt
        if v > peak_v:
            peak_v = v
            peak_i = i
    # The guard in trajectory.py compares EVERY waypoint to the measured pose,
    # not just the final point.  The original version of this tool only checked
    # combined[-1], which under-reported the wrist-roll excursion of the
    # corrected plan (1.315 vs the real 1.706 rad).
    deltas = np.abs(np.array([p["q"] for p in combined]) - current_arm)
    excursion = float(deltas.max())
    excursion_i, excursion_j = np.unravel_index(int(deltas.argmax()), deltas.shape)
    excursion_joint = ARM[int(excursion_j)]
    print(f"combined:   {len(combined)} points, {combined[-1]['t']:.1f} s, "
          f"end_err {end_err:.4f} rad, max_excursion {excursion:.3f} rad "
          f"({excursion_joint} at point {int(excursion_i)}), "
          f"peak_implied_velocity {peak_v:.3f} rad/s at point {peak_i}")

    out = {
        "created_at": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
        "method": "MoveIt2 offline stack: /plan_kinematic_path (OMPL) + "
                  "/compute_cartesian_path; table+bottle in planning scene",
        "domain": "isolated ROS_DOMAIN_ID (not 0)",
        "target": {
            "grasp_height_above_table": float(mb.GRASP_HEIGHT),
            "target_dy": float(mb.TARGET_DY),
            "grasp_link_position_pelvis": [float(v) for v in target],
            "grasp_link_orientation_xyzw": [qx, qy, qz, qw],
            "q_g": [float(v) for v in q_g],
            "q_pre": [float(v) for v in q_pre],
            "q_lift": [float(v) for v in q_lift],
        },
        "hand": {"right": "open (planning assumption)", "left": "measured closed"},
        "scene": {
            "table": scene["table"],
            "bottle": scene["bottle"],
            "planning_scene_objects": sorted(scene_ids),
        },
        "joint_names": ARM,
        "points": combined,
        "validation": {
            "start_max_dev_rad": float(start_dev),
            "end_err_to_q_g_rad": end_err,
            "max_excursion_rad": excursion,
            "max_excursion_joint": excursion_joint,
            "max_excursion_point": int(excursion_i),
            "peak_implied_velocity_rad_s": float(peak_v),
            "hand_rotation_from_rest_deg": hand_rot_deg,
        },
        "current_arm": [float(v) for v in current_arm],
    }
    args.out.write_text(json.dumps(out, indent=1))
    print(f"saved {args.out}")

    # ---- show in RViz
    traj = JointTrajectory()
    traj.header.stamp = node.get_clock().now().to_msg()
    traj.joint_names = list(ARM)
    for item in combined:
        p = JointTrajectoryPoint()
        p.positions = item["q"]
        p.time_from_start.sec = int(item["t"])
        p.time_from_start.nanosec = int(round((item["t"] - int(item["t"])) * 1e9))
        traj.points.append(p)
    rt = RobotTrajectory(joint_trajectory=traj)
    start_full = RobotState()
    start_full.is_diff = False
    start_full.joint_state.name = list(full_names)
    start_full.joint_state.position = [float(v) for v in full_pos]
    robot_name = ET.parse(urdf2mjcf.DEFAULT_URDF).getroot().get("name", "")
    disp = DisplayTrajectory(model_id=robot_name, trajectory=[rt], trajectory_start=start_full)
    for _ in range(10):
        display_pub.publish(disp)
        spin_for(0.2)
    print("published plan to /display_planned_path for RViz")
    spin_for(0.5)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
