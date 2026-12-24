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

The grasp hand pose is the target.  A 7-DoF arm can reach that pose in more
than one elbow/wrist configuration, so when the Cartesian descent ends in a
different nullspace than the initial ``q_g`` IK, the endpoint is used as the
plan's ``q_g`` after its FK is verified against the grasp pose.  This matches
the live runner, which already accepts any full Cartesian path that reaches
the same target pose.  Use ``--no-accept-descent-nullspace`` to reject that
case and require the descent endpoint to equal the initial IK solution.
The endpoint must still stay within ``--max-descent-nullspace-dev`` (default
1.2 rad) of the initial ``q_g``; a larger jump means the pre-grasp and target
IK ended up in unrelated branches and is refused (2026-12-23, I-62).

By default the MoveIt planning scene uses a **long, raised table guard**:
the measured tabletop is extended sideways/forward and raised 20 mm.  That
prevents the planner from getting to the bottle by skimming or rounding the
measured table's near-right edge, and it keeps the approach independent of
how long the real table happens to be.  The measured table is not changed in
``bottle_scene.json``; only the planning collision object is enlarged.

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
import mujoco
from scipy.optimize import least_squares

WS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WS / "tools"))
sys.path.insert(0, str(WS / "src"))

import grasp_limits  # noqa: E402
import ik  # noqa: E402
import mujoco_bottle as mb  # noqa: E402
from g1_core.artifacts import (  # noqa: E402
    annotate_artifact,
    git_revision,
    write_json_atomic,
)
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE  # noqa: E402
from g1_moveit.grasp_offsets import (  # noqa: E402
    approach_staging_target,
    descent_retract_targets,
    forward_branch_comfort,
    retracted_targets,
    resolve_descent_retract,
    resolve_retractions,
)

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


def quat_xyzw_from_matrix(R) -> list:
    """Convert a rotation matrix to an (x, y, z, w) list."""
    q = np.zeros(4)
    import mujoco

    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return [float(q[1]), float(q[2]), float(q[3]), float(q[0])]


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


def build_parser() -> argparse.ArgumentParser:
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
    parser.add_argument(
        "--grasp-height-above-table", type=float, default=float(mb.GRASP_HEIGHT),
        help="grasp-link height above the table plane in metres "
             "(default 0.10).  Raise to about 0.115 to compensate the ~13 mm "
             "real-arm sag seen in the 2026-12-21 forward run while keeping "
             "the open hand clear of the continuous 10 mm table guard; the "
             "closed hand then lands near the nominal 10 cm grasp height.  "
             "I-66: with an upright palm (--approach-down-deg <= 5) the "
             "fingers extend horizontally and the open hand keeps about "
             "36-56 mm of table clearance, so a lower grasp down to 0.08 m "
             "is validated; lower heights with a tilted palm are refused.  "
             "Allowed range [0.08, 0.13] m.",
    )
    parser.add_argument(
        "--approach-down-deg", type=float, default=float(mb.APPROACH_DOWN),
        help="downward tilt of the palm approach axis in degrees (default "
             "30 deg, the validated 2026-12-21/22 orientation).  Smaller "
             "values keep the palm more upright/vertical (I-65); the grasp "
             "target position is unchanged.  Allowed range [0, 30] deg.",
    )
    parser.add_argument(
        "--target-retract-x", type=float, default=0.0,
        help="retract the grasp target this many metres towards the robot "
             "(pelvis -x) so the open hand descends behind the bottle cap "
             "(default 0 = previous behaviour; max 0.08)",
    )
    parser.add_argument(
        "--pre-grasp-retract-x", type=float, default=None,
        help="retract the pre-grasp this many metres towards the robot "
             "(default: same as --target-retract-x, i.e. a vertical descent; "
             "larger values give a diagonal descent with more cap clearance; "
             "max 0.10 and must be >= --target-retract-x)",
    )
    parser.add_argument(
        "--descent-retract-x", type=float, default=0.0,
        help="retract-then-forward descent (I-48): descend vertically at "
             "grasp_x - this many metres (pre-grasp and intermediate waypoint "
             "both retracted), then move forward to the un-retracted grasp "
             "target and close there.  Mutually exclusive with "
             "--target-retract-x/--pre-grasp-retract-x; default 0; max 0.08",
    )
    parser.add_argument(
        "--approach-staging", action="store_true",
        help="I-51: plan the closed-hand approach via a high right-side "
             "staging pose (back 0.16 m, right 0.30 m, up 0.08 m from the "
             "pre-grasp) so the hand rises on the robot's right first and "
             "then moves over the table at height.  Default off.",
    )
    parser.add_argument(
        "--side-approach", action="store_true",
        help="I-52 low side approach: the closed hand ends at a right-side "
             "pre-grasp just above the 150 mm approach guard floor; the hand "
             "opens there, descends at the right side to a low side waypoint "
             "about 5 cm above the table, then moves laterally to the grasp "
             "target and closes.  Requires --approach-table-top-margin 0.15; "
             "mutually exclusive with retraction/approach-staging.",
    )
    parser.add_argument(
        "--side-right", type=float, default=0.14,
        help="I-52: how far right (pelvis -y) of the grasp target the side "
             "pre-grasp and side-low waypoint sit (default 0.14 m)",
    )
    parser.add_argument(
        "--side-up", type=float, default=0.10,
        help="I-52: closed-hand side pre-grasp height above the grasp target "
             "(default 0.10 m; closed-hand table clearance must meet the "
             "approach guard floor)",
    )
    parser.add_argument(
        "--side-low-up", type=float, default=0.03,
        help="I-52: open-hand side-low waypoint height above the grasp target "
             "(default 0.03 m, about 5 cm table clearance)",
    )
    parser.add_argument(
        "--forward-approach", action="store_true",
        help="I-53 forward/sagittal approach: choose the pre-grasp IK "
             "branch closest to the current rest pose (largest joint-limit "
             "margin, shoulder roll near rest) so the closed hand rises "
             "forward (+X) to the pre-grasp instead of abducting to the "
             "upper right.  Default off.",
    )
    parser.add_argument("--velocity-scale", type=float, default=0.1)
    parser.add_argument("--accel-scale", type=float, default=0.1)
    parser.add_argument("--attempts", type=int, default=30)
    parser.add_argument("--plan-time", type=float, default=30.0)
    parser.add_argument(
        "--ompl-retries", type=int, default=3,
        help="retry the closed-hand OMPL approach this many times when "
             "MoveIt rejects the returned path (error_code=-2, e.g. an "
             "interpolated state clips the table guard); default 3",
    )
    parser.add_argument("--max-segment-excursion", type=float,
                        default=DEFAULT_SAFETY_PROFILE.max_segment_excursion_rad)
    parser.add_argument("--max-segment-duration", type=float,
                        default=DEFAULT_SAFETY_PROFILE.max_segment_duration_s)
    parser.add_argument(
        "--table-guard",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="plan against a longer, raised table guard (default; use "
             "--no-table-guard for the measured table only)",
    )
    parser.add_argument(
        "--accept-descent-nullspace",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="accept a different 7-DoF nullspace at the Cartesian descent "
             "endpoint if its FK still matches the grasp pose; update q_g to "
             "that endpoint (default; use --no-accept-descent-nullspace for "
             "the old strict joint-space equality check)",
    )
    parser.add_argument(
        "--max-descent-nullspace-dev",
        type=float,
        default=1.2,
        help="largest accepted max-joint deviation (rad) between the initial "
             "q_g IK solution and the Cartesian descent endpoint (default "
             "1.2; the successful 2026-12-21 plans were 0.79-0.87 rad, the "
             "2026-12-23 branch-flip plan was 2.35 rad).  A larger value is "
             "refused as a branch discontinuity; only has an effect while "
             "the descent endpoint is accepted as another nullspace",
    )
    parser.add_argument(
        "--table-top-margin", type=float,
        default=DEFAULT_SAFETY_PROFILE.plan_table_guard_margin_m,
        help="raise the planning tabletop by this many metres (default 0.020)",
    )
    parser.add_argument(
        "--approach-table-top-margin", type=float, default=0.20,
        help="tabletop guard margin used for the closed-hand approach only "
             "(default 0.20 m); the descent later switches back to "
             "--table-top-margin",
    )
    parser.add_argument(
        "--approach-back-x", type=float, default=0.0,
        help="extend the raised approach table guard this many metres behind "
             "the measured table edge (towards the robot), so the closed "
             "hand cannot dip low behind the visible edge during the "
             "approach; only the approach guard is extended, not the "
             "descent guard (default 0)",
    )
    parser.add_argument(
        "--long-table-y", type=float, default=1.0,
        help="the guard table covers at least y in [-this, +this] (default 1.0 m)",
    )
    parser.add_argument(
        "--long-table-x-max", type=float, default=1.2,
        help="the guard table extends to at least this x (default 1.2 m)",
    )
    return parser


def validate_options(args) -> tuple[float, float, float]:
    """Validate planner options before ROS/MoveIt are touched (I-65/I-66).

    Returns ``(target_retract_x, pre_grasp_retract_x, descent_retract_x)``.
    Kept pure so the shared grasp-height/tilt limits and their error ordering
    can be unit-tested without launching the offline stack.
    """
    try:
        target_retract_x, pre_grasp_retract_x = resolve_retractions(
            args.target_retract_x, args.pre_grasp_retract_x
        )
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    try:
        descent_retract_x = resolve_descent_retract(
            args.descent_retract_x,
            args.target_retract_x,
            args.pre_grasp_retract_x,
        )
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    if descent_retract_x > 0.0:
        # I-48: the close point stays un-retracted; only the descent is
        # retracted.  The pre-grasp sits directly above the retract waypoint.
        target_retract_x = 0.0
        pre_grasp_retract_x = descent_retract_x
    if args.side_approach:
        if (
            descent_retract_x > 0.0
            or target_retract_x > 0.0
            or pre_grasp_retract_x > 0.0
            or args.approach_staging
        ):
            raise SystemExit(
                "--side-approach is mutually exclusive with "
                "--descent-retract-x/--target-retract-x/"
                "--pre-grasp-retract-x/--approach-staging"
            )
        if args.side_right <= 0.0 or args.side_right > 0.30:
            raise SystemExit("--side-right must be in (0, 0.30] m")
        if args.side_up <= 0.0 or args.side_up > 0.30:
            raise SystemExit("--side-up must be in (0, 0.30] m")
        if args.side_low_up < 0.0 or args.side_low_up > args.side_up:
            raise SystemExit("--side-low-up must be in [0, --side-up]")
        if args.approach_table_top_margin < 0.15 - 1e-9:
            raise SystemExit(
                "--side-approach requires --approach-table-top-margin >= "
                "0.15 m (the hard approach-guard floor)"
            )
    if args.table_top_margin < 0.0:
        raise SystemExit("--table-top-margin must be >= 0")
    # I-65/I-66: shared validator checks the tilt range first, then the
    # height range, then the upright-palm rule for heights below 0.10 m.
    try:
        grasp_limits.resolve_grasp_pose(
            args.grasp_height_above_table, args.approach_down_deg
        )
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    if args.approach_back_x < 0.0 or args.approach_back_x > 0.30:
        raise SystemExit("--approach-back-x must be in [0, 0.30] m")
    if args.ompl_retries < 1:
        raise SystemExit("--ompl-retries must be >= 1")
    if args.long_table_y <= 0.0 or args.long_table_x_max <= 0.0:
        raise SystemExit("--long-table-y/--long-table-x-max must be > 0")

    return target_retract_x, pre_grasp_retract_x, descent_retract_x


def main(argv=None) -> int:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from moveit_msgs.msg import Constraints, JointConstraint, RobotState
    from moveit_msgs.srv import (
        ApplyPlanningScene,
        GetCartesianPath,
        GetMotionPlan,
        GetPlanningScene,
        GetStateValidity,
    )
    from geometry_msgs.msg import Point, Pose, Quaternion
    from moveit_msgs.msg import PlanningSceneComponents

    global node, validity_client

    args = build_parser().parse_args(argv)
    target_retract_x, pre_grasp_retract_x, descent_retract_x = validate_options(args)
    os_env = __import__("os").environ
    if os_env.get("ROS_DOMAIN_ID", "0") in ("", "0"):
        raise SystemExit("refusing to run on ROS_DOMAIN_ID=0; use the offline domain")

    source = json.loads(args.source_plan.read_text())
    source_target = np.array(source["target"]["grasp_link_position_pelvis"], float)
    source_R = rot_from_quat_xyzw(source["target"]["grasp_link_orientation_xyzw"])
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
    apply_scene_client = node.create_client(
        ApplyPlanningScene, "/apply_planning_scene"
    )
    validity_client = node.create_client(GetStateValidity, "/check_state_validity")

    try:
        wait_until(lambda: state_holder["js"] is not None, 60.0,
                   "/joint_states from g1_plan_state")
        wait_until(plan_client.service_is_ready, 60.0, "/plan_kinematic_path")
        wait_until(cart_client.service_is_ready, 60.0, "/compute_cartesian_path")
        wait_until(scene_client.service_is_ready, 60.0, "/get_planning_scene")
        wait_until(apply_scene_client.service_is_ready, 60.0, "/apply_planning_scene")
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

        table_guard = {"enabled": False}
        approach_table_guard = {"enabled": False}
        if args.table_guard:
            from moveit_msgs.msg import PlanningScene, PlanningSceneWorld
            from moveit_plan_state import make_table_object

            scene_for_guard = json.loads((FIXTURES / "bottle_scene.json").read_text())
            t = scene_for_guard["table"]
            x_min = float(t["x_min"])
            x_max = max(float(t["x_max"]), float(args.long_table_x_max))
            y_min = min(float(t.get("y_min", -0.35)), -float(args.long_table_y))
            y_max = max(float(t.get("y_max", 0.35)), float(args.long_table_y))
            # I-30: the measured table x_min is the minimum x of depth inliers,
            # so a truncated/occluded near edge can silently under-approximate
            # the table (2026-12-19: x_min measured 0.333 while the bottle at
            # 0.333 was visibly supported in front of it; MuJoCo replay dropped
            # the bottle off the guard edge for ~30 s).  The bottle stands on
            # the table, so never let the guard start short of the bottle
            # footprint plus a 20 mm margin; extending toward the robot is
            # conservative (more collision volume, never less).
            try:
                b = scene_for_guard["bottle"]
                bottle_x = float(b["axis_base_xy"][0])
                bottle_r = float(b["body_radius_m"])
                footprint_x_min = bottle_x - bottle_r - 0.020
                if footprint_x_min < x_min:
                    print(
                        f"table guard x_min extended from {x_min:.3f} to "
                        f"{footprint_x_min:.3f} m to cover the bottle footprint "
                        f"(x={bottle_x:.3f}, r={bottle_r:.4f})"
                    )
                    x_min = footprint_x_min
            except (KeyError, TypeError, ValueError, IndexError):
                pass
            def apply_table_guard(margin: float, label: str,
                                  x_min_override: float | None = None):
                guard_x_min = (
                    x_min if x_min_override is None else float(x_min_override)
                )
                guarded_table = make_table_object(
                    scene_for_guard,
                    x_min=guard_x_min,
                    x_max=x_max,
                    y_min=y_min,
                    y_max=y_max,
                    top_margin_m=float(margin),
                )
                guarded_table.header.stamp = node.get_clock().now().to_msg()
                apply_request = ApplyPlanningScene.Request()
                apply_request.scene = PlanningScene(
                    is_diff=True,
                    world=PlanningSceneWorld(collision_objects=[guarded_table]),
                )
                apply_response = call(
                    apply_scene_client, apply_request, 10.0,
                    f"apply_planning_scene ({label})",
                )
                if not apply_response.success:
                    raise SystemExit(f"could not apply the {label} to MoveIt")
                for _ in range(5):
                    rclpy.spin_once(node, timeout_sec=0.1)

                # Read the table back and check that the planner actually got
                # the longer, raised box; otherwise the planned path is not
                # evidence.
                verify_request = GetPlanningScene.Request()
                verify_request.components.components = (
                    PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                    | PlanningSceneComponents.WORLD_OBJECT_NAMES
                )
                verify_response = call(
                    scene_client, verify_request, 5.0,
                    f"get_planning_scene ({label} verification)",
                )
                table_objects = [
                    obj for obj in verify_response.scene.world.collision_objects
                    if obj.id == "table"
                ]
                if len(table_objects) != 1 or not table_objects[0].primitives:
                    raise SystemExit(
                        f"{label} was applied but the table is missing"
                    )
                dims = table_objects[0].primitives[0].dimensions
                expected = [x_max - guard_x_min, y_max - y_min, 0.030]
                if len(dims) != 3 or any(
                    abs(a - b) > 1e-4 for a, b in zip(dims, expected)
                ):
                    raise SystemExit(
                        f"table guard dimensions mismatch at {label}: got "
                        f"{list(dims)}, expected {expected}"
                    )
                print(
                    f"{label}: "
                    f"x=[{guard_x_min:.3f},{x_max:.3f}] "
                    f"y=[{y_min:.3f},{y_max:.3f}] "
                    f"top +{margin * 1000:.0f} mm"
                )
                return {
                    "enabled": True,
                    "x_min": guard_x_min,
                    "x_max": x_max,
                    "y_min": y_min,
                    "y_max": y_max,
                    "top_margin_m": float(margin),
                    "note": (
                        "MoveIt was planned against this larger/raised table "
                        "box so the approach could not use the measured table's "
                        "edge or rely on sub-20-mm table clearance."
                    ),
                }

            # Keep the whole closed-hand approach above the high guard.  The
            # descent is a different phase: it must be allowed to reach the
            # low grasp pose, so it is switched to the normal 20 mm guard
            # after the approach has been planned.
            approach_margin = max(
                float(args.approach_table_top_margin),
                float(args.table_top_margin),
            )
            approach_table_guard = apply_table_guard(
                approach_margin, "approach table guard",
                x_min_override=x_min - float(args.approach_back_x),
            )
            # Placeholder until the descent phase re-applies the normal guard.
            table_guard = dict(approach_table_guard)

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

        # Always derive the target from the current measured scene.  The
        # source plan supplies IK seeds and a diagnostic comparison, not the
        # target: the bottle/table can move between runs, and the planned
        # trajectory must follow the new geometry.  Re-solve the grasp/lift IK
        # from the old values as seeds.
        model, data, scene, base, quat = mb.build_scene()
        base_target, R = mb.grasp_pose(
            scene, base, height=float(args.grasp_height_above_table),
            approach_down_deg=float(args.approach_down_deg),
        )
        print(f"palm approach down: {float(args.approach_down_deg):.1f} deg")
        print(
            "grasp height above table: "
            f"{float(args.grasp_height_above_table) * 100:.1f} cm"
            + (
                " (sag-compensated; default is 10.0 cm)"
                if abs(float(args.grasp_height_above_table) - 0.10) > 1e-9
                else ""
            )
        )
        retract_waypoint = None
        side_low_target = None
        if args.side_approach:
            target = base_target
            pre_target = base_target + np.array(
                [0.0, -float(args.side_right), float(args.side_up)]
            )
            side_low_target = base_target + np.array(
                [0.0, -float(args.side_right), float(args.side_low_up)]
            )
            print(
                "low side approach: closed-hand pre-grasp right "
                f"{args.side_right * 1000:.0f} mm / up "
                f"{args.side_up * 1000:.0f} mm; open-hand side-low waypoint "
                f"right {args.side_right * 1000:.0f} mm / up "
                f"{args.side_low_up * 1000:.0f} mm above the grasp target; "
                "then lateral move in to the target"
            )
        elif descent_retract_x > 0.0:
            target, pre_target, retract_waypoint = descent_retract_targets(
                base_target, args.pre_grasp_height, descent_retract_x
            )
            print(
                "retract-then-forward descent: pre-grasp x-"
                f"{descent_retract_x * 1000:.0f} mm / vertical descent, then "
                f"forward {descent_retract_x * 1000:.0f} mm to the grasp target"
            )
        else:
            target, pre_target = retracted_targets(
                base_target,
                args.pre_grasp_height,
                target_retract_x,
                pre_grasp_retract_x,
            )
            if target_retract_x > 0.0 or pre_grasp_retract_x > 0.0:
                print(
                    f"retracted descent: grasp target x-{target_retract_x * 1000:.0f} mm, "
                    f"pre-grasp x-{pre_grasp_retract_x * 1000:.0f} mm towards the robot"
                )
        target_err = float(np.linalg.norm(source_target - target))
        rot_err = float(np.linalg.norm(ik._axis_angle(source_R @ R.T)))
        print(f"source target vs current scene: pos {target_err * 1000:.2f} mm, "
              f"rot {math.degrees(rot_err):.3f} deg")
        if target_err > 1e-3 or rot_err > 2e-3:
            print("source target is stale; planning to the target derived from "
                  "the current scene")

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

        forward_branch_seed = None
        forward_branch_score = None
        if args.forward_approach:
            jids = [model.joint(n).id for n in ARM]
            lo = model.jnt_range[jids, 0]
            hi = model.jnt_range[jids, 1]
            branches = []
            rejected = 0
            rng = np.random.default_rng(53)
            seed_list = [
                ("q_g", q_g), ("current_arm", current_arm), ("q_lift", q_lift),
            ] + [
                (f"random_{i}", rng.uniform(lo, hi))
                for i in range(1, 161)
            ]
            for seed_label, seed in seed_list:
                mb.reset(model, data, pose, base, quat)
                qc, pc, rc = ik.solve(
                    model, data, pre_target, R, ARM, seed,
                    side="right", max_iter=1200,
                )
                if pc > 5e-4 or rc > 2e-3:
                    rejected += 1
                    continue
                qc = np.asarray(qc, float)
                margin = float(min(np.min(qc - lo), np.min(hi - qc)))
                # Reject branches that swing the shoulder roll to the left /
                # far outward; those are the upper-right/awkward postures.
                if not (-0.90 <= float(qc[1]) <= 0.05):
                    rejected += 1
                    continue
                if margin < 0.06:
                    rejected += 1
                    continue
                # Keep the shoulder roll near the current rest value so the
                # arm does not abduct to the upper right during the lift, and
                # keep the wrist roll / shoulder yaw in the same branch as the
                # initial target IK q_g (I-62, 2026-12-23 branch flip).
                comfort = forward_branch_comfort(
                    margin, qc, current_arm, q_g
                )
                if any(
                    float(np.max(np.abs(qc - other[3]))) < 0.08
                    for other in branches
                ):
                    continue
                branches.append((comfort, margin, seed_label, qc, pc, rc))
            if not branches:
                raise SystemExit("forward pre-grasp IK did not converge")
            print(
                f"  pre-grasp IK search: {len(branches)} comfortable "
                f"branch(es), {rejected} rejected (limits/shoulder roll)"
            )
            branches.sort(key=lambda item: item[0], reverse=True)
            for comfort, margin, seed_label, qc, pc, rc in branches[:5]:
                print(
                    f"  pre-grasp IK branch seed={seed_label}: "
                    f"comfort {comfort:.3f}, limit margin {margin:.3f}, "
                    f"q={[round(float(v), 3) for v in qc]}"
                )
            selected = None
            for candidate in branches[:20]:
                comfort, margin, seed_label, qc, pc, rc = candidate
                state_c = make_state(
                    full_names, full_positions, qc, closed_right_hand,
                    right_hand_names,
                )
                state_o = make_state(
                    full_names, full_positions, qc,
                    [0.0] * len(FINGERS), right_hand_names,
                )
                valid_c = state_validity(
                    state_c, f"forward pre-grasp candidate {seed_label} closed"
                )
                valid_o = state_validity(
                    state_o, f"forward pre-grasp candidate {seed_label} open"
                )
                if valid_c.valid and valid_o.valid:
                    selected = candidate
                    break
            if selected is None:
                raise SystemExit(
                    "no collision-free forward pre-grasp IK branch found"
                )
            comfort, margin, seed_label, q_pre, pre_pos, pre_rot = selected
            forward_branch_seed = str(seed_label)
            forward_branch_score = float(comfort)
            print(
                "forward approach: selected pre-grasp branch seeded from "
                f"{seed_label} (limit margin {margin:.3f}, comfort "
                f"{comfort:.3f})"
            )
        else:
            q_pre, pre_pos, pre_rot = ik.solve(
                model, data, pre_target, R, ARM, q_g,
                side="right", max_iter=600,
            )
        if args.side_approach:
            print(
                "side pre-grasp IK: "
                f"pos {pre_pos * 1000:.2f} mm, rot "
                f"{math.degrees(pre_rot):.2f} deg"
            )
        else:
            print(
                f"pre-grasp {args.pre_grasp_height * 100:.1f} cm IK: "
                f"pos {pre_pos * 1000:.2f} mm, rot "
                f"{math.degrees(pre_rot):.2f} deg"
            )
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

        # ---- I-53: forward/sagittal lift stages (orientation-free positions)
        forward_stages = []
        if args.forward_approach:
            grasp_body = model.body("right_grasp_link").id
            jids = [model.joint(n).id for n in ARM]
            lo = model.jnt_range[jids, 0]
            hi = model.jnt_range[jids, 1]

            def fk_stage(q):
                mb.reset(model, data, pose, base, quat)
                for n, v in zip(ARM, q):
                    data.qpos[model.jnt_qposadr[model.joint(n).id]] = float(v)
                for f, v in zip(FINGERS, closed_right_hand):
                    data.qpos[model.jnt_qposadr[
                        model.joint(f"right_hand_{f}_joint").id
                    ]] = float(v)
                mujoco.mj_forward(model, data)
                return (
                    data.xpos[grasp_body].copy(),
                    data.xmat[grasp_body].reshape(3, 3).copy(),
                )

            def solve_forward_stage(target_pos, seed, q_ref, orient_weight):
                def residual(q):
                    p, rq = fk_stage(q)
                    parts = [p - target_pos]
                    if orient_weight > 0.0:
                        parts.append(
                            orient_weight * ik._axis_angle(R @ rq.T)
                        )
                    parts.append(0.02 * (np.asarray(q) - np.asarray(q_ref)))
                    return np.concatenate(parts)

                out = least_squares(
                    residual, np.asarray(seed, float), bounds=(lo, hi),
                    max_nfev=500,
                )
                q = np.asarray(out.x, float)
                p, rq = fk_stage(q)
                err = float(np.linalg.norm(p - target_pos))
                return q, p, rq, err

            stage_specs = [
                (
                    "2/4 forward lift",
                    target + np.array([-0.20, -0.02, 0.16]),
                    0.0, current_arm, current_arm,
                ),
                (
                    "3/4 rise above table",
                    target + np.array([-0.10, 0.0, 0.18]),
                    0.0, current_arm, current_arm,
                ),
            ]
            # I-54: first step is a moderate wind-up like the reference image:
            # elbow raised, hand pulled back near the right hip.  The exact
            # picture needs the shoulder roll near its -2.25 rad limit; this
            # pose uses -1.37 rad and keeps clear of the table/body.
            windup_q = np.array(
                [0.66, -1.37, 0.09, 0.45, 0.02, -0.54, 0.18], float
            )
            p_w, _r_w = fk_stage(windup_q)
            print(
                "forward stage 1/4 wind-up (moderate): grasp pos "
                f"{[round(float(v), 3) for v in p_w]}, q="
                f"{[round(float(v), 3) for v in windup_q]}"
            )
            state_w = make_state(
                full_names, full_positions, windup_q, closed_right_hand,
                right_hand_names,
            )
            print("forward 1/4 wind-up collision check (hand closed):")
            valid_w = state_validity(
                state_w, "forward 1/4 wind-up (hand closed)"
            )
            if not valid_w.valid:
                raise SystemExit(
                    "forward wind-up pose is invalid with the hand closed; "
                    "refusing"
                )
            forward_stages.append(
                (windup_q, p_w, state_w, "1/4 wind-up: elbow up, hand at hip")
            )
            for label, stage_pos, orient_w, seed, q_ref in stage_specs:
                q_s, p_s, r_s, err = solve_forward_stage(
                    stage_pos, seed, q_ref, orient_w
                )
                print(
                    f"forward stage {label}: target "
                    f"{[round(float(v), 3) for v in stage_pos]}, pos err "
                    f"{err * 1000:.1f} mm, q="
                    f"{[round(float(v), 3) for v in q_s]}"
                )
                if err > 0.01:
                    raise SystemExit(
                        f"forward stage {label} position IK did not converge"
                    )
                state_s = make_state(
                    full_names, full_positions, q_s, closed_right_hand,
                    right_hand_names,
                )
                print(f"forward {label} collision check (hand closed):")
                valid_s = state_validity(
                    state_s, f"forward {label} (hand closed)"
                )
                if not valid_s.valid:
                    raise SystemExit(
                        f"forward {label} is invalid with the hand closed; "
                        "refusing"
                    )
                forward_stages.append((q_s, p_s, state_s, label))

        # ---- I-51: optional high right-side staging before moving over table
        staging_target = None
        q_stage = None
        state_stage_closed = None
        if args.approach_staging:
            staging_target = approach_staging_target(pre_target)
            q_stage, stage_pos_err, stage_rot_err = ik.solve(
                model, data, staging_target, R, ARM, current_arm,
                side="right", max_iter=1200,
            )
            q_stage = np.asarray(q_stage, float)
            print(
                "approach staging target (high/right): "
                f"{[round(float(v), 4) for v in staging_target]}; IK pos "
                f"{stage_pos_err * 1000:.2f} mm, rot "
                f"{math.degrees(stage_rot_err):.2f} deg; q="
                f"{[round(float(v), 3) for v in q_stage]}"
            )
            if stage_pos_err > 5e-4 or stage_rot_err > 2e-3:
                raise SystemExit("approach staging IK did not converge")
            state_stage_closed = make_state(
                full_names, full_positions, q_stage, closed_right_hand,
                right_hand_names,
            )
            print("staging-pose collision check (hand closed):")
            stage_validity = state_validity(
                state_stage_closed, "staging pose (hand closed)"
            )
            if not stage_validity.valid:
                raise SystemExit(
                    "high right-side staging pose is invalid with the hand "
                    "closed; refusing (try --no-approach-staging or adjust "
                    "the target)"
                )

        # ---- OMPL with the hand closed
        def plan_approach_leg(start_state, start_q, goal_q, leg_label):
            request = GetMotionPlan.Request()
            mpr = request.motion_plan_request
            mpr.group_name = "right_arm"
            mpr.num_planning_attempts = args.attempts
            mpr.allowed_planning_time = args.plan_time
            mpr.max_velocity_scaling_factor = args.velocity_scale
            mpr.max_acceleration_scaling_factor = args.accel_scale
            mpr.start_state = start_state
            goal = Constraints()
            for name, value in zip(ARM, goal_q):
                constraint = JointConstraint()
                constraint.joint_name = name
                constraint.position = float(value)
                constraint.tolerance_above = 0.01
                constraint.tolerance_below = 0.01
                constraint.weight = 1.0
                goal.joint_constraints.append(constraint)
            mpr.goal_constraints = [goal]
            response = None
            code = None
            for attempt in range(1, args.ompl_retries + 1):
                response = call(
                    plan_client, request, args.plan_time + 60.0,
                    f"plan_kinematic_path (closed-hand {leg_label})",
                )
                code = response.motion_plan_response.error_code.val
                if code == 1:
                    break
                if attempt < args.ompl_retries:
                    print(
                        f"  OMPL {leg_label} attempt {attempt}/"
                        f"{args.ompl_retries} returned error_code={code}; "
                        "retrying"
                    )
            if code != 1:
                raise SystemExit(
                    f"plan_kinematic_path ({leg_label}) failed: "
                    f"error_code={code} after {args.ompl_retries} attempt(s)"
                )
            tr = response.motion_plan_response.trajectory
            names = list(tr.joint_trajectory.joint_names)
            if set(names) != set(ARM):
                raise SystemExit(f"OMPL joint mismatch ({leg_label}): {names}")
            points = canonical(trajectory_points(tr), names)
            if len(points) < 2:
                raise SystemExit(
                    f"OMPL {leg_label} plan has no usable points"
                )
            start_dev = max(
                abs(a - b) for a, b in zip(points[0][1], start_q)
            )
            end_dev = max(
                abs(a - b) for a, b in zip(points[-1][1], goal_q)
            )
            print(
                f"  OMPL {leg_label}: {len(points)} points, "
                f"{points[-1][0]:.2f} s, start_dev {start_dev:.4f} rad, "
                f"end_dev {end_dev:.4f} rad"
            )
            if start_dev > 0.05 or end_dev > 0.05:
                raise SystemExit(
                    f"OMPL {leg_label} start/end does not match the "
                    "measured state/goal"
                )
            return points

        if args.forward_approach:
            print(
                "planning closed-hand approach via forward sagittal stages "
                "(+X lift, then palm over the table) ..."
            )
            legs = []
            prev_state = state_current_closed
            prev_q = current_arm
            for q_s, _p_s, state_s, label in forward_stages:
                legs.append(
                    plan_approach_leg(prev_state, prev_q, q_s, label)
                )
                prev_state = state_s
                prev_q = q_s
            legs.append(
                plan_approach_leg(
                    prev_state, prev_q, q_pre, "4/4 palm over bottle"
                )
            )
        elif args.approach_staging:
            print(
                "planning closed-hand approach via high right-side staging "
                "pose ..."
            )
            legs = [
                plan_approach_leg(
                    state_current_closed, current_arm, q_stage, "staging"
                ),
                plan_approach_leg(
                    state_stage_closed, q_stage, q_pre, "pre-grasp"
                ),
            ]
        else:
            print("planning closed-hand approach ...")
            legs = [
                plan_approach_leg(
                    state_current_closed, current_arm, q_pre, "pre-grasp"
                )
            ]
        # Keep an explicit segment boundary at each leg end so the live runner
        # gets the staging pose as a checkpoint (it plans OMPL to checkpoints).
        approach_points = []
        approach_segments = []
        time_offset = 0.0
        for leg_index, leg in enumerate(legs):
            leg_local = [
                {"t": float(t), "q": [float(v) for v in q]} for t, q in leg
            ]
            leg_pieces = split_stage(
                "approach_closed", leg_local,
                max_excursion=args.max_segment_excursion,
                max_duration=args.max_segment_duration,
            )
            for piece in leg_pieces:
                renumbered = dict(piece)
                renumbered["name"] = (
                    f"approach_closed_{len(approach_segments) + 1}"
                )
                approach_segments.append(renumbered)
            base_t = float(leg[0][0])
            start_index = 0 if leg_index == 0 else 1
            for t, q in leg[start_index:]:
                approach_points.append({
                    "t": time_offset + (float(t) - base_t),
                    "q": [float(v) for v in q],
                })
            time_offset = approach_points[-1]["t"]

        # The high approach guard would reject the low grasp pose.  Switch the
        # planning scene to the normal descent guard only after the high
        # closed-hand approach is complete.
        descent_guard_validity = open_validity
        if args.table_guard:
            print("switching to the descent table guard ...")
            table_guard = apply_table_guard(
                float(args.table_top_margin), "descent table guard"
            )
            descent_guard_validity = state_validity(
                state_pre_open, "pre-grasp (descent guard, hand open)"
            )
            if not descent_guard_validity.valid:
                raise SystemExit(
                    "pre-grasp is invalid with the hand open under the "
                    "descent table guard; refusing"
                )

        q_side_low = None
        if side_low_target is not None:
            q_side_low, side_pos, side_rot = ik.solve(
                model, data, side_low_target, R, ARM, q_g,
                side="right", max_iter=1000,
            )
            print(
                "side-low waypoint IK: "
                f"pos {side_pos * 1000:.2f} mm, rot "
                f"{math.degrees(side_rot):.2f} deg; q="
                f"{[round(float(v), 3) for v in q_side_low]}"
            )
            if side_pos > 5e-4 or side_rot > 2e-3:
                raise SystemExit("side-low waypoint IK did not converge")
            state_side_open = make_state(
                full_names, full_positions, q_side_low, open_hand,
                right_hand_names,
            )
            print("side-low waypoint collision check (hand open, descent guard):")
            side_validity = state_validity(
                state_side_open, "side-low waypoint (hand open)"
            )
            if not side_validity.valid:
                raise SystemExit(
                    "side-low waypoint is invalid with the hand open under "
                    "the descent table guard; refusing"
                )

        # ---- Cartesian descent with the hand open
        print("planning open-hand Cartesian descent ...")
        qx, qy, qz, qw = quat_xyzw_from_matrix(R)
        pose_goal = Pose(
            position=Point(x=float(target[0]), y=float(target[1]), z=float(target[2])),
            orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
        )
        waypoints = [pose_goal]
        if side_low_target is not None:
            pose_side = Pose(
                position=Point(
                    x=float(side_low_target[0]),
                    y=float(side_low_target[1]),
                    z=float(side_low_target[2]),
                ),
                orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
            )
            waypoints = [pose_side, pose_goal]
            print(
                "open-hand descent: descend at the right side to the low "
                "waypoint, then move laterally in to the grasp target"
            )
        elif retract_waypoint is not None:
            pose_retract = Pose(
                position=Point(
                    x=float(retract_waypoint[0]),
                    y=float(retract_waypoint[1]),
                    z=float(retract_waypoint[2]),
                ),
                orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
            )
            waypoints = [pose_retract, pose_goal]
        creq = GetCartesianPath.Request()
        creq.header.frame_id = "pelvis"
        creq.start_state = state_pre_open
        creq.group_name = "right_arm"
        creq.link_name = "right_grasp_link"
        creq.waypoints = waypoints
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
        if descent_start > 0.05:
            raise SystemExit("Cartesian start does not match q_pre")
        if descent_end > float(args.max_descent_nullspace_dev):
            raise SystemExit(
                "Cartesian descent ends "
                f"{descent_end:.3f} rad from the initial q_g, over the "
                f"{float(args.max_descent_nullspace_dev):.3f} rad branch-"
                "continuity limit (I-62); refusing to accept an unrelated "
                "pre-grasp/target branch.  Re-plan after checking the "
                "forward pre-grasp branch."
            )
        if descent_end > 0.05:
            if not args.accept_descent_nullspace:
                raise SystemExit(
                    "Cartesian end does not match q_g (and "
                    "--no-accept-descent-nullspace is active)"
                )
            endpoint = np.array(points2[-1][1], float)
            end_pos_err, end_rot_err = pose_errors(
                model, data, pose, base, quat, endpoint, target, R
            )
            print(
                "  descent endpoint is another 7-DoF nullspace: "
                f"FK pos {end_pos_err * 1000:.2f} mm, "
                f"rot {math.degrees(end_rot_err):.2f} deg"
            )
            if end_pos_err > 1e-3 or end_rot_err > 5e-3:
                raise SystemExit(
                    "Cartesian descent endpoint does not reach the grasp pose "
                    f"(pos {end_pos_err * 1000:.2f} mm, "
                    f"rot {math.degrees(end_rot_err):.2f} deg)"
                )
            q_g = endpoint
            g_pos, g_rot = end_pos_err, end_rot_err
            q_lift, lift_pos, lift_rot = ik.solve(
                model, data, target + np.array([0.0, 0.0, 0.08]), R, ARM,
                q_g, side="right", max_iter=600
            )
            print(
                "  re-solved q_lift from the actual q_g: "
                f"pos {lift_pos * 1000:.2f} mm, "
                f"rot {math.degrees(lift_rot):.2f} deg"
            )
            if lift_pos > 5e-4 or lift_rot > 2e-3:
                raise SystemExit("lift IK did not converge from the actual q_g")
        descent_points = [
            {"t": float(t), "q": [float(v) for v in q]} for t, q in points2
        ]

        stages = []
        for name, kind, hand, pts in (
            ("approach_closed", "joint_space", "closed", approach_points),
            ("descend_open", "cartesian", "open", descent_points),
        ):
            if name == "approach_closed":
                pieces = approach_segments
            else:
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
                      "Cartesian descent with hand open; high elevated table "
                      "guard for the approach and normal guard for the descent",
            "domain": "isolated ROS_DOMAIN_ID (not 0)",
            "source_plan": str(args.source_plan),
            "target": {
                "grasp_height_above_table": float(args.grasp_height_above_table),
                "approach_down_deg": float(args.approach_down_deg),
                "target_dy": float(mb.TARGET_DY),
                "target_retract_x_m": float(target_retract_x),
                "pre_grasp_retract_x_m": float(pre_grasp_retract_x),
                "descent_retract_x_m": float(descent_retract_x),
                "approach_staging": bool(args.approach_staging),
                "approach_staging_position_pelvis": (
                    [float(v) for v in staging_target]
                    if staging_target is not None else None
                ),
                "approach_staging_q": (
                    [float(v) for v in q_stage]
                    if q_stage is not None else None
                ),
                "side_approach": bool(args.side_approach),
                "forward_approach": bool(args.forward_approach),
                "forward_stage_positions_pelvis": [
                    [float(v) for v in item[1]] for item in forward_stages
                ],
                "forward_stage_q": [
                    [float(v) for v in item[0]] for item in forward_stages
                ],
                "forward_stage_labels": [
                    str(item[3]) for item in forward_stages
                ],
                "side_approach_right_m": (
                    float(args.side_right) if args.side_approach else None
                ),
                "side_approach_up_m": (
                    float(args.side_up) if args.side_approach else None
                ),
                "side_approach_low_up_m": (
                    float(args.side_low_up) if args.side_approach else None
                ),
                "side_approach_side_low_position_pelvis": (
                    [float(v) for v in side_low_target]
                    if side_low_target is not None else None
                ),
                "side_approach_side_low_q": (
                    [float(v) for v in q_side_low]
                    if q_side_low is not None else None
                ),
                "grasp_link_position_pelvis": [float(v) for v in target],
                "grasp_link_orientation_xyzw": quat_xyzw_from_matrix(R),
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
                "measured_at": scene.get("measured_at"),
                "table": scene["table"],
                "bottle": scene["bottle"],
                "planning_scene_objects": sorted(scene_ids),
            },
            "table_guard": table_guard,
            "approach_table_guard": approach_table_guard,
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
                "descent_endpoint_nullspace_adjusted": bool(descent_end > 0.05),
                "descent_endpoint_nullspace_dev_rad": float(descent_end),
                "descent_endpoint_max_nullspace_dev_rad": float(
                    args.max_descent_nullspace_dev
                ),
                "forward_pre_grasp_branch_seed": forward_branch_seed,
                "forward_pre_grasp_branch_score": forward_branch_score,
                "q_pre_fk_err_m": pre_pos_err,
                "q_pre_fk_rot_err_rad": pre_rot_err,
                "pre_grasp_closed_hand_valid": bool(closed_validity.valid),
                "pre_grasp_open_hand_valid": bool(open_validity.valid),
                "pre_grasp_open_hand_valid_descent_guard": bool(
                    descent_guard_validity.valid
                ),
                "pre_grasp_closed_contacts": [
                    f"{c.contact_body_1} x {c.contact_body_2}" for c in closed_validity.contacts
                ],
                "pre_grasp_open_contacts": [
                    f"{c.contact_body_1} x {c.contact_body_2}" for c in open_validity.contacts
                ],
                "pre_grasp_open_contacts_descent_guard": [
                    f"{c.contact_body_1} x {c.contact_body_2}"
                    for c in descent_guard_validity.contacts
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
        out = annotate_artifact(
            out,
            kind="staged_plan",
            producer="tools/moveit_plan_staged.py",
            safety_profile=DEFAULT_SAFETY_PROFILE,
            provenance={"code": git_revision(WS)},
        )
        write_json_atomic(args.out, out)
        print(f"saved {args.out}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
