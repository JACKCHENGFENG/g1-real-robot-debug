#!/usr/bin/env python3
"""Execute a MoveIt2 plan on a real G1 through the validated /arm_sdk bridge.

The safe path this implements:

    move_group plans  ->  THIS SCRIPT VALIDATES  ->  FollowJointTrajectory
                          (nothing is sent unless
                           every check passes)

Checks applied before a single byte reaches the robot:

* every joint in the plan belongs to the /arm_sdk set (never the legs);
* every waypoint is inside the URDF joint limits;
* timestamps are strictly increasing;
* the first waypoint matches the *measured* pose (a plan that starts somewhere
  else means move_group's idea of the robot is stale -- the classic way to get
  a sudden jump);
* implied joint velocity between consecutive waypoints is under ``--max-vel``;
* total duration is under ``--max-duration``.

If any check fails the script prints why and exits without transmitting.

    # plan and show, send nothing
    ros2 run g1_moveit execute_plan --delta left_elbow_joint=0.10

    # do it
    ros2 run g1_moveit execute_plan --delta left_elbow_joint=0.10 --yes

By default it plans out, executes, then plans *back* and executes, so the robot
ends where it started. Use ``--no-return`` to skip that.
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import numpy as np

from . import trajectory as tj

try:
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from moveit_msgs.msg import Constraints, JointConstraint
    from moveit_msgs.srv import GetMotionPlan
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "MoveIt2 / ROS 2 not importable. Source /opt/ros/humble/setup.bash, "
        "~/unitree_ros2/cyclonedds_ws/install/setup.bash, then retry."
    ) from exc


class PlanRejected(RuntimeError):
    """A plan that must not be executed."""


# --------------------------------------------------------------------------
# Validation -- the part that keeps this safe
# --------------------------------------------------------------------------

def validate_plan(msg, measured: dict[str, float], dof: int = 29,
                  max_velocity: float = 0.6, max_duration: float = 20.0,
                  start_tolerance: float = 0.05) -> dict:
    """Raise :class:`PlanRejected` unless every safety check passes."""
    names = list(msg.joint_names)
    if not names:
        raise PlanRejected("plan has no joint names")

    allowed = {tj.URDF_JOINT_NAMES[i] for i in tj.arm_sdk_joints(dof)}
    illegal = [n for n in names if n not in allowed]
    if illegal:
        raise PlanRejected(f"plan drives joints outside /arm_sdk: {illegal}")

    points = list(msg.points)
    if len(points) < 2:
        raise PlanRejected(f"plan has {len(points)} point(s); need at least 2")

    times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in points]
    if any(b <= a for a, b in zip(times, times[1:])):
        raise PlanRejected(f"timestamps are not strictly increasing: {times}")

    duration = times[-1]
    if duration > max_duration:
        raise PlanRejected(f"plan is {duration:.1f}s, over the {max_duration:.1f}s cap")

    for k, point in enumerate(points):
        if len(point.positions) != len(names):
            raise PlanRejected(
                f"point {k} has {len(point.positions)} positions for {len(names)} joints"
            )
        for name, value in zip(names, point.positions):
            idx = tj.URDF_JOINT_NAMES.index(name)
            lo, hi = tj.JOINT_LIMITS[idx]
            if not (lo <= value <= hi):
                raise PlanRejected(f"point {k}: {name}={value:+.4f} outside [{lo:+.4f}, {hi:+.4f}]")

    missing = [n for n in names if n not in measured]
    if missing:
        raise PlanRejected(f"no measured value for {missing}")

    worst_start = 0.0
    worst_joint = ""
    for name, value in zip(names, points[0].positions):
        delta = abs(value - measured[name])
        if delta > worst_start:
            worst_start, worst_joint = delta, name
    if worst_start > start_tolerance:
        raise PlanRejected(
            f"plan starts {worst_start:.3f} rad away from the measured pose at "
            f"{worst_joint} (tolerance {start_tolerance:.3f}); move_group's "
            f"current state is probably stale"
        )

    peak_velocity = 0.0
    peak_joint = ""
    for k in range(1, len(points)):
        dt = times[k] - times[k - 1]
        if dt <= 0:
            continue
        for name, a, b in zip(names, points[k - 1].positions, points[k].positions):
            v = abs(b - a) / dt
            if v > peak_velocity:
                peak_velocity, peak_joint = v, name
    if peak_velocity > max_velocity:
        raise PlanRejected(
            f"peak implied velocity {peak_velocity:.3f} rad/s at {peak_joint} "
            f"exceeds the {max_velocity:.3f} rad/s cap"
        )

    return {
        "joints": names,
        "points": len(points),
        "duration": duration,
        "start_deviation": worst_start,
        "peak_velocity": peak_velocity,
        "peak_joint": peak_joint,
    }


# --------------------------------------------------------------------------
# Node
# --------------------------------------------------------------------------

GROUP_JOINTS: dict[str, tuple[int, ...]] = {
    "left_arm": tuple(range(15, 22)),
    "right_arm": tuple(range(22, 29)),
    "waist": tuple(range(12, 15)),
    "upper_body": tuple(range(12, 29)),
}


def group_joint_names(group: str) -> list[str]:
    """Motor-order joint names for a planning group."""
    if group not in GROUP_JOINTS:
        raise SystemExit(f"unknown group {group!r}; known: {sorted(GROUP_JOINTS)}")
    return [tj.URDF_JOINT_NAMES[i] for i in GROUP_JOINTS[group]]


class PlanExecutor(Node):
    def __init__(self) -> None:
        super().__init__("g1_execute_plan")
        self.state: JointState | None = None
        self.position: dict[str, float] = {}
        self.create_subscription(JointState, "/joint_states", self._on_state, 10)
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.action_client = ActionClient(
            self, FollowJointTrajectory, tj.DEFAULT_ACTION_NAME
        )

    def _on_state(self, msg) -> None:
        # /joint_states is shared: the real stack's state bridge publishes the
        # 29 body joints, hand_bridge publishes 14 hand joints, and the robot's
        # own ROS bridge can publish a different 29-joint layout.  Merge by
        # name and ignore names outside this URDF instead of letting the last
        # arbitrary message replace the whole sample.  Otherwise a hand or
        # vendor-bridge message can hide right_elbow_joint and crash the
        # single-joint check with a KeyError.
        names = getattr(msg, "name", None)
        positions = getattr(msg, "position", None)
        if names:
            for name, value in zip(names, positions or ()):
                name = str(name)
                if name in tj.URDF_JOINT_NAMES:
                    self.position[name] = float(value)
            self.state = msg

    def measured(self) -> dict[str, float]:
        return dict(self.position)

    def wait_for_state(self, required=None, timeout: float = 15.0) -> bool:
        required = set(required or ())
        end = time.monotonic() + timeout
        while not required.issubset(self.position) and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return required.issubset(self.position)

    def plan(self, group: str, targets: dict[str, float], position: dict,
             velocity_scale: float, acceleration_scale: float,
             attempts: int = 10, timeout: float = 5.0):
        """Plan with EVERY joint of the group constrained.

        Constraining only the joint we care about is not safe: the other joints
        are then unconstrained at the goal, so the planner may finish anywhere in
        those dimensions. On real hardware that turned "move the elbow 0.1 rad"
        into a measured 0.97 rad swing of left_wrist_roll_joint.
        """
        if not self.plan_client.wait_for_service(timeout_sec=10.0):
            raise PlanRejected("/plan_kinematic_path unavailable -- is move_group up?")

        request = GetMotionPlan.Request()
        mpr = request.motion_plan_request
        mpr.group_name = group
        mpr.num_planning_attempts = attempts
        mpr.allowed_planning_time = timeout
        mpr.max_velocity_scaling_factor = velocity_scale
        mpr.max_acceleration_scaling_factor = acceleration_scale

        goal = Constraints()
        for name in group_joint_names(group):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(targets.get(name, position[name]))
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            goal.joint_constraints.append(jc)
        mpr.goal_constraints = [goal]

        future = self.plan_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout + 20.0)
        response = future.result()
        if response is None:
            raise PlanRejected("planner returned nothing")
        code = response.motion_plan_response.error_code.val
        if code != 1:
            raise PlanRejected(f"planner failed with error_code={code}")
        return response.motion_plan_response.trajectory.joint_trajectory


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--delta", default="left_elbow_joint=0.10", metavar="JOINT=RAD")
    p.add_argument("--group", default="left_arm")
    p.add_argument("--velocity-scale", type=float, default=0.1)
    p.add_argument("--acceleration-scale", type=float, default=0.1)
    p.add_argument("--start-tolerance", type=float, default=0.05)
    p.add_argument("--max-plan-velocity", type=float, default=0.6)
    p.add_argument("--max-plan-duration", type=float, default=20.0)
    p.add_argument("--max-tracking-error", type=float, default=0.15)
    p.add_argument("--no-return", action="store_true", help="do not plan and execute the way back")
    p.add_argument("--yes", action="store_true", help="actually transmit")
    return p


def _parse_delta(spec: str) -> tuple[str, float]:
    if "=" not in spec:
        raise SystemExit(f"--delta expects JOINT=RAD, got {spec!r}")
    name, raw = spec.split("=", 1)
    name = name.strip()
    if name not in tj.URDF_JOINT_NAMES:
        raise SystemExit(f"unknown joint {name!r}")
    return name, float(raw)


def _run_one(node, label, group, joint, target, meas, args, execute) -> bool:
    print()
    print(f"--- {label}: plan {group} so {joint} -> {target:+.4f} ---")
    # Pin every other joint of the group at its measured value; only `joint`
    # is allowed to change.
    targets = {name: meas[name] for name in group_joint_names(group)}
    targets[joint] = target
    try:
        msg = node.plan(group, targets, meas, args.velocity_scale,
                        args.acceleration_scale)
        info = validate_plan(
            msg, meas,
            max_velocity=args.max_plan_velocity,
            max_duration=args.max_plan_duration,
            start_tolerance=args.start_tolerance,
        )
    except PlanRejected as exc:
        print(f"  REJECTED: {exc}")
        print("  nothing was sent.")
        return False

    print(f"  points={info['points']}  duration={info['duration']:.2f}s  "
          f"joints={len(info['joints'])}")
    print(f"  start deviation from measured = {info['start_deviation'] * 1000:.1f} mrad")
    print(f"  peak implied velocity         = {info['peak_velocity']:.3f} rad/s "
          f"({info['peak_joint']})")
    print("  all checks passed")

    if not execute:
        print("  DRY RUN -- not sent.")
        return True

    if not node.action_client.wait_for_server(timeout_sec=10.0):
        print(f"  FAIL: action {tj.DEFAULT_ACTION_NAME} unavailable (is g1_moveit.trajectory down?)")
        return False

    goal = FollowJointTrajectory.Goal()
    goal.trajectory = msg
    send = node.action_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
    handle = send.result()
    if handle is None or not handle.accepted:
        print("  FAIL: goal rejected by the executor")
        return False
    print(f"  executing ... (weight ramp + {info['duration']:.1f}s path)")

    result_future = handle.get_result_async()
    deadline = time.monotonic() + info["duration"] + 25.0
    while not result_future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not result_future.done():
        print("  FAIL: goal did not finish in time; cancelling")
        handle.cancel_goal_async()
        return False

    error_code = result_future.result().result.error_code
    ok = error_code == 0
    print(f"  action result error_code={error_code} ({'SUCCESS' if ok else 'FAILED'})")
    return ok


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    joint, delta = _parse_delta(args.delta)

    rclpy.init()
    node = PlanExecutor()

    required = set(group_joint_names(args.group)) | {joint}
    print("waiting for /joint_states from g1_moveit.state_bridge "
          f"({len(required)} required joints) ...")
    if not node.wait_for_state(required, timeout=15.0):
        missing = sorted(required - set(node.position))
        print(f"FAIL: no complete /joint_states; missing {missing}")
        return 1

    meas = node.measured()
    print(f"live: {len(meas)} joints, {joint} = {meas[joint]:+.4f}")
    target = meas[joint] + delta
    lo, hi = tj.JOINT_LIMITS[tj.URDF_JOINT_NAMES.index(joint)]
    if not (lo <= target <= hi):
        print(f"FAIL: target {target:+.4f} outside [{lo:+.4f}, {hi:+.4f}]")
        return 1

    print(f"delta {delta:+.4f} rad ({math.degrees(delta):+.1f} deg), "
          f"velocity scale {args.velocity_scale}")
    if not args.yes:
        print("DRY RUN: plans are validated but nothing is transmitted.")

    ok = _run_one(node, "outbound", args.group, joint, target, meas, args, args.yes)
    if not ok:
        node.destroy_node()
        rclpy.try_shutdown()
        return 1

    if args.yes and not args.no_return:
        time.sleep(1.0)
        try:
            node.get_logger().info("planning the way back")
        except Exception:
            pass
        back_meas = node.measured()
        return_ok = _run_one(
            node, "return", args.group, joint, back_meas[joint] - delta,
            back_meas, args, True,
        )
        if not return_ok:
            node.destroy_node()
            rclpy.try_shutdown()
            return 1

    node.destroy_node()
    rclpy.try_shutdown()
    print()
    print("done." if args.yes else "dry run complete.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
