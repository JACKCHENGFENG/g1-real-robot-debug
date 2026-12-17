#!/usr/bin/env python3
"""Execute the saved staged grasp plan through the real MOVEIt arm executor.

Unlike ``execute_plan`` this tool does **not** plan.  It replays the
pre-validated segments in ``tools/fixtures/moveit_plan_staged.json`` and, if
the selected steps include them, calls the Dex3 grip service between stages.
The normal executor still checks every incoming trajectory (joint limits,
start pose, 0.6 rad excursion, 0.6 rad/s implied velocity), so this is not a
way around the guards.

    # show what would happen, send nothing
    ros2 run g1_moveit run_staged_plan --through approach_closed_1 --return

    # do the same segment and its reverse on the robot
    ros2 run g1_moveit run_staged_plan --through approach_closed_1 --return --yes

    # afterwards: the whole plan, including opening the hand between approach
    # and descent and closing it at the grasp
    ros2 run g1_moveit run_staged_plan --all

For multi-step runs start the stack with ``auto_release_after:=20.0``.  The
default five-second release is shorter than a hand action plus a segment.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence

from . import model
from .runtime_guard import (
    DEFAULT_FEEDBACK_TIMEOUT_S,
    DEFAULT_LOWSTATE_TIMEOUT_S,
    DEFAULT_LIVE_SCENE_TIMEOUT_S,
    DEFAULT_MAX_MEASURED_SPEED_RAD_S,
    DEFAULT_MAX_TRACKING_ERROR_RAD,
    DEFAULT_SCENE_MAX_AGE_S,
    DEFAULT_STARTUP_GRACE_S,
    DEFAULT_TORQUE_LIMIT_SCALE,
    DEFAULT_TRACKING_ERROR_HOLD_S,
    GuardRejected,
    LiveSceneWatcher,
    MotionGuard,
    fetch_live_scene,
    live_scene_hint,
    validate_live_scene,
    validate_scene_for_plan,
)


def default_plan() -> Path:
    return model.workspace_root() / "tools" / "fixtures" / "moveit_plan_staged.json"


def default_scene() -> Path:
    return model.workspace_root() / "tools" / "fixtures" / "bottle_scene.json"


def load_plan(path: Path) -> dict:
    plan = json.loads(Path(path).read_text(encoding="utf-8"))
    if "stages" not in plan or "joint_names" not in plan:
        raise ValueError(f"{path} is not a staged grasp plan")
    return plan


def build_steps(plan: dict) -> List[dict]:
    """Flatten stages + hand actions into the actual execution order."""
    hand_actions = plan.get("hand_actions", [])
    used = set()
    steps: List[dict] = []
    for stage in plan["stages"]:
        for segment in stage["segments"]:
            if not segment.get("points"):
                raise ValueError(f"{segment.get('name')}: empty segment")
            steps.append({
                "kind": "arm",
                "name": segment["name"],
                "stage": stage["name"],
                "points": segment["points"],
                "validation": segment.get("validation", {}),
            })
        for index, action in enumerate(hand_actions):
            if action.get("after") != stage["name"]:
                continue
            name = f"hand_{action['side']}_{action['action']}_after_{stage['name']}"
            steps.append({
                "kind": "hand",
                "name": name,
                "stage": stage["name"],
                "side": action["side"],
                "action": action["action"],
            })
            used.add(index)
    unused = [hand_actions[i] for i in range(len(hand_actions)) if i not in used]
    if unused:
        raise ValueError(f"hand actions with unknown stage: {unused}")
    return steps


def select_steps(steps: Sequence[dict], *, all_steps: bool,
                 through: Optional[str]) -> List[dict]:
    if all_steps == bool(through):
        raise ValueError("choose exactly one of --all or --through STEP")
    if all_steps:
        return list(steps)
    names = [s["name"] for s in steps]
    if through not in names:
        raise ValueError(
            f"unknown step {through!r}; available: {', '.join(names)}"
        )
    return list(steps[:names.index(through) + 1])


def reverse_points(points: Sequence[dict]) -> List[dict]:
    """Re-time a segment for the exact reverse joint trajectory."""
    if len(points) < 2:
        raise ValueError("segment needs at least two points")
    duration = float(points[-1]["t"])
    return [
        {"t": float(duration - float(p["t"])), "q": list(p["q"])}
        for p in reversed(points)
    ]


def with_return(steps: Sequence[dict]) -> List[dict]:
    """Append the reverse of the selected arm segments, if hand-free."""
    if not steps:
        raise ValueError("nothing selected")
    if any(s["kind"] != "arm" for s in steps):
        raise ValueError("--return currently only supports arm-only selections")
    returning = []
    for step in reversed(steps):
        returning.append({
            "kind": "arm",
            "name": f"return_{step['name']}",
            "stage": step["stage"],
            "points": reverse_points(step["points"]),
            "validation": {},
        })
    return list(steps) + returning


def max_state_deviation(actual: Dict[str, float], names: Sequence[str],
                        expected: Sequence[float]) -> tuple[float, str]:
    """Largest absolute body/hand joint difference from the saved start pose."""
    if len(names) != len(expected):
        raise ValueError("state name/position lengths differ")
    worst, worst_name = 0.0, ""
    for name, value in zip(names, expected):
        if name not in actual:
            raise ValueError(f"no live value for {name}")
        delta = abs(float(actual[name]) - float(value))
        if delta > worst:
            worst, worst_name = delta, name
    return worst, worst_name


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--plan", type=Path, default=default_plan())
    p.add_argument("--all", action="store_true", help="run all stages and hand actions")
    p.add_argument("--through", metavar="STEP",
                   help="stop after this saved segment / hand action")
    p.add_argument("--return", dest="return_", action="store_true",
                   help="after arm-only selection, run the reverse path back")
    p.add_argument("--start-tolerance", type=float, default=0.05)
    p.add_argument("--max-excursion", type=float, default=0.6)
    p.add_argument("--max-duration", type=float, default=20.0)
    p.add_argument("--max-velocity", type=float, default=0.6)
    p.add_argument("--pose-tolerance", type=float, default=0.05,
                   help="max rad any body/hand joint may differ from the plan's "
                        "saved start pose")
    p.add_argument("--hand-timeout", type=float, default=15.0)
    p.add_argument("--scene", type=Path, default=default_scene(),
                   help="current camera scene fixture used to validate the plan")
    p.add_argument("--scene-max-age-s", type=float, default=DEFAULT_SCENE_MAX_AGE_S,
                   help="maximum age of the camera scene before replanning")
    p.add_argument("--torque-limit-scale", type=float,
                   default=DEFAULT_TORQUE_LIMIT_SCALE,
                   help="fraction of the arm effort limit used as a motion-guard "
                        "torque cap (default 0.60)")
    p.add_argument("--max-tracking-error", type=float,
                   default=DEFAULT_MAX_TRACKING_ERROR_RAD,
                   help="action-feedback tracking error limit in rad")
    p.add_argument("--tracking-error-hold", type=float,
                   default=DEFAULT_TRACKING_ERROR_HOLD_S,
                   help="seconds an error/torque/speed limit must persist")
    p.add_argument("--max-measured-speed", type=float,
                   default=DEFAULT_MAX_MEASURED_SPEED_RAD_S,
                   help="measured arm joint speed limit in rad/s")
    p.add_argument("--startup-grace", type=float, default=DEFAULT_STARTUP_GRACE_S,
                   help="seconds after a goal before missing feedback is a fault")
    p.add_argument("--lowstate-timeout", type=float, default=DEFAULT_LOWSTATE_TIMEOUT_S,
                   help="maximum gap between /lowstate messages while moving")
    p.add_argument("--feedback-timeout", type=float, default=DEFAULT_FEEDBACK_TIMEOUT_S,
                   help="maximum gap between action feedback messages while moving")
    p.add_argument("--scene-url", default=None,
                   help="robot-side live RGB-D service URL, e.g. "
                        "http://192.168.123.164:8765/scene; required for "
                        "real execution (not for --recovery or dry-run)")
    p.add_argument("--live-scene-frames", type=int, default=2,
                   help="frames averaged by the live scene service per check")
    p.add_argument("--live-scene-timeout", type=float,
                   default=DEFAULT_LIVE_SCENE_TIMEOUT_S,
                   help="HTTP timeout for one live scene measurement")
    p.add_argument("--recovery", action="store_true",
                   help="explicit recovery mode for a validated single-segment "
                        "plan moving out of an existing collision; requires "
                        "current state invalid and final state valid")
    p.add_argument(
        "--skip-live-scene-recovery", action="store_true",
        help="explicit recovery-only: skip live RGB-D scene checks for a plan "
             "marked scene_occluded_return=true; still requires current state "
             "valid, start pose match, MotionGuard, and segment limits. Use "
             "only when the arm being returned occludes the camera and no "
             "live scene can be measured; not for grasping.",
    )
    p.add_argument("--yes", action="store_true", help="actually transmit")
    return p


def _to_trajectory(points, joint_names):
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    msg = JointTrajectory()
    msg.joint_names = list(joint_names)
    for item in points:
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in item["q"]]
        t = float(item["t"])
        point.time_from_start.sec = int(t)
        point.time_from_start.nanosec = int(round((t - int(t)) * 1e9))
        msg.points.append(point)
    return msg


def _excursion_vs_measured(msg, measured):
    worst, worst_joint = 0.0, ""
    for name, values in zip(msg.joint_names, zip(*[p.positions for p in msg.points])):
        if name not in measured:
            continue
        delta = max(abs(float(v) - measured[name]) for v in values)
        if delta > worst:
            worst, worst_joint = delta, name
    return worst, worst_joint


def _point_positions(value) -> List[float]:
    """Return positions from a JointTrajectoryPoint or a bare sequence."""
    positions = getattr(value, "positions", None)
    if positions is not None:
        return [float(v) for v in positions]
    if isinstance(value, (list, tuple)):
        return [float(v) for v in value]
    return []


def _feedback_errors(feedback, names) -> Dict[str, float]:
    """Extract joint errors from a FollowJointTrajectory feedback message.

    In ROS 2 ``control_msgs/FollowJointTrajectory`` the ``desired``, ``actual``
    and ``error`` fields are ``JointTrajectoryPoint`` messages (positions live
    under ``.positions``), not bare float arrays.  Some synthetic callers pass
    a plain list, so both forms are accepted.
    """
    fb_names = list(getattr(feedback, "joint_names", []) or [])
    errors = _point_positions(getattr(feedback, "error", None))
    if not fb_names or len(fb_names) != len(errors):
        desired = _point_positions(getattr(feedback, "desired", None))
        actual = _point_positions(getattr(feedback, "actual", None))
        if desired and len(desired) == len(actual):
            errors = [d - a for d, a in zip(desired, actual)]
            fb_names = list(names) if len(names) == len(errors) else []
    if not fb_names or len(fb_names) != len(errors):
        raise ValueError("action feedback lacks usable joint errors")
    return {str(name): float(value) for name, value in zip(fb_names, errors)}


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        plan = load_plan(args.plan)
        steps = select_steps(build_steps(plan), all_steps=args.all, through=args.through)
        if args.return_:
            steps = with_return(steps)
        if args.recovery:
            if args.return_:
                raise ValueError("--recovery cannot be combined with --return")
            if plan.get("recovery") is not True:
                raise ValueError("--recovery requires a plan marked recovery=true")
            if len(steps) != 1 or steps[0]["kind"] != "arm":
                raise ValueError("--recovery requires exactly one arm step")
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc

    if args.skip_live_scene_recovery:
        if args.recovery:
            raise SystemExit("--skip-live-scene-recovery cannot be combined "
                             "with --recovery")
        if args.scene_url:
            raise SystemExit("--skip-live-scene-recovery cannot be combined "
                             "with --scene-url")
        if plan.get("scene_occluded_return") is not True:
            raise SystemExit(
                "--skip-live-scene-recovery requires a plan marked "
                "scene_occluded_return=true"
            )

    print(f"plan: {args.plan}")
    print(f"selected: {len(steps)} step(s)")
    for step in steps:
        if step["kind"] == "arm":
            points = step["points"]
            print(f"  arm  {step['name']}: {len(points)} points, "
                  f"{float(points[-1]['t']):.2f}s")
        else:
            print(f"  hand {step['name']}: {step['side']} {step['action']}")

    if args.scene_max_age_s <= 0.0:
        raise SystemExit("--scene-max-age-s must be > 0")
    if not args.recovery:
        try:
            scene_doc = json.loads(args.scene.read_text(encoding="utf-8"))
            scene_report = validate_scene_for_plan(
                plan, scene_doc, max_age_s=args.scene_max_age_s
            )
        except (OSError, ValueError, GuardRejected) as exc:
            raise SystemExit(f"scene gate failed: {exc}") from exc
        print(
            "scene gate: "
            f"scene_age={scene_report['scene_age_s']:.1f}s, "
            f"plan_age={scene_report['plan_age_s']:.1f}s, "
            f"table_margin={scene_report['table_margin_m'] * 1000:.0f}mm"
        )
    else:
        print("scene gate: skipped for --recovery")

    if not (1 <= args.live_scene_frames <= 5):
        raise SystemExit("--live-scene-frames must be between 1 and 5")
    if args.live_scene_timeout <= 0.0:
        raise SystemExit("--live-scene-timeout must be > 0")
    if (args.yes and not args.recovery and not args.scene_url
            and not args.skip_live_scene_recovery):
        raise SystemExit(
            "real execution requires --scene-url (the robot-side live RGB-D "
            "service); hard rule 10 forbids a static-plan run without live "
            "scene checks"
        )
    if args.skip_live_scene_recovery:
        print("WARNING: live scene checks disabled for explicit "
              "scene_occluded_return recovery")
    if args.scene_url and not args.recovery:
        print("live scene checks: "
              f"{args.scene_url} ({args.live_scene_frames} frames/check)")

    names = list(plan["joint_names"])
    try:
        MotionGuard(
            names,
            torque_limit_scale=args.torque_limit_scale,
            max_tracking_error_rad=args.max_tracking_error,
            tracking_error_hold_s=args.tracking_error_hold,
            max_measured_speed_rad_s=args.max_measured_speed,
            startup_grace_s=args.startup_grace,
            lowstate_timeout_s=args.lowstate_timeout,
            feedback_timeout_s=args.feedback_timeout,
            started_at=0.0,
        )
    except ValueError as exc:
        raise SystemExit(f"invalid motion-guard threshold: {exc}") from exc

    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from std_srvs.srv import SetBool
    from sensor_msgs.msg import JointState
    from control_msgs.action import FollowJointTrajectory
    from moveit_msgs.msg import RobotState
    from moveit_msgs.srv import GetStateValidity

    from .trajectory import URDF_JOINT_NAMES

    class Runner(Node):
        def __init__(self, monitored_joints):
            super().__init__("g1_run_staged_plan")
            self.state: Dict[str, float] = {}
            self.velocity: Dict[str, float] = {}
            self.effort: Dict[str, float] = {}
            self.monitored_joints = tuple(monitored_joints)
            self.joint_index = {
                name: index for index, name in enumerate(URDF_JOINT_NAMES)
            }
            self.arm_state_at: Optional[float] = None
            self.feedback = None
            self.feedback_at: Optional[float] = None
            self.feedback_seq = 0
            self.create_subscription(JointState, "/joint_states", self._on_state, 50)
            self.action_client = ActionClient(
                self, FollowJointTrajectory, "/g1_arm_controller/follow_joint_trajectory"
            )
            self.validity_client = self.create_client(
                GetStateValidity, "/check_state_validity"
            )
            self.hand_clients = {
                side: self.create_client(SetBool, f"/g1_hand/{side}/grip")
                for side in ("left", "right")
            }

        def _on_state(self, msg):
            for index, name in enumerate(msg.name):
                if index < len(msg.position):
                    self.state[name] = float(msg.position[index])
                if index < len(msg.velocity):
                    self.velocity[name] = float(msg.velocity[index])
                if index < len(msg.effort):
                    self.effort[name] = float(msg.effort[index])
            if any(name in self.monitored_joints for name in msg.name):
                self.arm_state_at = time.monotonic()

        def _on_feedback(self, msg):
            self.feedback = getattr(msg, "feedback", msg)
            self.feedback_at = time.monotonic()
            self.feedback_seq += 1

        def wait_for_joints(self, names, timeout=15.0):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if all(n in self.state for n in names):
                    return True
                rclpy.spin_once(self, timeout_sec=0.05)
            return False

        def wait_for_monitor_state(self, names, timeout=5.0):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if self.arm_state_at is not None and all(
                    n in self.state and n in self.velocity and n in self.effort
                    for n in names
                ):
                    return True
                rclpy.spin_once(self, timeout_sec=0.05)
            return False

    from .execute_plan import PlanRejected, validate_plan

    rclpy.init()
    node = Runner(names)

    scene_hint = None
    if args.scene_url and not args.recovery:
        try:
            scene_hint = live_scene_hint(plan["scene"])
        except GuardRejected as exc:
            raise SystemExit(f"live scene hint unavailable: {exc}") from exc

    def current_waist():
        waist_names = (
            "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"
        )
        missing = [n for n in waist_names if n not in node.state]
        if missing:
            raise SystemExit(
                f"live scene: missing live waist joints {missing}"
            )
        return [node.state[n] for n in waist_names]

    def live_scene_check(label: str) -> dict:
        try:
            live = fetch_live_scene(
                args.scene_url, current_waist(),
                frames=args.live_scene_frames,
                timeout_s=args.live_scene_timeout,
                hint_xy=scene_hint[:2],
                hint_radius_m=scene_hint[2],
            )
            metrics = validate_live_scene(plan["scene"], live)
        except GuardRejected as exc:
            raise SystemExit(f"live scene check ({label}) failed: {exc}") from exc
        print(
            f"  live scene ({label}): "
            f"table d={metrics['table_offset_mm']:.1f}mm/"
            f"{metrics['table_angle_deg']:.2f}deg, "
            f"bottle dxy={metrics['bottle_xy_mm']:.1f}mm"
        )
        return metrics

    active_handle = None
    try:
        start = plan.get("start_state") or {}
        start_names = list(start.get("joint_names", []))
        start_positions = list(start.get("positions", []))
        if not start_names or len(start_names) != len(start_positions):
            raise SystemExit(
                "plan has no full start_state fingerprint; regenerate it with "
                "tools/moveit_plan_staged.py before executing (see I-14)"
            )
        print("waiting for the full live /joint_states (body + fingers) ...")
        if not node.wait_for_joints(start_names):
            raise SystemExit("live /joint_states is missing joints from the plan start state")
        live_start = {n: node.state[n] for n in start_names}
        deviation, deviation_joint = max_state_deviation(
            live_start, start_names, start_positions
        )
        print(f"start state deviation vs plan: {deviation * 1000:.1f} mrad "
              f"({deviation_joint})")
        if deviation > args.pose_tolerance:
            raise SystemExit(
                f"current pose differs from the plan start by {deviation:.3f} rad "
                f"at {deviation_joint} (limit {args.pose_tolerance:.3f}); replan"
            )

        if not node.validity_client.wait_for_service(timeout_sec=10.0):
            raise SystemExit("MoveIt /check_state_validity unavailable; refusing to send")
        validity_request = GetStateValidity.Request()
        robot_state = RobotState()
        robot_state.is_diff = False
        robot_state.joint_state.name = list(start_names)
        robot_state.joint_state.position = [live_start[n] for n in start_names]
        validity_request.robot_state = robot_state
        validity_future = node.validity_client.call_async(validity_request)
        rclpy.spin_until_future_complete(node, validity_future, timeout_sec=15.0)
        validity_response = validity_future.result()
        if validity_response is None:
            raise SystemExit("MoveIt state validity service returned nothing")
        print(f"MoveIt current-state validity: valid={validity_response.valid}")
        if args.recovery:
            if validity_response.valid:
                raise SystemExit(
                    "current state is already valid; use normal mode, not --recovery"
                )
            # This is the one supported exception to "current state must be
            # valid": the arm is already touching something and the plan is a
            # pre-validated single-segment move out.  Require the endpoint to
            # be valid in MoveIt before we send anything.
            last_q = steps[0]["points"][-1]["q"]
            final_state = RobotState()
            final_state.is_diff = False
            final_state.joint_state.name = list(start_names)
            final_positions = [live_start[n] for n in start_names]
            for name, value in zip(names, last_q):
                final_positions[start_names.index(name)] = float(value)
            final_state.joint_state.position = final_positions
            final_request = GetStateValidity.Request()
            final_request.robot_state = final_state
            final_future = node.validity_client.call_async(final_request)
            rclpy.spin_until_future_complete(node, final_future, timeout_sec=15.0)
            final_response = final_future.result()
            if final_response is None:
                raise SystemExit("recovery endpoint validity returned nothing")
            print(f"recovery endpoint validity: valid={final_response.valid}")
            if not final_response.valid:
                for contact in final_response.contacts:
                    print(f"  endpoint collision: {contact.contact_body_1} x "
                          f"{contact.contact_body_2} ({contact.depth * 1000:.1f} mm)")
                raise SystemExit("recovery endpoint is still invalid; refusing")
            print("RECOVERY MODE: current state is invalid by design; sending the "
                  "prevalidated single-segment move out.")
        elif not validity_response.valid:
            for contact in validity_response.contacts:
                print(f"  collision: {contact.contact_body_1} x "
                      f"{contact.contact_body_2} ({contact.depth * 1000:.1f} mm)")
            raise SystemExit("current robot state is invalid in MoveIt; refusing to send")

        # Validate the first arm step against the live pose.  Later steps are
        # checked against the measured pose right before they are sent.
        first_arm = next((s for s in steps if s["kind"] == "arm"), None)
        if first_arm is None:
            raise SystemExit("selection has no arm step")
        first_msg = _to_trajectory(first_arm["points"], names)
        first_meas = {n: node.state[n] for n in names}
        try:
            info = validate_plan(
                first_msg, first_meas,
                max_velocity=args.max_velocity,
                max_duration=args.max_duration,
                start_tolerance=args.start_tolerance,
            )
        except PlanRejected as exc:
            raise SystemExit(f"{first_arm['name']} rejected before execution: {exc}")
        excursion, excursion_joint = _excursion_vs_measured(first_msg, first_meas)
        print(f"first step {first_arm['name']}: start_dev "
              f"{info['start_deviation'] * 1000:.1f} mrad, "
              f"excursion {excursion:.3f} rad ({excursion_joint}), "
              f"peak_v {info['peak_velocity']:.3f} rad/s")
        if excursion > args.max_excursion:
            raise SystemExit(
                f"{first_arm['name']} would move {excursion:.3f} rad, over "
                f"the {args.max_excursion:.3f} rad local limit"
            )
        if not args.yes:
            print("DRY RUN -- no trajectory or hand command was sent.")
            return 0

        if not node.action_client.wait_for_server(timeout_sec=10.0):
            raise SystemExit("FollowJointTrajectory action server unavailable")

        for step in steps:
            if step["kind"] == "hand":
                client = node.hand_clients[step["side"]]
                if not client.wait_for_service(timeout_sec=10.0):
                    raise SystemExit(f"grip service for {step['side']} hand unavailable")
                request = SetBool.Request()
                request.data = step["action"] == "close"
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future,
                                                timeout_sec=args.hand_timeout)
                response = future.result()
                if response is None:
                    raise SystemExit(f"{step['name']}: no service response")
                print(f"hand {step['side']} {step['action']}: "
                      f"success={response.success} message={response.message!r}")
                if not response.success:
                    raise SystemExit(f"{step['name']}: grip command failed")
                continue

            arm_step = step
            if not node.wait_for_joints(names):
                raise SystemExit("lost /joint_states")
            msg = _to_trajectory(arm_step["points"], names)
            meas = {n: node.state[n] for n in names}
            try:
                info = validate_plan(
                    msg, meas,
                    max_velocity=args.max_velocity,
                    max_duration=args.max_duration,
                    start_tolerance=args.start_tolerance,
                )
            except PlanRejected as exc:
                raise SystemExit(f"{arm_step['name']} rejected: {exc}")
            excursion, excursion_joint = _excursion_vs_measured(msg, meas)
            print(f"arm {arm_step['name']}: start_dev "
                  f"{info['start_deviation'] * 1000:.1f} mrad, "
                  f"excursion {excursion:.3f} rad ({excursion_joint}), "
                  f"peak_v {info['peak_velocity']:.3f} rad/s")
            if excursion > args.max_excursion:
                raise SystemExit(
                    f"{arm_step['name']} would move {excursion:.3f} rad, over "
                    f"the {args.max_excursion:.3f} rad local limit"
                )
            if not node.wait_for_monitor_state(names):
                raise SystemExit(
                    "live /joint_states lacks velocity/effort for the motion guard; "
                    "refusing to execute"
                )
            if args.scene_url and not args.recovery:
                live_scene_check(f"{arm_step['name']} before")

            node.feedback = None
            node.feedback_at = None
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = msg
            send = node.action_client.send_goal_async(
                goal, feedback_callback=node._on_feedback
            )
            rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
            handle = send.result()
            if handle is None or not handle.accepted:
                raise SystemExit(f"{arm_step['name']}: goal rejected")
            active_handle = handle
            watcher = None
            if args.scene_url and not args.recovery:
                watcher = LiveSceneWatcher(
                    args.scene_url, plan["scene"], current_waist(),
                    frames=args.live_scene_frames,
                    timeout_s=args.live_scene_timeout,
                    hint_xy=scene_hint[:2],
                    hint_radius_m=scene_hint[2],
                )
                watcher.start()
            guard = MotionGuard(
                names,
                torque_limit_scale=args.torque_limit_scale,
                max_tracking_error_rad=args.max_tracking_error,
                tracking_error_hold_s=args.tracking_error_hold,
                max_measured_speed_rad_s=args.max_measured_speed,
                startup_grace_s=args.startup_grace,
                lowstate_timeout_s=args.lowstate_timeout,
                feedback_timeout_s=args.feedback_timeout,
                started_at=time.monotonic(),
            )
            print(f"  executing ... (weight ramp + {info['duration']:.2f}s path; "
                  f"motion guard active)")
            result_future = handle.get_result_async()
            deadline = time.monotonic() + info["duration"] + 25.0
            while not result_future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
                now = time.monotonic()
                if node.arm_state_at is not None:
                    guard.observe_state(
                        q={n: node.state.get(n, 0.0) for n in names},
                        dq={n: node.velocity.get(n, 0.0) for n in names},
                        tau_est={n: node.effort.get(n, 0.0) for n in names},
                        now=node.arm_state_at,
                    )
                if node.feedback is not None and node.feedback_at is not None:
                    try:
                        errors = _feedback_errors(node.feedback, names)
                    except Exception as exc:  # fail safe, never crash while moving
                        guard.fail("feedback", f"{type(exc).__name__}: {exc}")
                    else:
                        guard.observe_feedback(errors, node.feedback_at)
                if (watcher is not None and watcher.fault is not None
                        and guard.fault is None):
                    guard.fail("live_scene", watcher.fault.message)
                fault = guard.fault or guard.poll(now)
                if fault is not None:
                    print(f"  SAFETY STOP ({fault.kind}): {fault.message}")
                    handle.cancel_goal_async()
                    if watcher is not None:
                        watcher.stop()
                    cancel_deadline = time.monotonic() + 5.0
                    while (not result_future.done()
                           and time.monotonic() < cancel_deadline):
                        rclpy.spin_once(node, timeout_sec=0.02)
                    if result_future.done():
                        print("  action result after safety stop: "
                              f"{result_future.result().result.error_code}")
                    raise SystemExit(
                        f"{arm_step['name']} stopped by motion guard "
                        f"({fault.kind}): {fault.message}"
                    )
            if watcher is not None:
                watcher.stop()
            if not result_future.done():
                handle.cancel_goal_async()
                raise SystemExit(f"{arm_step['name']}: action timed out")
            error_code = result_future.result().result.error_code
            active_handle = None
            print(f"  action result error_code={error_code}")
            print(f"  motion guard {guard.summary()}")
            if error_code != 0:
                raise SystemExit(f"{arm_step['name']}: action failed")
            if args.scene_url and not args.recovery:
                live_scene_check(f"{arm_step['name']} after")

        print("staged execution complete.")
        return 0
    finally:
        if active_handle is not None:
            # A bug in monitoring/validation must still stop the motion it was
            # watching.  The previous version let the server finish an
            # unmonitored segment after an uncaught feedback-shape error.
            try:
                active_handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 0.5
                while rclpy.ok() and time.monotonic() < cancel_deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
