#!/usr/bin/env python3
"""Held-session bottle grasp with per-segment live replanning.

This is the execution half of the "fast grasp after reboot" flow.  It expects
the *real* MoveIt stack to be running on the robot domain (so its
``move_group`` is available and ``g1_trajectory`` is the only ``/arm_sdk``
owner), the robot-side live scene service to be up, and the right hand to be
in its measured closed rest pose.

What it does differently from ``run_staged_plan``:

* arm_sdk stays engaged from the first approach segment through the grasp;
  the runner never stops the stack between segments;
* before every action segment it reads the measured joint state, refreshes
  the table/bottle collision objects from the live RGB-D service, and asks
  the real stack's MoveIt to plan that segment again from the measured pose;
* approach follows the saved plan's fixed joint checkpoints (the OMPL plan is
  recomputed from the live pose to each checkpoint, not replayed); the
  Cartesian descent is recomputed to the saved grasp pose with the saved step
  limits;
* each action still goes through the existing executor limits and is watched
  by :class:`MotionGuard` and :class:`LiveSceneWatcher`.

The live-state safety floor and the planning guard are separate: current
states are checked against the measured tabletop plus a 5 mm floor, while
planning prefers the plan's 20 mm guard and falls back to 10 mm and then 5 mm
when the current state is inside the larger guard.  This keeps a conservative
planning margin without rejecting a physically safe state merely because the
planned guard is more conservative than the measured clearance.

The saved plan's scene is the fresh camera measurement prepared by the boot
workflow.  Large live deviations abort instead of being silently followed.
The bottle target itself is not re-solved from a moved scene inside this
runner; a moved table/bottle or a changed waist is a re-prepare event.

    # show the recipe; sends nothing
    ros2 run g1_moveit run_live_grasp

    # real execution (after the session's 0.1 rad single-joint self-check)
    ros2 run g1_moveit run_live_grasp --scene-url \
        http://192.168.123.164:8765/scene --selfcheck-confirmed --yes
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Dict, Mapping, Optional, Sequence, Tuple

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    PlanningScene,
    PlanningSceneWorld,
    RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetCartesianPath,
    GetMotionPlan,
    GetStateValidity,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from . import live_plan as lp
from .execute_plan import PlanRejected, validate_plan
from .runtime_guard import (
    DEFAULT_FEEDBACK_TIMEOUT_S,
    DEFAULT_LIVE_SCENE_TIMEOUT_S,
    DEFAULT_LOWSTATE_TIMEOUT_S,
    DEFAULT_MAX_MEASURED_SPEED_RAD_S,
    DEFAULT_MAX_TRACKING_ERROR_RAD,
    DEFAULT_PLAN_TABLE_FALLBACK_MARGIN_M,
    DEFAULT_SCENE_MAX_AGE_S,
    DEFAULT_STARTUP_GRACE_S,
    DEFAULT_TABLE_MARGIN_M,
    DEFAULT_TORQUE_LIMIT_SCALE,
    DEFAULT_TRACKING_ERROR_HOLD_S,
    GuardRejected,
    LiveSceneWatcher,
    MotionGuard,
    fetch_live_scene,
    live_scene_hint,
    table_guard_candidates,
    validate_live_scene,
    validate_scene_for_plan,
)
from .scene_objects import make_scene_objects
from .staged_executor import (
    _feedback_errors,
    _to_trajectory,
    default_plan,
    default_scene,
    load_plan,
)

ARM_SDK_TOPIC = "/arm_sdk"
ARM_SDK_OWNER = "g1_trajectory"
ACTION_NAME = "/g1_arm_controller/follow_joint_trajectory"
GRIP_SERVICE = "/g1_hand/right/grip"
WAIST_NAMES = ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")


class LiveGraspError(RuntimeError):
    """The live grasp plan cannot be executed safely."""


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument("--plan", type=Path, default=default_plan())
    p.add_argument("--scene", type=Path, default=default_scene())
    p.add_argument("--scene-url", default=None,
                   help="robot-side live RGB-D service URL, required with --yes")
    p.add_argument("--scene-max-age-s", type=float,
                   default=DEFAULT_SCENE_MAX_AGE_S,
                   help="maximum age of the scene fixture embedded in the plan")
    p.add_argument("--scene-frames", type=int, default=2,
                   help="frames averaged per live scene check")
    p.add_argument("--scene-timeout", type=float,
                   default=DEFAULT_LIVE_SCENE_TIMEOUT_S)
    p.add_argument(
        "--live-table-margin", type=float, default=DEFAULT_TABLE_MARGIN_M,
        help="live state safety floor above the measured tabletop (default 5 mm; "
             "must be >= 5 mm)",
    )
    p.add_argument(
        "--plan-table-fallback-margin", type=float,
        default=DEFAULT_PLAN_TABLE_FALLBACK_MARGIN_M,
        help="planning guard used when the current state is already inside the "
             "plan's nominal table guard (default 10 mm, not below live margin)",
    )
    p.add_argument("--yes", action="store_true",
                   help="actually transmit arm/hand commands")
    p.add_argument("--selfcheck-confirmed", action="store_true",
                   help="operator confirms the current stack session already "
                        "completed the required 0.1 rad single-joint check")
    p.add_argument("--hand-tolerance", type=float, default=0.12,
                   help="max rad the live right hand may differ from the "
                        "measured closed rest pose")
    p.add_argument("--waist-tolerance", type=float, default=0.08,
                   help="max rad the live waist may differ from the plan's "
                        "scene pose (the target IK assumes that waist)")
    p.add_argument("--checkpoint-tolerance", type=float, default=0.05,
                   help="a checkpoint counts as reached within this max rad error")
    p.add_argument("--max-segment-excursion", type=float, default=0.45)
    p.add_argument("--max-segment-duration", type=float, default=8.0)
    p.add_argument("--max-replans", type=int, default=8,
                   help="maximum per-checkpoint replans/segments")
    p.add_argument("--max-total-segments", type=int, default=60)
    p.add_argument("--plan-time", type=float, default=10.0,
                   help="allowed planning time for one segment")
    p.add_argument("--attempts", type=int, default=10)
    p.add_argument("--velocity-scale", type=float, default=0.1)
    p.add_argument("--accel-scale", type=float, default=0.1)
    p.add_argument("--max-velocity", type=float, default=0.6,
                   help="cap on implied joint velocity passed to validate_plan")
    p.add_argument("--start-tolerance", type=float, default=0.05,
                   help="max planned-start deviation from the measured pose")
    p.add_argument("--hand-timeout", type=float, default=20.0)
    p.add_argument("--settle-speed", type=float, default=0.10,
                   help="rad/s the arm must fall below after an action")
    p.add_argument("--settle-time", type=float, default=0.25)
    p.add_argument("--settle-timeout", type=float, default=2.5)
    p.add_argument("--torque-limit-scale", type=float,
                   default=DEFAULT_TORQUE_LIMIT_SCALE)
    p.add_argument("--max-tracking-error", type=float,
                   default=DEFAULT_MAX_TRACKING_ERROR_RAD)
    p.add_argument("--tracking-error-hold", type=float,
                   default=DEFAULT_TRACKING_ERROR_HOLD_S)
    p.add_argument("--max-measured-speed", type=float,
                   default=DEFAULT_MAX_MEASURED_SPEED_RAD_S)
    p.add_argument("--startup-grace", type=float, default=DEFAULT_STARTUP_GRACE_S)
    p.add_argument("--lowstate-timeout", type=float,
                   default=DEFAULT_LOWSTATE_TIMEOUT_S)
    p.add_argument("--feedback-timeout", type=float,
                   default=DEFAULT_FEEDBACK_TIMEOUT_S)
    return p


def _print_recipe(plan: Mapping, recipe: Mapping) -> None:
    target = plan["target"]
    checkpoints = recipe["approach_checkpoints"]
    print(f"arm recipe: {len(checkpoints)} approach checkpoint(s), "
          f"right hand closed")
    for index, q in enumerate(checkpoints):
        label = "q_pre" if index == len(checkpoints) - 1 else f"checkpoint {index + 1}"
        print(f"  {label}: {[round(float(v), 3) for v in q]}")
    print(f"  q_g:      {[round(float(v), 3) for v in recipe['q_g']]}")
    print(f"  grasp pose xyz: "
          f"{[round(float(v), 4) for v in recipe['grasp_position']]}")
    print(f"  hand actions: open right hand after approach; close after descent")
    print(f"  plan scene measured_at: "
          f"{plan.get('scene', {}).get('measured_at')}")


class LiveGraspNode(Node):
    def __init__(self, recipe: Mapping, args) -> None:
        super().__init__("g1_live_grasp")
        self.recipe = recipe
        self.args = args
        self.arm_names = tuple(recipe["joint_names"])
        self.arm_set = set(self.arm_names)
        self.right_hand_names = tuple(lp.RIGHT_HAND_JOINTS)
        self.left_hand_names = tuple(lp.LEFT_HAND_JOINTS)
        self.right_hand_set = set(self.right_hand_names)
        self.left_hand_set = set(self.left_hand_names)
        self.start_names = list(recipe["start_state_names"])
        self.start_positions = list(recipe["start_state_positions"])
        self.state_names = set(self.start_names)
        hand_set = self.right_hand_set | self.left_hand_set
        self.body_names = self.state_names - hand_set

        self.state: Dict[str, float] = {}
        self.velocity: Dict[str, float] = {}
        self.effort: Dict[str, float] = {}
        self.state_at: Optional[float] = None
        self.body_state_at: Optional[float] = None
        self.left_hand_state_at: Optional[float] = None
        self.right_hand_state_at: Optional[float] = None
        self.arm_state_at: Optional[float] = None

        self.feedback = None
        self.feedback_at: Optional[float] = None
        self.feedback_seq = 0
        self._processed_feedback_seq = -1
        self._active_handle = None
        self._active_result_future = None
        self._live_scene: Optional[Mapping] = None
        self._live_plan: Optional[Mapping] = None
        self._last_planning_guard_m: Optional[float] = None

        self.create_subscription(JointState, "/joint_states", self._on_state, 50)
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.cart_client = self.create_client(GetCartesianPath,
                                              "/compute_cartesian_path")
        self.validity_client = self.create_client(GetStateValidity,
                                                  "/check_state_validity")
        self.scene_client = self.create_client(ApplyPlanningScene,
                                               "/apply_planning_scene")
        self.action_client = ActionClient(self, FollowJointTrajectory, ACTION_NAME)
        self.grip_client = self.create_client(SetBool, GRIP_SERVICE)

    # ---------------------------------------------------------------- state

    def _on_state(self, msg: JointState) -> None:
        if not msg.name:
            return
        now = time.monotonic()
        names = set()
        for index, name in enumerate(msg.name):
            name = str(name)
            if name not in self.state_names:
                # The robot's own /joint_states bridge can publish a different
                # 29-joint layout on this shared topic.  Only merge the joints
                # of our URDF state (body + both hands).
                continue
            names.add(str(name))
            if index < len(msg.position):
                self.state[name] = float(msg.position[index])
            if index < len(msg.velocity):
                self.velocity[name] = float(msg.velocity[index])
            if index < len(msg.effort):
                self.effort[name] = float(msg.effort[index])
        if names & self.body_names:
            self.body_state_at = now
        if names & self.left_hand_set:
            self.left_hand_state_at = now
        if names & self.right_hand_set:
            self.right_hand_state_at = now
        if names & self.arm_set:
            self.arm_state_at = now
        self.state_at = now

    def _on_feedback(self, msg) -> None:
        self.feedback = getattr(msg, "feedback", msg)
        self.feedback_at = time.monotonic()
        self.feedback_seq += 1

    def _spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.05, end - time.monotonic()))

    def _wait_until(self, predicate, timeout: float, what: str) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise LiveGraspError(f"timeout waiting for {what}")

    def _freshness_problems(self) -> list:
        now = time.monotonic()
        problems = []
        for label, stamp in (
            ("body /joint_states", self.body_state_at),
            ("left hand state", self.left_hand_state_at),
            ("right hand state", self.right_hand_state_at),
        ):
            if stamp is None:
                problems.append(f"{label} missing")
            elif now - stamp > 1.0:
                problems.append(f"{label} stale {now - stamp:.2f}s")
        missing = sorted(self.state_names - set(self.state))
        if missing:
            problems.append(f"missing joints {missing}")
        return problems

    def wait_for_fresh_state(self, timeout: float = 5.0) -> None:
        self._wait_until(lambda: not self._freshness_problems(), timeout,
                         "fresh body and hand /joint_states")

    def _require_fresh_state(self, label: str) -> None:
        problems = self._freshness_problems()
        if problems:
            raise LiveGraspError(f"{label}: " + "; ".join(problems))

    def _arm_vector(self) -> list[float]:
        self._require_fresh_state("reading the arm")
        return [float(self.state[name]) for name in self.arm_names]

    def _right_hand_vector(self) -> list[float]:
        self._require_fresh_state("reading the right hand")
        return [float(self.state[name]) for name in self.right_hand_names]

    def _waist_vector(self) -> list[float]:
        self._require_fresh_state("reading the waist")
        return [float(self.state[name]) for name in WAIST_NAMES]

    def _robot_state(self) -> RobotState:
        self._require_fresh_state("building the planning start state")
        msg = RobotState()
        msg.is_diff = False
        msg.joint_state.name = list(self.start_names)
        msg.joint_state.position = [float(self.state[name]) for name in self.start_names]
        return msg

    def _wait_for_full_state(self, timeout: float = 20.0) -> None:
        self._wait_until(
            lambda: self.state_names.issubset(set(self.state)),
            timeout, "the full 43-joint /joint_states",
        )
        self._spin_for(0.2)
        self.wait_for_fresh_state(5.0)

    def _wait_for_monitor_data(self, timeout: float = 5.0) -> None:
        self._wait_until(
            lambda: all(
                name in self.state and name in self.velocity and name in self.effort
                for name in self.arm_names
            ),
            timeout, "arm position/velocity/effort for the motion guard",
        )

    # ------------------------------------------------------------- services

    def _call(self, client, request, timeout: float, what: str):
        if not client.wait_for_service(timeout_sec=5.0):
            raise LiveGraspError(f"{what}: service unavailable")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise LiveGraspError(f"{what}: service timeout after {timeout:.1f}s")
        exc = future.exception()
        if exc is not None:
            raise LiveGraspError(f"{what}: {type(exc).__name__}: {exc}")
        response = future.result()
        if response is None:
            raise LiveGraspError(f"{what}: service returned nothing")
        return response

    def wait_for_services(self) -> None:
        for name, client in (
            ("/plan_kinematic_path", self.plan_client),
            ("/compute_cartesian_path", self.cart_client),
            ("/check_state_validity", self.validity_client),
            ("/apply_planning_scene", self.scene_client),
            (GRIP_SERVICE, self.grip_client),
        ):
            if not client.wait_for_service(timeout_sec=15.0):
                raise LiveGraspError(f"{name} is unavailable")
        if not self.action_client.wait_for_server(timeout_sec=10.0):
            raise LiveGraspError(f"{ACTION_NAME} is unavailable")

    def require_arm_sdk_owner(self) -> None:
        """Require exactly one g1_trajectory owner after DDS discovery."""
        deadline = time.monotonic() + 10.0
        names: list[str] = []
        while time.monotonic() < deadline:
            infos = self.get_publishers_info_by_topic(ARM_SDK_TOPIC)
            names = [str(info.node_name) for info in infos]
            if len(names) == 1 and names[0] == ARM_SDK_OWNER:
                print(f"{ARM_SDK_TOPIC} owner: {names[0]}")
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise LiveGraspError(
            f"{ARM_SDK_TOPIC} must have exactly one publisher {ARM_SDK_OWNER!r}; "
            f"found {names or ['none']}"
        )

    # --------------------------------------------------------------- scenes

    def _apply_scene(
        self, scene: Mapping, table_guard: Optional[Mapping], label: str
    ) -> None:
        objects, colors = make_scene_objects(scene, table_guard=table_guard)
        stamp = self.get_clock().now().to_msg()
        for obj in objects:
            obj.header.stamp = stamp
        request = ApplyPlanningScene.Request()
        request.scene = PlanningScene(
            is_diff=True,
            world=PlanningSceneWorld(collision_objects=objects),
            object_colors=colors,
        )
        response = self._call(
            self.scene_client, request, 10.0, f"apply_planning_scene ({label})"
        )
        if not response.success:
            raise LiveGraspError(f"MoveIt refused the collision scene ({label})")

    def _guard_for_margin(self, plan: Mapping, margin_m: float):
        guard = plan.get("table_guard")
        if not isinstance(guard, Mapping) or not guard.get("enabled"):
            return None
        raised = dict(guard)
        raised["top_margin_m"] = float(margin_m)
        return raised

    def refresh_scene(self, plan: Mapping, hint, label: str) -> Mapping:
        waist = self._waist_vector()
        try:
            live = fetch_live_scene(
                self.args.scene_url, waist,
                frames=self.args.scene_frames,
                timeout_s=self.args.scene_timeout,
                hint_xy=hint[:2], hint_radius_m=hint[2],
            )
            metrics = validate_live_scene(plan["scene"], live)
            scene = lp.merged_scene(plan["scene"], live)
        except GuardRejected as exc:
            raise LiveGraspError(f"live scene ({label}): {exc}") from exc
        # Keep the merged scene for the two different guard uses: the live
        # state check uses the required 5 mm safety floor, while planning
        # prefers the plan's larger guard when the current state permits it.
        self._live_scene = scene
        self._live_plan = plan
        print(
            f"  live scene ({label}): "
            f"table d={metrics['table_offset_mm']:.1f}mm/"
            f"{metrics['table_angle_deg']:.2f}deg, "
            f"bottle dxy={metrics['bottle_xy_mm']:.1f}mm"
        )
        return live

    def _query_state_validity(self, label: str):
        # A blocking live-scene HTTP request or planning call can starve this
        # node's single-threaded executor for ~2 s.  Incoming /joint_states
        # (especially the 20 Hz hand messages) may still be queued, so refresh
        # before building the planning state instead of rejecting a healthy
        # hand shape as "stale".
        self.wait_for_fresh_state(5.0)
        request = GetStateValidity.Request()
        request.robot_state = self._robot_state()
        return self._call(
            self.validity_client, request, 15.0, f"check_state_validity ({label})"
        )

    def _apply_live_guard(self, label: str) -> None:
        if self._live_scene is None or self._live_plan is None:
            raise LiveGraspError(
                f"no live RGB-D scene available before state check ({label})"
            )
        self._apply_scene(
            self._live_scene,
            self._guard_for_margin(self._live_plan, self.args.live_table_margin),
            f"{label} live guard {self.args.live_table_margin * 1000:.0f}mm",
        )

    def ensure_state_valid(self, label: str) -> None:
        self._apply_live_guard(label)
        response = self._query_state_validity(label)
        if not response.valid:
            contacts = [
                f"{c.contact_body_1} x {c.contact_body_2} "
                f"({c.depth * 1000:.1f} mm)"
                for c in response.contacts
            ]
            raise LiveGraspError(
                f"current robot state is invalid in MoveIt ({label}): "
                f"{contacts or 'no contact details'}"
            )
        print(f"  MoveIt current-state validity ({label}): valid=True")

    def prepare_planning_guard(self, label: str) -> float:
        """Prefers the plan's guard, but uses a lower safe margin if needed.

        The live check above has already proved the current state clears the
        real table by ``live_table_margin``.  If it is inside the plan's
        larger planning guard, planning from that state with the larger guard
        would itself be an invalid start.  Try the plan's guard, then the
        configured fallback, then the live floor; use the largest margin whose
        guard contains the measured current state.  The chosen guard is what
        the next MoveIt segment is planned against.
        """
        if self._live_scene is None or self._live_plan is None:
            raise LiveGraspError(
                f"no live RGB-D scene available before planning ({label})"
            )
        guard = self._live_plan.get("table_guard")
        if not isinstance(guard, Mapping) or not guard.get("enabled"):
            raise LiveGraspError(
                f"plan has no enabled table guard for live planning ({label})"
            )
        plan_margin = float(guard["top_margin_m"])
        candidates = table_guard_candidates(
            plan_margin, self.args.live_table_margin,
            self.args.plan_table_fallback_margin,
        )
        last = None
        for margin in candidates:
            self._apply_scene(
                self._live_scene,
                self._guard_for_margin(self._live_plan, margin),
                f"{label} planning guard {margin * 1000:.0f}mm",
            )
            last = self._query_state_validity(
                f"{label} planning guard {margin * 1000:.0f}mm"
            )
            if last.valid:
                self._last_planning_guard_m = margin
                if margin < plan_margin:
                    print(
                        f"  planning guard ({label}): {margin * 1000:.1f} mm "
                        f"(inside the plan's {plan_margin * 1000:.1f} mm guard; "
                        "live floor "
                        f"{self.args.live_table_margin * 1000:.1f} mm)"
                    )
                else:
                    print(
                        f"  planning guard ({label}): "
                        f"{margin * 1000:.1f} mm (nominal)"
                    )
                return margin
        contacts = [
            f"{c.contact_body_1} x {c.contact_body_2} "
            f"({c.depth * 1000:.1f} mm)"
            for c in (last.contacts if last is not None else [])
        ]
        raise LiveGraspError(
            f"current robot state is invalid even at the live table floor "
            f"({label}): {contacts or 'no contact details'}"
        )

    # ------------------------------------------------------------ preflight

    def check_closed_hand(self) -> None:
        live = self._right_hand_vector()
        error = lp.max_abs_difference(live, self.recipe["closed_hand_q"])
        print(f"  right hand max deviation from closed rest: {error:.3f} rad")
        if error > self.args.hand_tolerance:
            raise LiveGraspError(
                "right hand is not in the measured closed rest shape "
                f"(max diff {error:.3f} rad > {self.args.hand_tolerance:.3f}); "
                "close it and re-prepare before using the closed-hand approach"
            )

    def check_waist(self, label: str) -> None:
        expected = {
            name: float(self.start_positions[self.start_names.index(name)])
            for name in WAIST_NAMES
        }
        live = self._waist_vector()
        differences = {
            name: abs(value - expected[name])
            for name, value in zip(WAIST_NAMES, live)
        }
        worst = max(differences.values())
        print(f"  waist deviation ({label}): {worst * 1000:.1f} mrad")
        if worst > self.args.waist_tolerance:
            raise LiveGraspError(
                f"waist moved {worst:.3f} rad from the plan's scene pose "
                f"(limit {self.args.waist_tolerance:.3f}); the saved target IK "
                "is no longer valid, re-prepare/replan"
            )

    def check_hand_state(self, plan: Mapping) -> Mapping:
        self.wait_for_fresh_state(5.0)
        self.check_closed_hand()
        self.check_waist("startup")
        hint = live_scene_hint(plan["scene"])
        self.refresh_scene(plan, hint, "startup")
        self.ensure_state_valid("startup")
        return hint

    # --------------------------------------------------------------- motion

    def _plan_joint(self, q_target: Sequence[float], label: str) -> list:
        state = self._robot_state()
        request = GetMotionPlan.Request()
        mpr = request.motion_plan_request
        mpr.group_name = "right_arm"
        mpr.num_planning_attempts = int(self.args.attempts)
        mpr.allowed_planning_time = float(self.args.plan_time)
        mpr.max_velocity_scaling_factor = float(self.args.velocity_scale)
        mpr.max_acceleration_scaling_factor = float(self.args.accel_scale)
        mpr.start_state = state
        goal = Constraints()
        for name, value in zip(self.arm_names, q_target):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(value)
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            goal.joint_constraints.append(constraint)
        mpr.goal_constraints = [goal]
        response = self._call(
            self.plan_client, request, self.args.plan_time + 30.0,
            f"plan_kinematic_path ({label})",
        )
        code = response.motion_plan_response.error_code.val
        if code != 1:
            raise LiveGraspError(
                f"plan_kinematic_path ({label}) failed: error_code={code}"
            )
        points = lp.message_points(
            response.motion_plan_response.trajectory, self.arm_names
        )
        if len(points) < 2:
            raise LiveGraspError(f"plan_kinematic_path ({label}) returned no path")
        return points

    def _plan_cartesian(self, label: str) -> list:
        state = self._robot_state()
        x, y, z = (float(v) for v in self.recipe["grasp_position"])
        qx, qy, qz, qw = (float(v) for v in self.recipe["grasp_orientation_xyzw"])
        pose = Pose(
            position=Point(x=x, y=y, z=z),
            orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
        )
        request = GetCartesianPath.Request()
        request.header.frame_id = "pelvis"
        request.start_state = state
        request.group_name = "right_arm"
        request.link_name = "right_grasp_link"
        request.waypoints = [pose]
        request.max_step = 0.005
        request.jump_threshold = 0.0
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = float(self.args.velocity_scale)
        request.max_acceleration_scaling_factor = float(self.args.accel_scale)
        response = self._call(
            self.cart_client, request, 90.0,
            f"compute_cartesian_path ({label})",
        )
        if response.error_code.val != 1:
            raise LiveGraspError(
                f"compute_cartesian_path ({label}) failed: "
                f"error_code={response.error_code.val}"
            )
        if response.fraction < 0.999:
            raise LiveGraspError(
                f"compute_cartesian_path ({label}) only "
                f"{response.fraction * 100:.1f}% (collision?)"
            )
        points = lp.message_points(response.solution, self.arm_names)
        if len(points) < 2:
            raise LiveGraspError(f"compute_cartesian_path ({label}) returned no path")
        return points

    def _split_pieces(self, points: list, label: str) -> list:
        try:
            return lp.split_stage(
                label, points, self.arm_names,
                max_excursion=self.args.max_segment_excursion,
                max_duration=self.args.max_segment_duration,
            )
        except (ValueError, lp.RecipeError) as exc:
            raise LiveGraspError(f"{label}: {exc}") from exc

    def _cancel_active(self, timeout_s: float = 5.0) -> None:
        handle = self._active_handle
        if handle is None:
            return
        try:
            handle.cancel_goal_async()
        except Exception:
            pass
        future = self._active_result_future
        if future is not None:
            deadline = time.monotonic() + timeout_s
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
        elif timeout_s > 0.0:
            self._spin_for(min(0.2, timeout_s))
        self._active_handle = None
        self._active_result_future = None

    def execute_segment(
        self,
        points: Sequence[Mapping],
        label: str,
        plan: Mapping,
        scene_hint,
    ) -> Dict:
        if len(points) < 2:
            raise LiveGraspError(f"{label}: empty trajectory")
        self.wait_for_fresh_state(5.0)
        self._wait_for_monitor_data(5.0)
        msg = _to_trajectory(points, self.arm_names)
        measured = {name: float(self.state[name]) for name in self.arm_names}
        try:
            info = validate_plan(
                msg, measured,
                max_velocity=self.args.max_velocity,
                max_duration=self.args.max_segment_duration,
                start_tolerance=self.args.start_tolerance,
            )
        except PlanRejected as exc:
            raise LiveGraspError(f"{label} rejected before execution: {exc}") from exc
        excursion = lp.motion_stats(points, self.arm_names)["max_excursion_rad"]
        print(f"  arm {label}: {len(points)} points, "
              f"{info['duration']:.2f}s, start_dev "
              f"{info['start_deviation'] * 1000:.1f} mrad, "
              f"excursion {excursion:.3f} rad, "
              f"peak_v {info['peak_velocity']:.3f} rad/s")
        if excursion > self.args.max_segment_excursion:
            raise LiveGraspError(
                f"{label} would move {excursion:.3f} rad, over the "
                f"{self.args.max_segment_excursion:.3f} rad local limit"
            )

        self.feedback = None
        self.feedback_at = None
        self.feedback_seq = 0
        self._processed_feedback_seq = -1
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = msg
        send_future = self.action_client.send_goal_async(
            goal, feedback_callback=self._on_feedback
        )
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        if not send_future.done():
            raise LiveGraspError(f"{label}: action goal send timed out")
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise LiveGraspError(f"{label}: action goal rejected")
        self._active_handle = handle
        # Register the result future before any watcher/guard setup can fail:
        # a failure between "goal accepted" and "guard running" must still
        # cancel the goal and wait for the server to stop, not leave it moving.
        result_future = handle.get_result_async()
        self._active_result_future = result_future

        watcher = LiveSceneWatcher(
            self.args.scene_url, plan["scene"], self._waist_vector(),
            frames=self.args.scene_frames,
            timeout_s=self.args.scene_timeout,
            hint_xy=scene_hint[:2], hint_radius_m=scene_hint[2],
        )
        watcher.start()
        guard = MotionGuard(
            self.arm_names,
            torque_limit_scale=self.args.torque_limit_scale,
            max_tracking_error_rad=self.args.max_tracking_error,
            tracking_error_hold_s=self.args.tracking_error_hold,
            max_measured_speed_rad_s=self.args.max_measured_speed,
            startup_grace_s=self.args.startup_grace,
            lowstate_timeout_s=self.args.lowstate_timeout,
            feedback_timeout_s=self.args.feedback_timeout,
            started_at=time.monotonic(),
        )
        print("  executing ... (motion guard active)")
        deadline = time.monotonic() + info["duration"] + 25.0
        try:
            while not result_future.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
                now = time.monotonic()
                if self.arm_state_at is not None:
                    guard.observe_state(
                        q={n: self.state.get(n, 0.0) for n in self.arm_names},
                        dq={n: self.velocity.get(n, 0.0) for n in self.arm_names},
                        tau_est={n: self.effort.get(n, 0.0) for n in self.arm_names},
                        now=self.arm_state_at,
                    )
                if (self.feedback is not None
                        and self.feedback_at is not None
                        and self.feedback_seq != self._processed_feedback_seq):
                    try:
                        errors = _feedback_errors(self.feedback, self.arm_names)
                    except Exception as exc:  # fail safe while moving
                        guard.fail("feedback", f"{type(exc).__name__}: {exc}")
                    else:
                        guard.observe_feedback(errors, self.feedback_at)
                    self._processed_feedback_seq = self.feedback_seq
                if watcher.fault is not None and guard.fault is None:
                    guard.fail("live_scene", watcher.fault.message)
                fault = guard.fault or guard.poll(now)
                if fault is not None:
                    print(f"  SAFETY STOP ({fault.kind}): {fault.message}")
                    self._cancel_active()
                    if result_future.done():
                        print("  action result after safety stop: "
                              f"{result_future.result().result.error_code}")
                    raise LiveGraspError(
                        f"{label} stopped by motion guard "
                        f"({fault.kind}): {fault.message}"
                    )
            if not result_future.done():
                self._cancel_active()
                raise LiveGraspError(f"{label}: action timed out")
            result = result_future.result()
            self._active_handle = None
            self._active_result_future = None
            error_code = int(result.result.error_code)
            print(f"  action result error_code={error_code}")
            print(f"  motion guard {guard.summary()}")
            if error_code != 0:
                raise LiveGraspError(f"{label}: action failed with error_code={error_code}")
        finally:
            watcher.stop()
            if self._active_handle is not None:
                self._cancel_active()

        if not self._wait_until_settled():
            raise LiveGraspError(f"{label}: arm did not settle after the action")
        return info

    def _wait_until_settled(self) -> bool:
        deadline = time.monotonic() + self.args.settle_timeout
        still_since: Optional[float] = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            speeds = [abs(float(self.velocity.get(n, 99.0)))
                      for n in self.arm_names]
            if max(speeds, default=99.0) < self.args.settle_speed:
                if still_since is None:
                    still_since = time.monotonic()
                if time.monotonic() - still_since >= self.args.settle_time:
                    return True
            else:
                still_since = None
        return False

    def grip(self, closing: bool) -> str:
        request = SetBool.Request()
        request.data = bool(closing)
        response = self._call(
            self.grip_client, request, self.args.hand_timeout,
            f"right hand {'close' if closing else 'open'}",
        )
        action = "close" if closing else "open"
        print(f"  right hand {action}: success={response.success} "
              f"message={response.message!r}")
        if not response.success:
            raise LiveGraspError(
                f"right hand {action} failed: {response.message!r}"
            )
        self._spin_for(0.2)
        self.wait_for_fresh_state(5.0)
        return str(response.message)

    # -------------------------------------------------------------- program

    def startup(self, plan: Mapping) -> None:
        self.require_arm_sdk_owner()
        self.wait_for_services()
        self._wait_for_full_state()
        self.wait_for_fresh_state(5.0)
        self.check_closed_hand()
        self.check_waist("startup")
        hint = live_scene_hint(plan["scene"])
        self.refresh_scene(plan, hint, "startup")
        self.ensure_state_valid("startup")

    def approach(self, plan: Mapping, hint) -> int:
        segments_run = 0
        n = len(self.recipe["approach_checkpoints"])
        for index, target in enumerate(self.recipe["approach_checkpoints"]):
            label = f"approach checkpoint {index + 1}/{n}"
            attempts = 0
            while True:
                self.wait_for_fresh_state(5.0)
                self.check_waist(label)
                current = self._arm_vector()
                distance = lp.max_abs_difference(current, target)
                if distance <= self.args.checkpoint_tolerance:
                    print(f"  reached {label} (remaining {distance * 1000:.1f} mrad)")
                    break
                if attempts >= self.args.max_replans:
                    raise LiveGraspError(
                        f"{label}: not reached after {attempts} replans "
                        f"({distance:.3f} rad remaining)"
                    )
                attempts += 1
                self.refresh_scene(plan, hint, f"{label} pre-plan")
                self.ensure_state_valid(label)
                self.prepare_planning_guard(label)
                self.wait_for_fresh_state(5.0)
                points = self._plan_joint(target, label)
                pieces = self._split_pieces(points, label)
                piece = pieces[0]
                print(f"  planned {label}: {len(points)} points -> "
                      f"{len(pieces)} piece(s); executing first "
                      f"({len(piece['points'])} points, "
                      f"{piece['duration_s']:.2f}s, "
                      f"{piece['validation']['max_excursion_rad']:.3f} rad)")
                self.execute_segment(piece["points"], label, plan, hint)
                segments_run += 1
                if segments_run > self.args.max_total_segments:
                    raise LiveGraspError(
                        f"exceeded {self.args.max_total_segments} total segments; "
                        "stopping instead of retrying indefinitely"
                    )
        return segments_run

    def descend(self, plan: Mapping, hint) -> int:
        segments_run = 0
        while True:
            self.wait_for_fresh_state(5.0)
            self.check_waist("descent")
            current = self._arm_vector()
            distance = lp.max_abs_difference(current, self.recipe["q_g"])
            if distance <= self.args.checkpoint_tolerance:
                print(f"  reached grasp pose (remaining {distance * 1000:.1f} mrad)")
                break
            if segments_run >= self.args.max_replans:
                raise LiveGraspError(
                    f"grasp pose not reached after {segments_run} replans "
                    f"({distance:.3f} rad remaining)"
                )
            self.refresh_scene(plan, hint, "descent pre-plan")
            self.ensure_state_valid("descent")
            self.prepare_planning_guard("descent")
            self.wait_for_fresh_state(5.0)
            points = self._plan_cartesian("descent")
            pieces = self._split_pieces(points, "descent")
            piece = pieces[0]
            print(f"  planned descent: {len(points)} Cartesian points -> "
                  f"{len(pieces)} piece(s); executing first "
                  f"({len(piece['points'])} points, {piece['duration_s']:.2f}s, "
                  f"{piece['validation']['max_excursion_rad']:.3f} rad)")
            self.execute_segment(piece["points"], "descent", plan, hint)
            segments_run += 1
            if len(pieces) == 1:
                # This single piece was a complete live Cartesian path from
                # the measured pose to the target hand pose.  A 7-DoF arm can
                # reach that pose in more than one elbow/wrist configuration;
                # finishing on this complete pose path is what matters, not
                # matching the old IK nullspace in q_g.
                end_error = lp.max_abs_difference(
                    self._arm_vector(), piece["points"][-1]["q"]
                )
                print(f"  full live Cartesian path reached the target "
                      f"(end joint error {end_error * 1000:.1f} mrad)")
                if end_error > max(0.08, self.args.checkpoint_tolerance):
                    raise LiveGraspError(
                        "the full live Cartesian path did not reach its "
                        f"endpoint ({end_error:.3f} rad); refusing to close"
                    )
                break
            if segments_run > self.args.max_total_segments:
                raise LiveGraspError(
                    f"exceeded {self.args.max_total_segments} descent segments"
                )
        return segments_run

    def shutdown_active_goal(self) -> None:
        if self._active_handle is not None:
            self._cancel_active()


def run_live_grasp(node: LiveGraspNode, plan: Mapping, hint) -> None:
    segments = node.approach(plan, hint)
    node.ensure_state_valid("pre-grasp, hand closed")
    node.grip(False)  # open
    node.wait_for_fresh_state(5.0)
    node.ensure_state_valid("pre-grasp, hand open")
    segments += node.descend(plan, hint)
    message = node.grip(True)  # close
    if "grasped" not in message.lower():
        raise LiveGraspError(
            "right hand completed its close without reporting a grasp "
            f"(message={message!r}); no object was caught"
        )
    print(f"grasp sequence complete ({segments} replanned arm segments); "
          f"hand message: {message!r}")
    print("arm_sdk is still engaged; verify the grasp visually, then stop the "
          "stack deliberately (it also has the configured auto-release).")


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.live_table_margin < DEFAULT_TABLE_MARGIN_M - 1e-9:
        print(
            "live table safety floor must be at least "
            f"{DEFAULT_TABLE_MARGIN_M * 1000:.1f} mm",
            file=sys.stderr,
        )
        return 2
    if args.plan_table_fallback_margin < args.live_table_margin - 1e-9:
        print(
            "planning table fallback margin cannot be below the live safety floor",
            file=sys.stderr,
        )
        return 2
    try:
        plan = load_plan(args.plan)
    except (OSError, ValueError) as exc:
        print(f"cannot load plan: {exc}", file=sys.stderr)
        return 1
    try:
        scene_doc = json.loads(Path(args.scene).read_text(encoding="utf-8"))
        report = validate_scene_for_plan(
            plan, scene_doc, max_age_s=args.scene_max_age_s
        )
    except (OSError, ValueError, GuardRejected) as exc:
        print(f"scene gate failed: {exc}", file=sys.stderr)
        return 1
    try:
        recipe = lp.extract_recipe(plan)
    except lp.RecipeError as exc:
        print(f"plan is not usable by the live runner: {exc}", file=sys.stderr)
        return 1

    print(f"plan: {args.plan}")
    print(f"scene gate: scene_age={report['scene_age_s']:.1f}s, "
          f"plan_age={report['plan_age_s']:.1f}s, "
          f"table_margin={report['table_margin_m'] * 1000:.0f}mm")
    print(f"live table safety floor: {args.live_table_margin * 1000:.1f}mm; "
          f"planning guard fallback: "
          f"{args.plan_table_fallback_margin * 1000:.1f}mm")
    _print_recipe(plan, recipe)
    if not args.yes:
        print("DRY RUN -- no arm or hand command was sent.")
        return 0
    if not args.scene_url:
        print("real execution requires --scene-url", file=sys.stderr)
        return 1
    if not args.selfcheck_confirmed:
        print(
            "refusing real execution: this session must first complete the "
            "0.1 rad single-joint check; pass --selfcheck-confirmed only after "
            "that check has passed",
            file=sys.stderr,
        )
        return 1

    rclpy.init()
    node: Optional[LiveGraspNode] = None
    try:
        node = LiveGraspNode(recipe, args)
        node.startup(plan)
        hint = live_scene_hint(plan["scene"])
        run_live_grasp(node, plan, hint)
        return 0
    except Exception as exc:  # always cancel the active goal, then report
        print(f"LIVE GRASP FAILED: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.shutdown_active_goal()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
