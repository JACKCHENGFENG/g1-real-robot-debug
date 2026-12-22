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
import copy
import json
import math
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

from g1_core.artifacts import annotate_artifact, write_json_atomic
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE as _SAFETY
from g1_core.session import ActionKind, MotionSession

from . import live_plan as lp
from .arm_health import (
    DEFAULT_ABSOLUTE_TIMEOUT_S,
    DEFAULT_CASING_STOP_TEMPERATURE_C,
    DEFAULT_CASING_WARN_TEMPERATURE_C,
    DEFAULT_HOLD_TIMEOUT_S,
    DEFAULT_STOP_TEMPERATURE_C,
    DEFAULT_WARN_TEMPERATURE_C,
    DEFAULT_WINDING_STOP_TEMPERATURE_C,
    DEFAULT_WINDING_WARN_TEMPERATURE_C,
    ArmHealthError,
    ArmHealthGuard,
    ArmHealthThresholds,
    from_lowstate,
    validate_thresholds,
)
from .hand_bridge import format_motor_faults, motor_faults
from .arm_messages import (
    feedback_errors as _feedback_errors,
    to_trajectory as _to_trajectory,
)
from .motion_monitor import monitor_action
from .plan_validation import PlanRejected, SegmentLimits, validate_arm_segment
from .plan_io import default_plan, default_scene, load_plan
from .runtime_guard import (
    DEFAULT_APPROACH_GUARD_FALLBACK_M,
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
    MIN_APPROACH_GUARD_MARGIN_M,
    GuardRejected,
    LiveSceneWatcher,
    MotionGuard,
    approach_guard_candidates,
    fetch_live_scene,
    is_anchor_occlusion_error,
    is_bottle_outlier_error,
    is_live_scene_timeout_error,
    live_scene_hint,
    table_guard_candidates,
    validate_live_scene,
    validate_scene_for_plan,
)
from .scene_objects import make_scene_objects
from .table_guard import (
    DEFAULT_TABLE_CLEARANCE_MARGIN_M,
    MIN_TABLE_CLEARANCE_MARGIN_M,
    TableClearanceGuard,
)

ARM_SDK_TOPIC = "/arm_sdk"
ARM_SDK_OWNER = "g1_trajectory"
ACTION_NAME = "/g1_arm_controller/follow_joint_trajectory"
GRIP_SERVICE = "/g1_hand/right/grip"
RIGHT_HAND_STATE_TOPIC = "/dex3/right/state"
WAIST_NAMES = ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")
#: Hard cap for the per-run live table-angle gate override.  The default
#: safety-profile limit stays 2.0 deg; this is a narrow, explicitly logged
#: exception for robot-structure/camera drift when the table itself is static
#: (bottle/offset gates remain active).
MAX_LIVE_TABLE_ANGLE_TOL_DEG = 4.0


class LiveGraspError(RuntimeError):
    """The live grasp plan cannot be executed safely."""


def _temperature_threshold_kwargs(args) -> Dict[str, float]:
    """Build ArmHealthThresholds kwargs from legacy or per-channel CLI args."""
    channels = {
        "casing_stop_temperature_c": getattr(
            args, "arm_casing_temperature_stop", None
        ),
        "casing_warn_temperature_c": getattr(
            args, "arm_casing_temperature_warn", None
        ),
        "winding_stop_temperature_c": getattr(
            args, "arm_winding_temperature_stop", None
        ),
        "winding_warn_temperature_c": getattr(
            args, "arm_winding_temperature_warn", None
        ),
    }
    if any(value is not None for value in channels.values()):
        if not all(value is not None for value in channels.values()):
            raise ArmHealthError(
                "per-channel temperature mode requires all four of "
                "--arm-casing-temperature-stop/warn and "
                "--arm-winding-temperature-stop/warn"
            )
        return {key: float(value) for key, value in channels.items()}
    return {
        "stop_temperature_c": float(args.arm_temperature_stop),
        "warn_temperature_c": float(args.arm_temperature_warn),
    }


def _temperature_limit_text(thresholds: ArmHealthThresholds) -> str:
    if thresholds.per_channel:
        return (
            f"casing stop {thresholds.casing_stop_temperature_c:g} C / "
            f"winding stop {thresholds.winding_stop_temperature_c:g} C "
            f"(warn {thresholds.casing_warn_temperature_c:g}/"
            f"{thresholds.winding_warn_temperature_c:g} C)"
        )
    return (
        f"stop {thresholds.stop_temperature_c:g} C / "
        f"warn {thresholds.warn_temperature_c:g} C"
    )


def is_acceptable_goal_tolerance_violation(
    label: str,
    end_error_rad: float,
    checkpoint_tolerance_rad: float,
    arm_state_age_s: Optional[float],
) -> bool:
    """Allow a q_pre/approach -5 only when the arm stopped near the checkpoint.

    The trajectory node refuses to report success when the final lag exceeds
    its 50 mrad settle tolerance for 6 s (error_code -5).  At a high pre-grasp
    under gravity load the arm can settle 60-80 mrad short; the approach loop
    already re-checks the measured distance to its checkpoint, so treating a
    small -5 as a completed piece lets it either mark q_pre reached (within
    --checkpoint-tolerance) or plan a corrective piece.  Descent segments are
    never accepted here.  The cap is 0.10 rad and the arm state must be fresh.
    """
    if arm_state_age_s is None:
        return False
    if not math.isfinite(float(arm_state_age_s)) or float(arm_state_age_s) > 1.0:
        return False
    if not (
        label == "q_pre"
        or label.startswith("q_pre")
        or label.startswith("approach checkpoint")
    ):
        return False
    if end_error_rad is None or not math.isfinite(float(end_error_rad)):
        return False
    tolerance = float(checkpoint_tolerance_rad)
    if not math.isfinite(tolerance) or tolerance < 0.0:
        return False
    return (
        float(end_error_rad) <= tolerance + 1e-9
        and float(end_error_rad) <= 0.10 + 1e-9
    )


def _is_descent_label(label: str) -> bool:
    """True only for the descent phase (not startup/resume/approach)."""
    return str(label).strip().lower().startswith("descent")


def _make_arm_health_guard(args) -> ArmHealthGuard:
    """Construct the node's health guard from the validated CLI thresholds.

    I-43: I-42 expanded ``_temperature_threshold_kwargs`` to return per-channel
    keys (casing/winding stop/warn), but the node still splatted those keys
    directly into ``ArmHealthGuard(...)``.  That constructor only accepts a
    validated ``thresholds`` object or the legacy single ``stop/warn`` keys,
    so every per-channel real run crashed at startup before any arm motion
    (2026-12-19 15:33 attempt).  ``validate_thresholds`` is the single place
    that validates both modes; pass its result as ``thresholds=``.
    """
    return ArmHealthGuard(
        thresholds=validate_thresholds(**_temperature_threshold_kwargs(args)),
        hold_timeout_s=float(args.arm_hold_timeout),
        absolute_timeout_s=float(args.arm_absolute_timeout),
        lowstate_timeout_s=float(args.lowstate_timeout),
    )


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
    p.add_argument("--scene-frames", type=int, default=5,
                   help="frames averaged per live scene check (I-30: "
                        "frames=2 frequently missed the orange cap and fell "
                        "back to a biased body fit; 5 matches prepare)")
    p.add_argument("--scene-timeout", type=float,
                   default=DEFAULT_LIVE_SCENE_TIMEOUT_S)
    p.add_argument(
        "--session-report", type=Path, default=None,
        help="write the per-arm/hand-action MotionSession ledger as JSON "
             "(audit only; it does not control the stack)",
    )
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
    p.add_argument(
        "--approach-guard-fallback", type=float,
        default=DEFAULT_APPROACH_GUARD_FALLBACK_M,
        help="raised-table guard tried for live approach re-planning when the "
             "plan's nominal guard makes a fixed checkpoint or path invalid "
             "(default 180 mm; never below --approach-guard-floor)",
    )
    p.add_argument(
        "--approach-guard-floor", type=float,
        default=MIN_APPROACH_GUARD_MARGIN_M,
        help="hard floor for the live approach table guard (default and "
             "minimum 150 mm; the live 5 mm table floor, 10 mm continuous "
             "clearance guard and 20 mm descent guard are unchanged)",
    )
    p.add_argument(
        "--approach-attempts", type=int, default=20,
        help="MoveIt planning attempts for one approach re-plan",
    )
    p.add_argument(
        "--approach-plan-time", type=float, default=10.0,
        help="MoveIt time budget for one approach re-plan",
    )
    p.add_argument(
        "--replan-every-approach-piece", action="store_true",
        help="legacy behavior: replan from the measured state before every "
             "<=0.45 rad approach piece. By default, remaining pieces from "
             "one MoveIt plan are reused while the measured start stays within "
             "--start-tolerance and the live scene/guard/current-state checks "
             "pass; any deviation or invalid state falls back to a fresh plan",
    )
    p.add_argument(
        "--live-target-correction", action="store_true",
        help="shift the descent target by the bounded live-vs-plan bottle/"
             "table offset so the target and the live collision geometry stay "
             "consistent (I-28). Default is off: without it, descent planning "
             "fails closed when live-vs-plan drift exceeds the tight descent "
             "limits (bottle 12 mm / table tilt 1.25 deg). Correction is capped "
             "at 20 mm xy / 30 mm z / 2 deg table tilt and fails closed beyond "
             "that; only use when the live scene is trusted",
    )
    p.add_argument(
        "--freeze-descent-correction", action="store_true",
        help="I-47: take the bounded live-vs-plan target correction ONCE from "
             "the first descent measurement and reuse that fixed offset for "
             "every later descent segment instead of re-measuring each time. "
             "An open hand can push the bottle during descent; re-measuring "
             "then chases the bottle the hand itself moved. Only active when "
             "--live-target-correction is set; the same 20 mm xy / 30 mm z / "
             "2 deg bounds and all live-scene/drift/clearance gates still "
             "apply on the measurement that is frozen. Default off.",
    )
    p.add_argument(
        "--live-table-angle-tol-deg", type=float, default=None,
        help="per-run override for the live table-normal tolerance, in "
             "degrees (default: safety profile 2.0 deg; capped at 4.0 deg). "
             "Only the angle gate is relaxed; table-offset, bottle-centre and "
             "clearance guards stay at their configured limits. Intended for "
             "a verified static table where torso/camera flex causes the live "
             "table normal to drift.",
    )
    p.add_argument(
        "--open-settle-s", type=float, default=0.5,
        help="wait this long after the right hand reports open before the "
             "descent pre-plan live-scene check (default 0.5 s).  Opening "
             "fingers can transiently hide the orange cap from the head "
             "camera; this lets the view settle.  It does not relax any gate.",
    )
    p.add_argument(
        "--post-grasp-hold-s", type=float, default=0.0,
        help="after a successful close, hold at the grasp pose for this long "
             "while continuously monitoring right-hand motor mode/motorstate "
             "and arm health (default 0).  A hand or arm fault during the "
             "hold fails the run before the caller can report EXECUTE_OK.",
    )
    p.add_argument(
        "--live-scene-anchor-retries", type=int, default=2,
        help="on an orange-cap anchor/occlusion error only, retry the live "
             "scene measurement this many extra times before aborting "
             "(default 2).  Table/bottle drift errors are never retried.",
    )
    p.add_argument(
        "--live-scene-anchor-retry-delay-s", type=float, default=0.4,
        help="delay between orange-cap occlusion retries (default 0.4 s)",
    )
    p.add_argument(
        "--live-scene-anchor-grace-s", type=float, default=0.0,
        help="bounded occlusion fallback (default 0 = disabled): if the "
             "orange cap is hidden at q_pre/descent but the table is still "
             "measured, allow using the last valid orange_cap bottle with the "
             "current live table for this many seconds.  Target correction and "
             "all table/clearance/MotionGuard limits stay enforced; a stale "
             "anchor, table drift or any other gate failure still aborts.",
    )
    p.add_argument(
        "--table-clearance-margin", type=float,
        default=DEFAULT_TABLE_CLEARANCE_MARGIN_M,
        help="continuous measured-arm/table clearance guard above the current "
             "measured tabletop (default 10 mm, minimum 5 mm); this is checked "
             "against the actual joints while each arm segment is executing",
    )
    p.add_argument("--yes", action="store_true",
                   help="actually transmit arm/hand commands")
    p.add_argument("--selfcheck-confirmed", action="store_true",
                   help="operator confirms the current stack session already "
                        "completed the required 0.1 rad single-joint check")
    p.add_argument(
        "--resume-descent", action="store_true",
        help="the arm is already at the high pre-grasp with the hand open; "
             "skip startup/approach/open and continue with the descent and "
             "grasp close in the existing engaged stack",
    )
    p.add_argument(
        "--direct-approach", action="store_true",
        help="plan the closed-hand approach straight to q_pre instead of the "
             "saved intermediate checkpoints; all table guards, segment "
             "limits, live-scene gates and motion guards stay active",
    )
    p.add_argument(
        "--forward-stage-checkpoints", action="store_true",
        help="use only the forward-approach staging poses (wind-up, forward "
             "lift, rise above table) plus q_pre as approach checkpoints "
             "instead of every saved segment endpoint.  Keeps the plan's four "
             "approach legs, all table guards, segment limits, live-scene "
             "gates and motion guards; requires a plan prepared with "
             "--forward-approach and is mutually exclusive with "
             "--direct-approach",
    )
    p.add_argument("--hand-tolerance", type=float,
                   default=_SAFETY.live_hand_rest_tolerance_rad,
                   help="max rad the live right hand may differ from the "
                        "measured closed rest pose")
    p.add_argument("--waist-tolerance", type=float,
                   default=_SAFETY.live_waist_tolerance_rad,
                   help="max rad the live waist may differ from the plan's "
                        "scene pose (the target IK assumes that waist)")
    p.add_argument("--checkpoint-tolerance", type=float,
                   default=_SAFETY.live_checkpoint_tolerance_rad,
                   help="a checkpoint counts as reached within this max rad error")
    p.add_argument("--max-segment-excursion", type=float,
                   default=_SAFETY.max_segment_excursion_rad)
    p.add_argument("--max-segment-duration", type=float,
                   default=_SAFETY.max_segment_duration_s)
    p.add_argument("--max-replans", type=int, default=8,
                   help="maximum per-checkpoint replans/segments")
    p.add_argument("--max-total-segments", type=int, default=60)
    p.add_argument("--plan-time", type=float, default=10.0,
                   help="allowed planning time for one segment")
    p.add_argument("--attempts", type=int, default=10)
    p.add_argument("--velocity-scale", type=float, default=0.1)
    p.add_argument("--accel-scale", type=float, default=0.1)
    p.add_argument("--max-velocity", type=float,
                   default=_SAFETY.max_plan_velocity_rad_s,
                   help="cap on implied joint velocity passed to validate_plan")
    p.add_argument("--start-tolerance", type=float,
                   default=_SAFETY.live_start_tolerance_rad,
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
    p.add_argument(
        "--arm-temperature-stop", type=float,
        default=DEFAULT_STOP_TEMPERATURE_C,
        help="immediate safety stop when any arm motor temperature reaches "
             "this value (default 85 C, the official G1 casing limit; cannot "
             "be raised above 85 C)",
    )
    p.add_argument(
        "--arm-temperature-warn", type=float,
        default=DEFAULT_WARN_TEMPERATURE_C,
        help="log a warning when any arm motor reaches this temperature "
             "(default 70 C)",
    )
    p.add_argument(
        "--arm-casing-temperature-stop", type=float, default=None,
        help="per-channel mode: stop at casing (temperature[0]) >= this value "
             f"(official G1 casing limit 85 C; default in execute "
             f"{DEFAULT_CASING_STOP_TEMPERATURE_C:g} C)",
    )
    p.add_argument(
        "--arm-casing-temperature-warn", type=float, default=None,
        help="per-channel mode: warn at casing >= this value "
             f"(default {DEFAULT_CASING_WARN_TEMPERATURE_C:g} C)",
    )
    p.add_argument(
        "--arm-winding-temperature-stop", type=float, default=None,
        help="per-channel mode: stop at winding (temperature[1]) >= this value "
             f"(official G1 winding limit 120 C; default in execute "
             f"{DEFAULT_WINDING_STOP_TEMPERATURE_C:g} C)",
    )
    p.add_argument(
        "--arm-winding-temperature-warn", type=float, default=None,
        help="per-channel mode: warn at winding >= this value "
             f"(default {DEFAULT_WINDING_WARN_TEMPERATURE_C:g} C)",
    )
    p.add_argument(
        "--arm-hold-timeout", type=float, default=DEFAULT_HOLD_TIMEOUT_S,
        help="maximum seconds the right arm may stay non-rest without a "
             "completed motion step before a hold fault (default 60 s; "
             "capped at 180 s)",
    )
    p.add_argument(
        "--arm-absolute-timeout", type=float,
        default=DEFAULT_ABSOLUTE_TIMEOUT_S,
        help="absolute ceiling on continuous non-rest time (default 180 s; "
             "cannot be raised above 180 s)",
    )
    return p


def _print_recipe(plan: Mapping, recipe: Mapping) -> None:
    target = plan["target"]
    checkpoints = recipe["approach_checkpoints"]
    checkpoint_labels = list(recipe.get("approach_checkpoint_labels") or [])
    print(f"arm recipe: {len(checkpoints)} approach checkpoint(s), "
          f"right hand closed")
    for index, q in enumerate(checkpoints):
        label = "q_pre" if index == len(checkpoints) - 1 else f"checkpoint {index + 1}"
        if (
            index < len(checkpoint_labels)
            and checkpoint_labels[index]
            and checkpoint_labels[index] != label
        ):
            label = f"{label} ({checkpoint_labels[index]})"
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
        self.motion_session = MotionSession()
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
        self._table_clearance_guard = TableClearanceGuard()
        self._active_handle = None
        self._active_result_future = None
        self._live_scene: Optional[Mapping] = None
        self._live_plan: Optional[Mapping] = None
        self._live_raw: Optional[Mapping] = None
        self._last_valid_orange_bottle: Optional[Mapping] = None
        self._last_valid_orange_at: Optional[float] = None
        self._last_live_metrics: Optional[Mapping] = None
        self._last_planning_guard_m: Optional[float] = None
        self._last_target_correction: Optional[Mapping] = None
        # I-47: once frozen, the first bounded descent correction is reused for
        # all later descent segments so the hand stops chasing a bottle it may
        # have pushed itself.  Reset at the start of each run via descend().
        self._frozen_descent_correction: Optional[Mapping] = None
        self._arm_health_guard = _make_arm_health_guard(self.args)
        self._arm_health_sample = None
        self._arm_health_at: Optional[float] = None
        self._last_arm_warnings: Tuple[str, ...] = ()
        self._right_hand_motor_modes: Tuple[int, ...] = ()
        self._right_hand_motorstates: Tuple[int, ...] = ()
        self._right_hand_faults: Tuple = ()
        self._right_hand_motor_at: Optional[float] = None
        self._last_right_hand_faults: Tuple = ()
        self._segment_limits = SegmentLimits(
            self.args.max_velocity,
            self.args.max_segment_duration,
            self.args.start_tolerance,
            self.args.max_segment_excursion,
        )

        self._joint_state_subscription = self.create_subscription(
            JointState, "/joint_states", self._on_state, 50
        )
        self._setup_arm_health_subscription()
        self._setup_right_hand_motor_subscription()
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

    def _setup_arm_health_subscription(self) -> None:
        """Subscribe to the robot's /lowstate for temperature/mode monitoring."""
        try:
            from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
            from unitree_hg.msg import LowState
        except Exception as exc:  # noqa: BLE001 - ROS env may be incomplete
            raise LiveGraspError(
                "cannot subscribe to /lowstate arm health "
                f"(ROS/unitree_hg import failed: {exc}); refusing to run "
                "without temperature/mode monitoring"
            ) from exc
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._lowstate_subscription = self.create_subscription(
            LowState, "/lowstate", self._on_lowstate, qos
        )

    def _setup_right_hand_motor_subscription(self) -> None:
        """Subscribe to the raw Dex3 right-hand state for motor mode/faults.

        ``/joint_states`` carries finger positions but not ``mode`` /
        ``motorstate``; the raw ``/dex3/right/state`` topic does.  Without it a
        protected thumb (``mode=0``) is invisible to the arm runner (I-57).
        """
        try:
            from unitree_hg.msg import HandState
        except Exception as exc:  # noqa: BLE001 - ROS env may be incomplete
            raise LiveGraspError(
                "cannot subscribe to right hand motor health "
                f"(/dex3/right/state: ROS/unitree_hg import failed: {exc}); "
                "refusing to run without hand motor fault monitoring"
            ) from exc
        self._hand_state_subscription = self.create_subscription(
            HandState, RIGHT_HAND_STATE_TOPIC, self._on_right_hand_state, 10
        )

    def _on_right_hand_state(self, msg) -> None:
        now = time.monotonic()
        try:
            modes = tuple(int(m.mode) for m in msg.motor_state)
            motorstates = tuple(int(m.motorstate) for m in msg.motor_state)
            faults = motor_faults(modes, motorstates)
        except (AttributeError, TypeError, ValueError) as exc:
            print(f"WARNING: could not parse right-hand motor state: {exc}")
            return
        self._right_hand_motor_modes = modes
        self._right_hand_motorstates = motorstates
        self._right_hand_faults = faults
        self._right_hand_motor_at = now
        if faults != getattr(self, "_last_right_hand_faults", ()):
            if faults:
                print(
                    "WARNING: right hand motor fault: "
                    f"{format_motor_faults(faults)}"
                )
            else:
                print("right hand motor faults cleared")
            self._last_right_hand_faults = faults

    def _right_hand_motor_state_fresh(self, max_age: float = 1.0) -> bool:
        at = getattr(self, "_right_hand_motor_at", None)
        return at is not None and time.monotonic() - at <= max_age

    def _wait_for_right_hand_motor_state(self, timeout: float = 5.0) -> None:
        if not hasattr(self, "_right_hand_motor_at"):
            return  # unit tests construct the node without the subscription
        self._wait_until(
            self._right_hand_motor_state_fresh,
            timeout,
            "fresh right-hand motor state (/dex3/right/state)",
        )

    def _right_hand_motor_fault_list(self) -> Tuple:
        return tuple(getattr(self, "_right_hand_faults", ()) or ())

    def check_right_hand_motor_health(self, label: str) -> None:
        """Fail fast when any right-hand motor is disabled or faulted."""
        if not hasattr(self, "_right_hand_motor_at"):
            return  # unit tests construct the node without the subscription
        self._wait_for_right_hand_motor_state()
        faults = self._right_hand_motor_fault_list()
        modes = getattr(self, "_right_hand_motor_modes", ())
        motorstates = getattr(self, "_right_hand_motorstates", ())
        print(
            f"  right hand motors ({label}): "
            f"modes={list(modes)} motorstates={list(motorstates)}"
        )
        if faults:
            raise LiveGraspError(
                f"right hand motor fault ({label}): "
                f"{format_motor_faults(faults)}.  A hand motor with mode!=1 "
                "or motorstate!=0 is disabled/protected and cannot close; "
                "refusing to close the hand.  A latched protection (e.g. "
                "thumb_2 mode=0 motorstate=512) needs a robot power cycle; "
                "re-check mode/motorstate after reboot before any next grasp."
            )

    def _on_lowstate(self, msg) -> None:
        now = time.monotonic()
        try:
            sample = from_lowstate(msg, captured_at=now)
        except ArmHealthError as exc:
            # Let the guard record the parse fault; it is sticky and
            # require_arm_health() will refuse to continue.
            self._arm_health_guard.observe(msg, now)
            print(f"WARNING: could not parse /lowstate arm health: {exc}")
            return
        self._arm_health_sample = sample
        self._arm_health_at = now
        self._arm_health_guard.observe(sample, now)
        warnings = self._arm_health_guard.warnings
        if warnings and warnings != self._last_arm_warnings:
            print("WARNING: arm temperature: " + "; ".join(warnings))
        self._last_arm_warnings = warnings

    def _arm_health_fault(self, now: Optional[float] = None):
        guard = getattr(self, "_arm_health_guard", None)
        if guard is None:
            return None
        # When no explicit timestamp is given, let the guard use its own
        # clock (the node uses time.monotonic for both; tests inject a clock).
        faults = guard.poll() if now is None else guard.poll(float(now))
        return faults[0] if faults else None

    def require_arm_health(self, label: str) -> None:
        """Fail fast on stale/over-temperature/disabled/non-rest-held arms."""
        fault = self._arm_health_fault()
        if fault is not None:
            raise LiveGraspError(
                f"arm health guard ({label}): {fault.kind}: {fault.message}"
            )

    def _wait_for_arm_health(self, timeout: float = 5.0) -> None:
        limit = float(self.args.lowstate_timeout)
        self._wait_until(
            lambda: (
                self._arm_health_at is not None
                and time.monotonic() - self._arm_health_at <= limit
            ),
            timeout, "fresh /lowstate arm health",
        )

    def _refresh_arm_health_after_blocking(self, label: str) -> None:
        """Wait for a fresh /lowstate sample after a blocking HTTP call (I-33).

        ``fetch_live_scene`` is a blocking urllib call made from the node's
        single-threaded execution loop.  With the I-31 default of 5 frames it
        can starve /lowstate callbacks for >1 s; the arm health guard's stale
        timer must not fire for a gap caused by our own blocking request.
        Spin briefly for a fresh sample before the next health check.  If
        /lowstate is genuinely gone this still times out and the run aborts,
        and the normal stale fault is recorded by the next ``poll``.
        """
        timeout = max(2.0, float(self.args.lowstate_timeout) * 2.0)
        try:
            self._wait_for_arm_health(timeout=timeout)
        except LiveGraspError as exc:
            raise LiveGraspError(
                f"arm health guard ({label}): {exc}"
            ) from exc

    def _planning_deadline(self) -> Optional[float]:
        """Absolute monotonic deadline for a non-rest planning/service call."""
        guard = getattr(self, "_arm_health_guard", None)
        if guard is None:
            return None
        state = guard.hold_state()
        if not state["non_rest"]:
            return None
        thresholds = guard.thresholds
        deadlines: list[float] = []
        if state["non_rest_since"] is not None:
            deadlines.append(
                float(state["non_rest_since"]) + thresholds.absolute_timeout_s
            )
        if state["last_progress_at"] is not None:
            deadlines.append(
                float(state["last_progress_at"]) + thresholds.hold_timeout_s
            )
        return min(deadlines) if deadlines else None

    def _arm_health_summary(self) -> str:
        sample = self._arm_health_sample
        if sample is None:
            return "no /lowstate"
        right = [
            motor for index, motor in sample.motors.items() if index >= 22
        ]
        left = [
            motor for index, motor in sample.motors.items() if index < 22
        ]
        right_max = max((m.temperature_c for m in right), default=0.0)
        left_max = max((m.temperature_c for m in left), default=0.0)
        # The guard updates this on every observed sample.
        rest_dev = self._arm_health_guard.hold_state()["rest_deviation_rad"]
        limit_text = _temperature_limit_text(self._arm_health_guard.thresholds)
        return (
            f"right max {right_max:.0f} C / left max {left_max:.0f} C; "
            f"right rest deviation {rest_dev * 1000:.1f} mrad; "
            f"limit {limit_text} / "
            f"hold {self.args.arm_hold_timeout:.0f} s"
        )

    def _write_diagnostics(self, name: str, payload: Mapping) -> None:
        """Persist a small state snapshot next to the session report.

        The 2026-12-19 descent failure (I-28) left no pre-descent joint state
        on disk, so offline reproduction had to guess the actual arm pose.
        These sidecar files make future failures reproducible without adding
        any control path.  They are only written when ``--session-report`` was
        supplied by the caller.
        """
        report = getattr(self.args, "session_report", None)
        if report is None:
            return
        path = Path(report)
        target = path.with_name(f"{path.stem}.{name}.json")
        try:
            document = annotate_artifact(
                dict(payload), kind="live_diagnostics",
                producer="g1_moveit.live_grasp",
            )
            write_json_atomic(target, document)
            print(f"  diagnostics ({name}) written: {target}")
        except Exception as exc:  # noqa: BLE001 - diagnostics must never abort motion
            print(f"WARNING: could not write {name} diagnostics: {exc}")

    def _descent_diagnostic_payload(self) -> Dict:
        """Current arm/waist state + live scene, safe to write before descent."""
        arm_q = self._arm_vector()
        waist = self._waist_vector()
        plan_waist = [
            float(self.start_positions[self.start_names.index(name)])
            for name in WAIST_NAMES
        ]
        return {
            "captured_at": time.time(),
            "arm_q": list(arm_q),
            "q_pre": list(self.recipe["q_pre"]),
            "q_g": list(self.recipe["q_g"]),
            "waist_q": list(waist),
            "plan_waist_q": plan_waist,
            "last_planning_guard_m": self._last_planning_guard_m,
            "live_scene": self._live_scene,
            "live_raw": getattr(self, "_live_raw", None),
            "live_metrics": getattr(self, "_last_live_metrics", None),
            "arm_health": self._arm_health_summary(),
        }

    def _descent_target(self, label: str):
        """Return (position, orientation, correction-info) for the descent.

        Without ``--live-target-correction`` this is the saved plan target
        unchanged.  With it, the target is shifted by the bounded live-vs-plan
        bottle/table offset (see ``live_plan.corrected_descent_target``); the
        shift is recorded and fails closed beyond its limits.
        """
        position = [float(v) for v in self.recipe["grasp_position"]]
        orientation = [
            float(v) for v in self.recipe["grasp_orientation_xyzw"]
        ]
        if not bool(getattr(self.args, "live_target_correction", False)):
            self._last_target_correction = None
            return position, orientation, None
        # I-47: when freeze is requested, reuse the first bounded correction
        # for every later descent segment.  An open hand can nudge the bottle
        # while descending; re-measuring then chases the bottle the hand moved
        # itself and can leave the close point behind it.  The frozen value is
        # still a fully gate-validated measurement from the first segment.
        if (
            bool(getattr(self.args, "freeze_descent_correction", False))
            and self._frozen_descent_correction is not None
        ):
            info = self._frozen_descent_correction
            self._last_target_correction = info
            print(
                f"  live target correction ({label}): FROZEN from first "
                f"descent measurement; xy=({info['delta_xy_m'][0] * 1000:+.1f}, "
                f"{info['delta_xy_m'][1] * 1000:+.1f}) mm, "
                f"dz={info['delta_z_m'] * 1000:+.1f} mm; target "
                f"[{', '.join(f'{float(v):+.4f}' for v in info['position'])}]"
            )
            return [float(v) for v in info["position"]], orientation, info
        plan_scene = None
        if isinstance(getattr(self, "_live_plan", None), Mapping):
            scene = self._live_plan.get("scene")
            if isinstance(scene, Mapping):
                plan_scene = scene
        if plan_scene is None or self._live_scene is None:
            raise LiveGraspError(
                f"live target correction ({label}) requested but no live/plan "
                "scene is available"
            )
        try:
            angle_tol_deg = getattr(
                self.args, "live_table_angle_tol_deg", None
            )
            correction_kwargs = {}
            if angle_tol_deg is not None:
                # I-45: when the operator explicitly allows a larger table
                # normal drift for a static table, the bounded target
                # correction may use the same angle bound (still capped by
                # the CLI validation at 4.0 deg).  xy/z bounds stay 20/30 mm.
                correction_kwargs["max_angle_rad"] = math.radians(
                    float(angle_tol_deg)
                )
            info = lp.corrected_descent_target(
                plan_scene, self._live_scene, position,
                **correction_kwargs,
            )
        except lp.RecipeError as exc:
            raise LiveGraspError(
                f"live target correction ({label}) refused: {exc}"
            ) from exc
        self._last_target_correction = info
        if bool(getattr(self.args, "freeze_descent_correction", False)):
            self._frozen_descent_correction = info
        print(
            f"  live target correction ({label}): "
            f"xy=({info['delta_xy_m'][0] * 1000:+.1f}, "
            f"{info['delta_xy_m'][1] * 1000:+.1f}) mm, "
            f"dz={info['delta_z_m'] * 1000:+.1f} mm, "
            f"table tilt={info['table_angle_deg']:.2f} deg; target "
            f"[{', '.join(f'{float(v):+.4f}' for v in info['position'])}]"
        )
        return [float(v) for v in info["position"]], orientation, info

    def _enforce_descent_scene_gate(self, plan: Mapping) -> None:
        """Fail closed on uncorrected descent when live drift is too large.

        I-28's 91.4% collision happened at live drift 16.2 mm / 1.76 deg,
        while the normal live gate allows 20 mm / 2.0 deg.  When the target is
        NOT corrected from the live scene, the target and collision geometry
        can disagree enough to make the descent invalid.  Require much tighter
        agreement in that mode; the operator must re-measure/re-prepare or
        explicitly opt into bounded target correction.
        """
        if bool(getattr(self.args, "live_target_correction", False)):
            return
        live_raw = getattr(self, "_live_raw", None)
        if live_raw is None:
            raise LiveGraspError(
                "descent live-scene drift gate: no fresh live scene"
            )
        try:
            metrics = validate_live_scene(
                plan["scene"], live_raw,
                table_angle_tol_rad=math.radians(1.25),
                bottle_xy_tol_m=0.012,
            )
        except GuardRejected as exc:
            raise LiveGraspError(
                "descent live-scene drift gate: live scene differs too much "
                f"from the plan for the uncorrected target ({exc}); re-measure/"
                "re-prepare, or pass --live-target-correction only if the live "
                "scene is trusted"
            ) from exc
        print(
            "  descent live-scene drift gate: bottle "
            f"{metrics['bottle_xy_mm']:.1f} mm / table "
            f"{metrics['table_angle_deg']:.2f} deg within tight limits "
            "(12 mm / 1.25 deg; target uncorrected)"
        )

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

    def _call(
        self,
        client,
        request,
        timeout: float,
        what: str,
        *,
        deadline: Optional[float] = None,
    ):
        if not client.wait_for_service(timeout_sec=5.0):
            raise LiveGraspError(f"{what}: service unavailable")
        future = client.call_async(request)
        hard_deadline = time.monotonic() + float(timeout)
        if deadline is not None:
            hard_deadline = min(hard_deadline, float(deadline))
        while not future.done() and time.monotonic() < hard_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            # I-34/I-36: a long OMPL/hold call is exactly when shoulder
            # temperature can run away.  Poll the arm-health guard inside the
            # blocking wait so a soft temperature stop aborts promptly instead
            # of after the planner returns.
            health = self._arm_health_fault()
            if health is not None:
                raise LiveGraspError(
                    f"arm health guard ({what}): "
                    f"{health.kind}: {health.message}"
                )
        if not future.done():
            if deadline is not None and time.monotonic() >= float(deadline):
                raise LiveGraspError(
                    f"{what}: non-rest hold deadline reached while waiting "
                    "for the service (arm not returned to rest in time)"
                )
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
            self.scene_client, request, 10.0,
            f"apply_planning_scene ({label})",
            deadline=self._planning_deadline(),
        )
        if not response.success:
            raise LiveGraspError(f"MoveIt refused the collision scene ({label})")

    def _guard_for_margin(
        self, plan: Mapping, margin_m: float, guard: Optional[Mapping] = None
    ):
        if guard is None:
            guard = plan.get("table_guard")
        if not isinstance(guard, Mapping) or not guard.get("enabled"):
            return None
        raised = dict(guard)
        raised["top_margin_m"] = float(margin_m)
        return raised

    def _store_last_valid_anchor(self, live: Mapping) -> None:
        try:
            bottle = live["bottle"]
            if (
                isinstance(bottle, Mapping)
                and bottle.get("axis_source") == "orange_cap"
            ):
                self._last_valid_orange_bottle = copy.deepcopy(dict(bottle))
                self._last_valid_orange_at = time.monotonic()
        except Exception:  # noqa: BLE001 - diagnostic cache only
            pass

    def _anchor_fallback_scene(
        self, plan: Mapping, live: Optional[Mapping], label: str
    ) -> Optional[Tuple[Mapping, Mapping, float]]:
        """Bounded last-valid orange_cap fallback with the *current* table.

        Only used when ``--live-scene-anchor-grace-s`` is explicitly > 0 and
        the current failed measurement still has a valid table.  The bottle
        comes from the last successful orange_cap measurement within the
        grace window; all table/offset/angle/anchor-height gates are then
        evaluated on the synthetic scene (fail closed).
        """
        grace = float(
            getattr(self.args, "live_scene_anchor_grace_s", 0.0)
        )
        if (
            grace <= 0.0
            or self._last_valid_orange_bottle is None
            or self._last_valid_orange_at is None
            or not isinstance(live, Mapping)
            or not isinstance(live.get("table"), Mapping)
        ):
            return None
        age = time.monotonic() - self._last_valid_orange_at
        if age < -5.0 or age > grace:
            return None
        synthetic = copy.deepcopy(dict(live))
        synthetic["ok"] = True
        synthetic["bottle"] = copy.deepcopy(self._last_valid_orange_bottle)
        angle_tol_deg = getattr(self.args, "live_table_angle_tol_deg", None)
        try:
            if angle_tol_deg is None:
                metrics = validate_live_scene(plan["scene"], synthetic)
            else:
                metrics = validate_live_scene(
                    plan["scene"],
                    synthetic,
                    table_angle_tol_rad=math.radians(float(angle_tol_deg)),
                )
        except GuardRejected as exc:
            print(
                f"  live scene ({label}): last-valid orange_cap fallback "
                f"failed its gates ({exc})"
            )
            return None
        return synthetic, metrics, age

    def refresh_scene(self, plan: Mapping, hint, label: str) -> Mapping:
        waist = self._waist_vector()
        retries = max(
            0, int(getattr(self.args, "live_scene_anchor_retries", 2))
        )
        retry_delay = float(
            getattr(self.args, "live_scene_anchor_retry_delay_s", 0.4)
        )
        attempts = 1 + retries
        live = None
        metrics = None
        scene = None
        timeout_retried = False
        for attempt in range(attempts):
            try:
                live = fetch_live_scene(
                    self.args.scene_url, waist,
                    frames=self.args.scene_frames,
                    timeout_s=self.args.scene_timeout,
                    hint_xy=hint[:2], hint_radius_m=hint[2],
                )
                angle_tol_deg = getattr(
                    self.args, "live_table_angle_tol_deg", None
                )
                if angle_tol_deg is None:
                    metrics = validate_live_scene(plan["scene"], live)
                else:
                    metrics = validate_live_scene(
                        plan["scene"], live,
                        table_angle_tol_rad=math.radians(float(angle_tol_deg)),
                    )
                scene = lp.merged_scene(plan["scene"], live)
                self._store_last_valid_anchor(live)
                break
            except GuardRejected as exc:
                descent_outlier = (
                    _is_descent_label(label)
                    and is_bottle_outlier_error(exc)
                )
                timeout_error = is_live_scene_timeout_error(exc)
                retryable = (
                    is_anchor_occlusion_error(exc) or descent_outlier
                )
                if timeout_error and not timeout_retried and attempt + 1 < attempts:
                    # A slow/occluded measurement or a request queued behind
                    # the during-motion watcher can exceed one timeout.  Try
                    # the same measurement once more; every gate still runs on
                    # the returned scene and a second timeout still fails.
                    timeout_retried = True
                    print(
                        f"  live scene ({label}): request timed out; retrying "
                        f"once after {retry_delay:.2f}s"
                    )
                    self._refresh_arm_health_after_blocking(label)
                    if retry_delay > 0.0:
                        time.sleep(retry_delay)
                    continue
                if (
                    attempt + 1 < attempts
                    and retryable
                ):
                    reason = (
                        "descent bottle-centre outlier"
                        if descent_outlier
                        else "orange-cap anchor/occlusion"
                    )
                    print(
                        f"  live scene ({label}): {reason} "
                        f"({exc}); retry {attempt + 1}/{attempts - 1} after "
                        f"{retry_delay:.2f}s"
                    )
                    self._refresh_arm_health_after_blocking(label)
                    if retry_delay > 0.0:
                        time.sleep(retry_delay)
                    continue
                if is_anchor_occlusion_error(exc) or descent_outlier:
                    fallback = self._anchor_fallback_scene(plan, live, label)
                    if fallback is not None:
                        live, metrics, age = fallback
                        scene = lp.merged_scene(plan["scene"], live)
                        grace = float(
                            getattr(
                                self.args,
                                "live_scene_anchor_grace_s",
                                0.0,
                            )
                        )
                        reason = (
                            "orange-cap anchor missing"
                            if is_anchor_occlusion_error(exc)
                            else "descent bottle-centre outlier"
                        )
                        print(
                            f"  live scene ({label}): {reason}; "
                            f"using last valid orange_cap bottle "
                            f"from {age:.2f}s ago with the current table "
                            f"(bounded grace {grace:.1f}s)"
                        )
                        break
                raise LiveGraspError(f"live scene ({label}): {exc}") from exc
        if live is None or metrics is None or scene is None:
            raise LiveGraspError(
                f"live scene ({label}): no usable measurement after "
                f"{attempts} attempt(s)"
            )
        # Keep the merged scene for the two different guard uses: the live
        # state check uses the required 5 mm safety floor, while planning
        # prefers the plan's larger guard when the current state permits it.
        self._live_scene = scene
        self._live_plan = plan
        self._live_raw = live
        self._last_live_metrics = metrics
        axis_source = None
        try:
            axis_source = live["bottle"].get("axis_source")
        except Exception:  # noqa: BLE001 - optional diagnostic only
            axis_source = None
        print(
            f"  live scene ({label}): "
            f"table d={metrics['table_offset_mm']:.1f}mm/"
            f"{metrics['table_angle_deg']:.2f}deg, "
            f"bottle dxy={metrics['bottle_xy_mm']:.1f}mm"
            + (f", axis_source={axis_source}" if axis_source else "")
        )
        # I-33: the 5-frame HTTP request above can block this single-threaded
        # node for >1 s.  Refresh /lowstate before any subsequent health check
        # so the sticky stale guard cannot trip on our own blocking call.
        self._refresh_arm_health_after_blocking(label)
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
        validity = self._call(
            self.validity_client, request, 15.0,
            f"check_state_validity ({label})",
            deadline=self._planning_deadline(),
        )
        # I-39: the blocking /check_state_validity call can itself leave the
        # 20 Hz hand /joint_states older than 1 s when it returns.  Callers
        # read the arm immediately afterwards (e.g. the reused-piece start
        # deviation check); refresh here so a healthy hand shape is not
        # rejected as stale.  If the hand stream is genuinely gone this times
        # out and fails, keeping the same fail-closed behaviour.
        self.wait_for_fresh_state(5.0)
        return validity

    def _robot_state_for_arm(self, arm_q: Sequence[float]) -> RobotState:
        """Live full-body state with only the right-arm joints overridden."""
        self._require_fresh_state("building a target planning state")
        overrides = dict(zip(self.arm_names, (float(v) for v in arm_q)))
        msg = RobotState()
        msg.is_diff = False
        msg.joint_state.name = list(self.start_names)
        msg.joint_state.position = [
            float(overrides.get(name, self.state[name]))
            for name in self.start_names
        ]
        return msg

    def _target_state_valid(
        self, arm_q: Sequence[float], label: str
    ) -> Tuple[bool, list]:
        """Check a candidate fixed approach target under the current guard."""
        self.wait_for_fresh_state(5.0)
        request = GetStateValidity.Request()
        request.robot_state = self._robot_state_for_arm(arm_q)
        response = self._call(
            self.validity_client, request, 15.0,
            f"check_state_validity ({label})",
            deadline=self._planning_deadline(),
        )
        contacts = [
            f"{c.contact_body_1} x {c.contact_body_2} "
            f"({c.depth * 1000:.1f} mm)"
            for c in response.contacts
        ]
        return bool(response.valid), contacts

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
        self.require_arm_health(label)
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

    def prepare_planning_guard(
        self, label: str, guard_key: str = "table_guard",
        strict: bool = False, preferred_margin: Optional[float] = None,
    ) -> float:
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
        guard = self._live_plan.get(guard_key)
        if not isinstance(guard, Mapping) or not guard.get("enabled"):
            raise LiveGraspError(
                f"plan has no enabled {guard_key} for live planning ({label})"
            )
        nominal_margin = float(guard["top_margin_m"])
        plan_margin = nominal_margin
        if preferred_margin is not None:
            plan_margin = min(
                float(preferred_margin), nominal_margin
            )
            plan_margin = max(plan_margin, self.args.live_table_margin)
        if strict:
            self._apply_scene(
                self._live_scene,
                self._guard_for_margin(
                    self._live_plan, plan_margin, guard=guard
                ),
                f"{label} strict planning guard {guard_key} "
                f"{plan_margin * 1000:.0f}mm",
            )
            last = self._query_state_validity(
                f"{label} strict planning guard {plan_margin * 1000:.0f}mm"
            )
            if last.valid:
                self._last_planning_guard_m = plan_margin
                print(
                    f"  planning guard ({label}): "
                    f"{plan_margin * 1000:.1f} mm (strict {guard_key}; "
                    "no low fallback for this phase)"
                )
                return plan_margin
            contacts = [
                f"{c.contact_body_1} x {c.contact_body_2} "
                f"({c.depth * 1000:.1f} mm)"
                for c in last.contacts
            ]
            raise LiveGraspError(
                f"{label}: current state is not valid under the required "
                f"{guard_key} ({plan_margin * 1000:.1f} mm); refusing to "
                f"fall back to a lower approach path. Contacts: "
                f"{contacts or 'none'}"
            )
        candidates = table_guard_candidates(
            plan_margin, self.args.live_table_margin,
            self.args.plan_table_fallback_margin,
        )
        last = None
        for margin in candidates:
            self._apply_scene(
                self._live_scene,
                self._guard_for_margin(self._live_plan, margin, guard=guard),
                f"{label} planning guard {margin * 1000:.0f}mm",
            )
            last = self._query_state_validity(
                f"{label} planning guard {margin * 1000:.0f}mm"
            )
            if last.valid:
                self._last_planning_guard_m = margin
                if margin < nominal_margin:
                    print(
                        f"  planning guard ({label}): {margin * 1000:.1f} mm "
                        f"(inside the plan's {nominal_margin * 1000:.1f} mm guard; "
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

    def check_open_hand(self) -> None:
        live = self._right_hand_vector()
        worst = max((abs(float(v)) for v in live), default=0.0)
        print(f"  right hand max |q| (open check): {worst:.3f} rad")
        if worst > 0.20:
            raise LiveGraspError(
                "right hand is not open at the resumed descent "
                f"(max |q| {worst:.3f} rad > 0.200); refusing"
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
        self.check_right_hand_motor_health("startup")
        self.check_closed_hand()
        self.check_waist("startup")
        hint = live_scene_hint(plan["scene"])
        self.refresh_scene(plan, hint, "startup")
        self.ensure_state_valid("startup")
        return hint

    # --------------------------------------------------------------- motion

    def _plan_joint(
        self,
        q_target: Sequence[float],
        label: str,
        *,
        attempts: Optional[int] = None,
        plan_time: Optional[float] = None,
    ) -> list:
        attempts = int(self.args.attempts if attempts is None else attempts)
        plan_time = float(self.args.plan_time if plan_time is None else plan_time)
        if attempts <= 0 or plan_time <= 0.0:
            raise LiveGraspError("planning attempts/time must be positive")
        state = self._robot_state()
        request = GetMotionPlan.Request()
        mpr = request.motion_plan_request
        mpr.group_name = "right_arm"
        mpr.num_planning_attempts = attempts
        mpr.allowed_planning_time = plan_time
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
            self.plan_client, request, plan_time + 30.0,
            f"plan_kinematic_path ({label})",
            deadline=self._planning_deadline(),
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

    def _plan_cartesian(self, label: str, target=None) -> list:
        state = self._robot_state()
        if target is None:
            position, orientation, _ = self._descent_target(label)
        else:
            position, orientation = target
        x, y, z = (float(v) for v in position)
        qx, qy, qz, qw = (float(v) for v in orientation)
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
            deadline=self._planning_deadline(),
        )
        if response.error_code.val != 1:
            raise LiveGraspError(
                f"compute_cartesian_path ({label}) failed: "
                f"error_code={response.error_code.val}"
            )
        if response.fraction < 0.999:
            partial: list = []
            try:
                partial = lp.message_points(response.solution, self.arm_names)
            except Exception:  # noqa: BLE001 - only for diagnostics
                partial = []
            last_q = partial[-1]["q"] if partial else None
            try:
                self._write_diagnostics("descent_failure", {
                    "label": label,
                    "fraction": float(response.fraction),
                    "partial_points": len(partial),
                    "last_q": last_q,
                    "target_q_g": list(self.recipe["q_g"]),
                    "target_position": [x, y, z],
                    "target_correction": getattr(
                        self, "_last_target_correction", None
                    ),
                    "last_planning_guard_m": self._last_planning_guard_m,
                    "live_scene": self._live_scene,
                    "live_raw": getattr(self, "_live_raw", None),
                    "live_metrics": getattr(self, "_last_live_metrics", None),
                })
            except Exception as exc:  # noqa: BLE001 - never mask the real error
                print(f"WARNING: descent-failure diagnostics failed: {exc}")
            last_text = (
                "[" + ", ".join(f"{v:+.4f}" for v in last_q) + "]"
                if last_q else "none"
            )
            raise LiveGraspError(
                f"compute_cartesian_path ({label}) only "
                f"{response.fraction * 100:.1f}% (collision?); "
                f"partial_points={len(partial)} last_q={last_text} "
                f"target_q_g={[round(float(v), 4) for v in self.recipe['q_g']]}"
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
        with self.motion_session.action(ActionKind.ARM, label):
            return self._execute_segment(points, label, plan, scene_hint)

    def _execute_segment(
        self,
        points: Sequence[Mapping],
        label: str,
        plan: Mapping,
        scene_hint,
    ) -> Dict:
        if len(points) < 2:
            raise LiveGraspError(f"{label}: empty trajectory")
        self.require_arm_health(label)
        self.wait_for_fresh_state(5.0)
        # Capture the waist before the goal is sent.  Sending/accepting an
        # action can take ~1 s while the single-threaded executor is busy;
        # reading the waist after the goal was accepted could fail the action
        # with "left/right hand state stale 1.01s" even though the arm was
        # already moving (2026-12-19 16:25 attempt, I-44).  The watcher only
        # needs the waist pose at goal-send time, so capture it while the
        # state is freshly verified and never require hand freshness after
        # the goal has been accepted.
        watcher_waist = self._waist_vector()
        self._wait_for_monitor_data(5.0)
        msg = _to_trajectory(points, self.arm_names)
        measured = {name: float(self.state[name]) for name in self.arm_names}
        if self._live_scene is None:
            raise LiveGraspError(
                f"{label}: no live table scene for the continuous clearance guard"
            )
        try:
            self._table_clearance_guard.configure(
                self._live_scene, plan.get("table_guard"),
                margin_m=float(self.args.table_clearance_margin),
            )
            clearance = self._table_clearance_guard.check(self.state)
        except Exception as exc:
            raise LiveGraspError(
                f"{label}: arm/table clearance guard failed: "
                f"{type(exc).__name__}: {exc}"
            ) from exc
        if clearance is not None:
            raise LiveGraspError(f"{label}: {clearance}")
        try:
            info = validate_arm_segment(
                msg, measured, self._segment_limits,
                label=label, excursion_reference="start",
            )
        except PlanRejected as exc:
            raise LiveGraspError(f"{label} rejected before execution: {exc}") from exc
        excursion = info["excursion_rad"]
        print(f"  arm {label}: {len(points)} points, "
              f"{info['duration']:.2f}s, start_dev "
              f"{info['start_deviation'] * 1000:.1f} mrad, "
              f"excursion {excursion:.3f} rad ({info['excursion_joint']}), "
              f"peak_v {info['peak_velocity']:.3f} rad/s")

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

        angle_tol_deg = getattr(self.args, "live_table_angle_tol_deg", None)
        watcher = LiveSceneWatcher(
            self.args.scene_url, plan["scene"], watcher_waist,
            frames=self.args.scene_frames,
            timeout_s=self.args.scene_timeout,
            hint_xy=scene_hint[:2], hint_radius_m=scene_hint[2],
            table_angle_tol_rad=(
                None if angle_tol_deg is None
                else math.radians(float(angle_tol_deg))
            ),
            anchor_retries=int(
                getattr(self.args, "live_scene_anchor_retries", 2)
            ),
            anchor_retry_delay_s=float(
                getattr(self.args, "live_scene_anchor_retry_delay_s", 0.4)
            ),
            anchor_fallback_bottle=self._last_valid_orange_bottle,
            anchor_fallback_captured_at=self._last_valid_orange_at,
            anchor_grace_s=float(
                getattr(self.args, "live_scene_anchor_grace_s", 0.0)
            ),
            allow_bottle_outlier_fallback=_is_descent_label(label),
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

        def read_arm_state():
            return self.state, self.velocity, self.effort, self.arm_state_at

        def read_feedback():
            if (self.feedback is None or self.feedback_at is None
                    or self.feedback_seq == self._processed_feedback_seq):
                return None
            self._processed_feedback_seq = self.feedback_seq
            return (
                _feedback_errors(self.feedback, self.arm_names),
                self.feedback_at,
            )

        def extra_fault():
            health = self._arm_health_fault()
            if health is not None:
                return (
                    "arm_health",
                    f"{health.kind}: {health.message}",
                )
            try:
                clearance = self._table_clearance_guard.check(self.state)
            except Exception as exc:
                return (
                    "table_clearance",
                    "arm/table clearance guard failed: "
                    f"{type(exc).__name__}: {exc}",
                )
            if clearance is not None:
                return ("table_clearance", clearance)
            return None

        try:
            outcome = monitor_action(
                spin_once=lambda: rclpy.spin_once(self, timeout_sec=0.02),
                result_future=result_future,
                guard=guard,
                arm_names=self.arm_names,
                read_arm_state=read_arm_state,
                read_feedback=read_feedback,
                watcher=watcher,
                extra_fault=extra_fault,
                deadline=deadline,
            )
            if outcome.fault is not None:
                fault = outcome.fault
                print(f"  SAFETY STOP ({fault.kind}): {fault.message}")
                self._cancel_active()
                if result_future.done():
                    print("  action result after safety stop: "
                          f"{result_future.result().result.error_code}")
                raise LiveGraspError(
                    f"{label} stopped by motion guard "
                    f"({fault.kind}): {fault.message}"
                )
            if outcome.timed_out:
                self._cancel_active()
                raise LiveGraspError(f"{label}: action timed out")
            if getattr(watcher, "anchor_fallback_used", False):
                print(
                    f"  NOTE: {label}: table stayed live; orange-cap anchor "
                    "was occluded/outlying and the watcher used the bounded "
                    "last-valid orange_cap fallback"
                )
            result = result_future.result()
            self._active_handle = None
            self._active_result_future = None
            error_code = int(result.result.error_code)
            print(f"  action result error_code={error_code}")
            print(f"  motion guard {guard.summary()}")
            if error_code != 0:
                accepted = False
                if error_code == -5:
                    final_q = [float(v) for v in points[-1]["q"]]
                    measured_arm = [
                        float(self.state.get(name, float("nan")))
                        for name in self.arm_names
                    ]
                    end_error = max(
                        abs(a - b) for a, b in zip(measured_arm, final_q)
                    )
                    arm_age = (
                        None
                        if self.arm_state_at is None
                        else time.monotonic() - self.arm_state_at
                    )
                    tolerance = float(
                        getattr(self.args, "checkpoint_tolerance", 0.05)
                    )
                    if is_acceptable_goal_tolerance_violation(
                        label, end_error, tolerance, arm_age
                    ):
                        print(
                            f"  WARNING: {label}: GOAL_TOLERANCE_VIOLATED (-5) "
                            f"but measured arm is {end_error * 1000:.1f} mrad "
                            f"from the planned endpoint (<= checkpoint "
                            f"tolerance {tolerance * 1000:.1f} mrad); letting "
                            "the approach loop re-check/replan"
                        )
                        accepted = True
                if not accepted:
                    raise LiveGraspError(
                        f"{label}: action failed with error_code={error_code}"
                    )
        finally:
            watcher.stop()
            if self._active_handle is not None:
                self._cancel_active()

        if not self._wait_until_settled():
            raise LiveGraspError(f"{label}: arm did not settle after the action")
        self._arm_health_guard.record_progress(time.monotonic())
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
        label = f"right hand {'close' if closing else 'open'}"
        with self.motion_session.action(ActionKind.HAND, label):
            return self._grip(closing)

    def _grip(self, closing: bool) -> str:
        action = "close" if closing else "open"
        label = f"right hand {action}"
        self.require_arm_health(label)
        if closing:
            self.check_right_hand_motor_health(f"before {action}")
        else:
            # Opening is also the release path after a fault; allow it with a
            # pre-existing faulted motor so the other fingers can free the
            # object.  Still wait for a fresh motor state where available.
            if hasattr(self, "_right_hand_motor_at"):
                self._wait_for_right_hand_motor_state()
        request = SetBool.Request()
        request.data = bool(closing)
        print(f"  right hand {action}: requesting {action} via {GRIP_SERVICE}")
        response = self._call(
            self.grip_client, request, self.args.hand_timeout,
            label,
            deadline=self._planning_deadline(),
        )
        print(f"  right hand {action}: success={response.success} "
              f"message={response.message!r}")
        if not response.success:
            raise LiveGraspError(
                f"right hand {action} failed: {response.message!r}"
            )
        self._spin_for(0.2)
        self.wait_for_fresh_state(5.0)
        if closing:
            # Catch a motor protection trip that happened during the close but
            # after the last hand-bridge tick, or a bridge that missed it.
            self.check_right_hand_motor_health(f"after {action}")
        self._arm_health_guard.record_progress(time.monotonic())
        return str(response.message)

    def hold_grasp(self, hold_s: float) -> None:
        """Hold the closed grasp while monitoring hand motors and arm health.

        I-58: the 2026-12-21 close reported ``grasped`` with all motors healthy,
        then ``thumb_2`` tripped its protection ~0.45 s into the 5 s hold.
        ``EXECUTE_OK`` had already been printed because the hold lived in the
        session controller with no hand-state monitoring.  The hold now runs
        here, inside the live runner, so a fault during the hold fails the run
        and goes through the normal release + retrace recovery.
        """
        hold_s = float(hold_s)
        if hold_s <= 0.0:
            return
        print(
            f"  holding the grasp for {hold_s:.1f}s; monitoring "
            "right-hand motors ..."
        )
        deadline = time.monotonic() + hold_s
        next_check = 0.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.require_arm_health("grasp hold")
            now = time.monotonic()
            if now < next_check:
                continue
            next_check = now + 0.1
            at = getattr(self, "_right_hand_motor_at", None)
            if at is None or now - at > 1.5:
                age = "missing" if at is None else f"{now - at:.2f}s stale"
                raise LiveGraspError(
                    f"right hand motor state {age} during grasp hold; "
                    "refusing to call the grasp held"
                )
            faults = self._right_hand_motor_fault_list()
            if faults:
                raise LiveGraspError(
                    "right hand motor fault during grasp hold: "
                    f"{format_motor_faults(faults)}; the grasp was not held"
                )
        self.check_right_hand_motor_health("after grasp hold")
        print(
            f"  grasp hold complete ({hold_s:.1f}s); right hand motors healthy"
        )

    # -------------------------------------------------------------- program

    def startup(self, plan: Mapping) -> None:
        self.motion_session.attach_requested()
        self.require_arm_sdk_owner()
        self.wait_for_services()
        self._wait_for_full_state()
        self._wait_for_arm_health()
        self.require_arm_health("startup")
        print(f"  arm health (startup): {self._arm_health_summary()}")
        self.wait_for_fresh_state(5.0)
        self.check_right_hand_motor_health("startup")
        self.check_closed_hand()
        self.check_waist("startup")
        hint = live_scene_hint(plan["scene"])
        self.refresh_scene(plan, hint, "startup")
        self.ensure_state_valid("startup")
        self.motion_session.attach_verified()
        self.motion_session.begin_execution()

    def startup_resume_descent(self, plan: Mapping) -> None:
        """Attach to an already-open high pre-grasp and validate it.

        This is deliberately narrower than normal startup: it never closes or
        opens the hand and never runs the approach.  It is only allowed when
        the arm is at the plan's q_pre and the right hand is open, so a failed
        descent can be retried without redoing the high staging.
        """
        self.motion_session.attach_requested()
        self.require_arm_sdk_owner()
        self.wait_for_services()
        self._wait_for_full_state()
        self._wait_for_arm_health()
        self.require_arm_health("resume descent startup")
        print(f"  arm health (resume descent): {self._arm_health_summary()}")
        self.wait_for_fresh_state(5.0)
        self.check_right_hand_motor_health("resume descent startup")
        self.check_open_hand()
        self.check_waist("resume descent")
        hint = live_scene_hint(plan["scene"])
        self.refresh_scene(plan, hint, "resume descent startup")
        self.ensure_state_valid("resume descent startup")
        current = self._arm_vector()
        pre_error = lp.max_abs_difference(current, self.recipe["q_pre"])
        print(f"  arm deviation from q_pre (resume descent): "
              f"{pre_error * 1000:.1f} mrad")
        limit = max(0.10, 2.0 * float(self.args.checkpoint_tolerance))
        if pre_error > limit:
            raise LiveGraspError(
                "arm is not at the high pre-grasp for --resume-descent "
                f"({pre_error:.3f} rad from q_pre, limit {limit:.3f}); "
                "refusing to skip the approach"
            )
        self.motion_session.attach_verified()
        self.motion_session.begin_execution()

    def _plan_approach_segment(
        self,
        plan: Mapping,
        checkpoints: Sequence[Sequence[float]],
        index: int,
        label: str,
    ) -> Dict:
        """Pick an approach target and planning guard that are actually valid.

        The saved segment endpoints are staging hints, not hard task goals.  A
        small waist drift can move one of them (typically the low checkpoint
        at ~200 mm table clearance) into the nominal raised-table guard even
        though the final pre-grasp and the later checkpoints are fine.  Try
        the current checkpoint and then ``q_pre`` under the plan's nominal
        guard, then under the fallback ladder down to the hard 150 mm floor.
        Never execute or plan a target that MoveIt reports in collision.
        """
        guard = plan.get("approach_table_guard")
        if not isinstance(guard, Mapping) or not guard.get("enabled"):
            raise LiveGraspError(
                f"plan has no enabled approach_table_guard for live planning "
                f"({label})"
            )
        nominal = float(guard["top_margin_m"])
        floor = float(self.args.approach_guard_floor)
        candidates = approach_guard_candidates(
            nominal, self.args.approach_guard_fallback, floor
        )
        last = len(checkpoints) - 1
        targets = [(index, checkpoints[index])]
        if index != last:
            # Directly planning to q_pre is the preferred escape from a
            # brittle fixed checkpoint.  The lower guard ladder is only tried
            # if both the current checkpoint and q_pre fail under this one.
            targets.append((last, checkpoints[last]))
        if not candidates:
            raise LiveGraspError(f"{label}: no approach guard candidates")
        errors: list[str] = []
        for margin in candidates:
            self.require_arm_health(label)
            self._apply_scene(
                self._live_scene,
                self._guard_for_margin(plan, margin, guard=guard),
                f"{label} approach guard {margin * 1000:.0f}mm",
            )
            current = self._query_state_validity(
                f"{label} current state under {margin * 1000:.0f}mm approach guard"
            )
            if not current.valid:
                contacts = [
                    f"{c.contact_body_1} x {c.contact_body_2} "
                    f"({c.depth * 1000:.1f} mm)"
                    for c in current.contacts
                ]
                message = (
                    f"current state invalid under {margin * 1000:.0f} mm "
                    f"guard: {contacts[:2] or 'no contact details'}"
                )
                print(f"  approach guard {margin * 1000:.1f} mm skipped: {message}")
                errors.append(message)
                continue
            if margin < nominal:
                print(
                    f"  approach planning guard ({label}): "
                    f"{margin * 1000:.1f} mm (fallback below nominal "
                    f"{nominal * 1000:.1f} mm; hard floor {floor * 1000:.1f} mm)"
                )
            else:
                print(
                    f"  approach planning guard ({label}): "
                    f"{margin * 1000:.1f} mm (nominal)"
                )
            for target_index, target in targets:
                self.require_arm_health(label)
                target_label = (
                    "q_pre" if target_index == last
                    else f"approach checkpoint {target_index + 1}/{len(checkpoints)}"
                )
                if target_index == index:
                    target_label = label
                self.wait_for_fresh_state(5.0)
                valid, contacts = self._target_state_valid(
                    target,
                    f"{target_label} under {margin * 1000:.0f}mm approach guard",
                )
                if not valid:
                    message = (
                        f"{target_label} target invalid under "
                        f"{margin * 1000:.0f} mm guard: "
                        f"{contacts[:2] or 'no contact details'}"
                    )
                    print(f"  skipping {message}")
                    errors.append(message)
                    continue
                try:
                    points = self._plan_joint(
                        target,
                        f"{target_label} under {margin * 1000:.0f}mm guard",
                        attempts=self.args.approach_attempts,
                        plan_time=self.args.approach_plan_time,
                    )
                except LiveGraspError as exc:
                    # A non-rest hold timeout or a health fault must abort,
                    # not be retried against another guard/target.
                    self.require_arm_health(label)
                    message = (
                        f"{target_label} plan failed under "
                        f"{margin * 1000:.0f} mm guard: {exc}"
                    )
                    print(f"  {message}")
                    errors.append(message)
                    continue
                pieces = self._split_pieces(points, target_label)
                self._last_planning_guard_m = margin
                return {
                    "target_index": target_index,
                    "target_label": target_label,
                    "guard_margin": margin,
                    "points": points,
                    "pieces": pieces,
                    "piece": pieces[0],
                }
        raise LiveGraspError(
            f"{label}: no approach target could be planned under the "
            f"{floor * 1000:.0f} mm guard floor; last errors: "
            + "; ".join(errors[-4:])
        )

    def approach(self, plan: Mapping, hint) -> int:
        segments_run = 0
        started = time.monotonic()
        checkpoints = [list(q) for q in self.recipe["approach_checkpoints"]]
        n = len(checkpoints)
        index = 0
        attempts = 0
        while index < n:
            target = checkpoints[index]
            label = (
                "q_pre" if index == n - 1
                else f"approach checkpoint {index + 1}/{n}"
            )
            self.wait_for_fresh_state(5.0)
            self.require_arm_health(label)
            self.check_waist(label)
            current = self._arm_vector()
            distance = lp.max_abs_difference(current, target)
            if distance <= self.args.checkpoint_tolerance:
                print(f"  reached {label} (remaining {distance * 1000:.1f} mrad)")
                index += 1
                attempts = 0
                continue
            if attempts >= self.args.max_replans:
                raise LiveGraspError(
                    f"{label}: not reached after {attempts} replans "
                    f"({distance:.3f} rad remaining)"
                )
            attempts += 1
            self.refresh_scene(plan, hint, f"{label} pre-plan")
            self.ensure_state_valid(label)
            selected = self._plan_approach_segment(
                plan, checkpoints, index, label
            )
            if selected["target_index"] != index:
                attempts = 0
            index = selected["target_index"]
            target_label = selected["target_label"]
            pieces = selected["pieces"]
            guard_margin = float(selected["guard_margin"])
            executed = 0
            for piece_index, piece in enumerate(pieces):
                duration = float(piece.get("duration_s", 0.0))
                excursion = float(
                    (piece.get("validation") or {}).get(
                        "max_excursion_rad", 0.0
                    )
                )
                if piece_index > 0:
                    if getattr(
                        self.args, "replan_every_approach_piece", False
                    ):
                        print(
                            f"  {target_label}: replan-every-approach-piece "
                            "is set; stopping after the first piece"
                        )
                        break
                    if not self._reuse_approach_piece_ok(
                        plan, hint, guard_margin, target_label,
                        piece, piece_index, len(pieces),
                    ):
                        # Fall back to the outer loop, which refreshes the
                        # scene and plans again from the measured state.
                        break
                    print(
                        f"  reusing {target_label} piece "
                        f"{piece_index + 1}/{len(pieces)} from the same plan "
                        f"({len(piece['points'])} points, "
                        f"{duration:.2f}s, "
                        f"{excursion:.3f} rad); "
                        "scene/guard/start checks passed"
                    )
                else:
                    print(
                        f"  planned {target_label} at "
                        f"{guard_margin * 1000:.1f} mm guard: "
                        f"{len(selected['points'])} points -> "
                        f"{len(pieces)} piece(s); executing first "
                        f"({len(piece['points'])} points, "
                        f"{duration:.2f}s, "
                        f"{excursion:.3f} rad)"
                    )
                self.execute_segment(
                    piece["points"], target_label, plan, hint
                )
                executed += 1
                segments_run += 1
                if segments_run > self.args.max_total_segments:
                    raise LiveGraspError(
                        f"exceeded {self.args.max_total_segments} total "
                        "segments; stopping instead of retrying indefinitely"
                    )
            if executed == 0:
                raise LiveGraspError(
                    f"{target_label}: no approach piece could be executed"
                )
        try:
            health = self._arm_health_summary()
        except Exception:  # noqa: BLE001 - tests without a health guard
            health = "arm health unavailable"
        print(f"  approach complete: {segments_run} arm segment(s), "
              f"{time.monotonic() - started:.1f}s wall; {health}")
        return segments_run

    def _reuse_approach_piece_ok(
        self,
        plan: Mapping,
        hint,
        guard_margin: float,
        label: str,
        piece: Mapping,
        piece_index: int,
        total: int,
    ) -> bool:
        """Revalidate the live state before reusing the next planned piece.

        I-28: replanning every <=0.45 rad piece (about 4-5 s of holding per
        OMPL call) heated right shoulder pitch to 55-60 C before the hand was
        even opened.  Reusing the remaining pieces of one already-validated
        plan removes most of those holds.  This is not a blind replay: before
        each reused piece we refresh the live RGB-D scene, re-apply the
        selected approach guard, re-check the current state validity, and
        require the measured arm to be within the normal start tolerance of
        the piece's planned start.  On any mismatch the caller replans from
        the measured pose; health and live-scene failures still abort.
        """
        self.wait_for_fresh_state(5.0)
        self.require_arm_health(label)
        self.check_waist(label)
        self.refresh_scene(
            plan, hint, f"{label} piece {piece_index + 1}/{total} pre-plan"
        )
        guard_margin = float(guard_margin)
        self._apply_scene(
            self._live_scene,
            self._guard_for_margin(
                plan, guard_margin, guard=plan.get("approach_table_guard")
            ),
            f"{label} piece {piece_index + 1}/{total} guard "
            f"{guard_margin * 1000:.0f}mm",
        )
        validity = self._query_state_validity(
            f"{label} piece {piece_index + 1}/{total} reused-plan state"
        )
        if not validity.valid:
            contacts = [
                f"{c.contact_body_1} x {c.contact_body_2} "
                f"({c.depth * 1000:.1f} mm)"
                for c in getattr(validity, "contacts", [])
            ]
            print(
                f"  replanning {label}: current state invalid under reused "
                f"{guard_margin * 1000:.0f} mm guard: "
                f"{contacts[:2] or 'no contact details'}"
            )
            return False
        current = self._arm_vector()
        planned_start = [float(v) for v in piece["points"][0]["q"]]
        deviation = lp.max_abs_difference(current, planned_start)
        limit = max(0.0, float(self.args.start_tolerance) - 1e-4)
        if deviation > limit:
            print(
                f"  replanning {label}: piece {piece_index + 1}/{total} "
                f"start deviates {deviation * 1000:.1f} mrad from measured "
                f"(start tolerance {limit * 1000:.1f} mrad)"
            )
            return False
        return True

    def _descend_to(
        self,
        plan: Mapping,
        hint,
        *,
        label: str,
        x_offset: float = 0.0,
        y_offset: float = 0.0,
        z_offset: float = 0.0,
        goal_q=None,
        segments_run: int = 0,
    ) -> int:
        """Drive one open-hand Cartesian target, keeping all descent gates.

        ``goal_q`` is the final joint goal (``self.recipe["q_g"]``) for the
        normal descent; it is ``None`` for the retracted intermediate target
        of a retract-then-forward descent or the low side waypoint of a
        side approach, where completion means "the full Cartesian path
        reached the target".
        """
        local_replans = 0
        correction_enabled = bool(
            getattr(self.args, "live_target_correction", False)
        )
        while True:
            self.wait_for_fresh_state(5.0)
            self.require_arm_health(label)
            self.check_waist(label)
            current = self._arm_vector()
            distance = None
            if goal_q is not None:
                distance = lp.max_abs_difference(current, goal_q)
                if (
                    distance <= self.args.checkpoint_tolerance
                    and not correction_enabled
                ):
                    print(
                        "  reached grasp pose (remaining "
                        f"{distance * 1000:.1f} mrad)"
                    )
                    break
            if local_replans >= self.args.max_replans:
                if distance is not None:
                    raise LiveGraspError(
                        f"grasp pose not reached after {local_replans} replans "
                        f"({distance:.3f} rad remaining)"
                    )
                raise LiveGraspError(
                    f"{label} target not reached after {local_replans} replans"
                )
            self.refresh_scene(plan, hint, f"{label} pre-plan")
            self._enforce_descent_scene_gate(plan)
            self.ensure_state_valid(label)
            # The descent ends close to the table.  Use the configured
            # fallback margin for planning here even if the high pre-grasp
            # start is still inside the plan's larger nominal guard; the
            # target q_g may legitimately be below that nominal guard (the
            # measured live table edge was 0.65 mm into the 20 mm boundary in
            # the 2026-12-17 high-staging run).  The live safety floor and
            # continuous table-clearance guard are unchanged.
            self.prepare_planning_guard(
                label,
                preferred_margin=self.args.plan_table_fallback_margin,
            )
            self.wait_for_fresh_state(5.0)
            target_position, target_orientation, correction = (
                self._descent_target(label)
            )
            if x_offset:
                target_position = [
                    float(target_position[0]) + float(x_offset),
                    float(target_position[1]),
                    float(target_position[2]),
                ]
            if y_offset or z_offset:
                target_position = [
                    float(target_position[0]),
                    float(target_position[1]) + float(y_offset),
                    float(target_position[2]) + float(z_offset),
                ]
            try:
                payload = self._descent_diagnostic_payload()
                payload["descent_target"] = {
                    "plan_position": [
                        float(v) for v in self.recipe["grasp_position"]
                    ],
                    "position": target_position,
                    "orientation": target_orientation,
                    "correction": correction,
                    "x_offset_m": float(x_offset),
                    "y_offset_m": float(y_offset),
                    "z_offset_m": float(z_offset),
                    "phase": label,
                }
                print(
                    "  pre-descent arm q: "
                    + "[" + ", ".join(f"{v:+.4f}" for v in payload["arm_q"]) + "]"
                )
                self._write_diagnostics("predescent", payload)
            except Exception as exc:  # noqa: BLE001 - diagnostics only
                print(f"WARNING: pre-descent diagnostics failed: {exc}")
            points = self._plan_cartesian(
                label, (target_position, target_orientation)
            )
            pieces = self._split_pieces(points, label)
            piece = pieces[0]
            print(f"  planned {label}: {len(points)} Cartesian points -> "
                  f"{len(pieces)} piece(s); executing first "
                  f"({len(piece['points'])} points, {piece['duration_s']:.2f}s, "
                  f"{piece['validation']['max_excursion_rad']:.3f} rad)")
            self.execute_segment(piece["points"], label, plan, hint)
            local_replans += 1
            segments_run += 1
            if len(pieces) == 1:
                # This single piece was a complete live Cartesian path from
                # the measured pose to the target hand pose.  A 7-DoF arm can
                # reach that pose in more than one elbow/wrist configuration;
                # finishing on this complete pose path is what matters, not
                # matching the old IK nullspace in q_g.
                self.wait_for_fresh_state(5.0)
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

    def descend(self, plan: Mapping, hint) -> int:
        # I-47: each run freezes its own first measurement; never inherit one
        # from an earlier call/process.
        self._frozen_descent_correction = None
        retract_x = float(
            self.recipe.get("descent_retract_x_m", 0.0) or 0.0
        )
        side_approach = bool(self.recipe.get("side_approach", False))
        side_right = float(
            self.recipe.get("side_approach_right_m", 0.0) or 0.0
        )
        side_low_up = float(
            self.recipe.get("side_approach_low_up_m", 0.0) or 0.0
        )
        segments_run = 0
        if side_approach:
            # I-52: low side approach.  The closed hand ends at the right-side
            # pre-grasp; after opening, lower at the right side to the side-low
            # waypoint (about 5 cm above the table), then move laterally in to
            # the grasp target and close there.
            print(
                "  low side approach descent: lower at the right side "
                f"({side_right * 1000:.0f} mm right, "
                f"{side_low_up * 1000:.0f} mm above the grasp target), "
                "then move laterally in to the grasp target"
            )
            segments_run = self._descend_to(
                plan,
                hint,
                label="descent_side",
                y_offset=-side_right,
                z_offset=side_low_up,
                goal_q=None,
                segments_run=segments_run,
            )
        elif retract_x > 0.0:
            # I-48: the 2026-12-19 real run showed that keeping the final close
            # point retracted lets the hand push the bottle and close behind
            # it.  Keep the open hand retracted while it descends past the cap,
            # then move forward to the normal (un-retracted) grasp target.
            print(
                "  retract-then-forward descent: vertical descent at x-"
                f"{retract_x * 1000:.0f} mm, then "
                f"{retract_x * 1000:.0f} mm forward to the grasp target"
            )
            segments_run = self._descend_to(
                plan,
                hint,
                label="descent_retract",
                x_offset=-retract_x,
                goal_q=None,
                segments_run=segments_run,
            )
        segments_run = self._descend_to(
            plan,
            hint,
            label="descent",
            x_offset=0.0,
            goal_q=self.recipe["q_g"],
            segments_run=segments_run,
        )
        return segments_run

    def shutdown_active_goal(self) -> None:
        if self._active_handle is not None:
            self._cancel_active()


def run_live_grasp(
    node: LiveGraspNode,
    plan: Mapping,
    hint,
    resume_descent: bool = False,
    hold_s: float = 0.0,
) -> None:
    if resume_descent:
        node.startup_resume_descent(plan)
        segments = node.descend(plan, hint)
    else:
        segments = node.approach(plan, hint)
        node.ensure_state_valid("pre-grasp, hand closed")
        node.grip(False)  # open
        settle_s = float(getattr(node.args, "open_settle_s", 0.5))
        if settle_s > 0.0:
            print(
                f"  waiting {settle_s:.2f}s after opening the right hand for "
                "the camera view to settle (no gate relaxed)"
            )
            time.sleep(settle_s)
        node.wait_for_fresh_state(5.0)
        node.ensure_state_valid("pre-grasp, hand open")
        segments += node.descend(plan, hint)
    message = node.grip(True)  # close
    if "grasped" not in message.lower():
        raise LiveGraspError(
            "right hand completed its close without reporting a grasp "
            f"(message={message!r}); no object was caught"
        )
    if hold_s > 0.0:
        node.hold_grasp(hold_s)
    print(f"grasp sequence complete ({segments} replanned arm segments); "
          f"hand message: {message!r}")
    print("arm_sdk is still engaged; verify the grasp visually, then stop the "
          "stack deliberately (it also has the configured auto-release).")


def direct_approach_recipe(recipe: Mapping) -> Dict:
    """Return a recipe copy whose only approach checkpoint is ``q_pre``.

    A saved segment endpoint can sit at the edge of the raised approach table
    guard.  A small live waist drift can then make that fixed joint target
    collide with the guard even though the final pre-grasp pose is valid.  The
    direct-plan option skips those fixed intermediates; MoveIt still plans the
    whole closed-hand approach under the guard ladder, and the live runner
    still splits and validates every piece before execution.
    """
    patched = dict(recipe)
    patched["approach_checkpoints"] = [list(recipe["q_pre"])]
    return patched


def forward_stage_recipe(recipe: Mapping) -> Dict:
    """Return a recipe copy using the forward staging poses as checkpoints.

    The prepared plan's four approach legs are rest -> wind-up -> forward
    lift -> rise above table -> q_pre.  Using only those leg endpoints as fixed
    checkpoints removes the many per-<=0.45 rad planning holds while the live
    runner still plans each leg from the measured pose, splits every plan into
    the same bounded pieces, and re-checks the scene/guard/start before every
    piece.
    """
    stages = [list(q) for q in recipe.get("forward_stage_checkpoints") or []]
    labels = [str(label) for label in recipe.get("forward_stage_labels") or []]
    if not stages:
        raise LiveGraspError(
            "plan has no forward stage poses; use a plan prepared with "
            "--forward-approach or keep the saved checkpoints"
        )
    q_pre = list(recipe["q_pre"])
    checkpoints: List[List[float]] = []
    checkpoint_labels: List[str] = []
    for index, q in enumerate(stages):
        if lp.max_abs_difference(q, q_pre) <= 1e-3:
            continue
        if checkpoints and lp.max_abs_difference(checkpoints[-1], q) <= 1e-3:
            continue
        checkpoints.append(q)
        checkpoint_labels.append(
            labels[index] if index < len(labels) else f"forward stage {index + 1}"
        )
    checkpoints.append(q_pre)
    checkpoint_labels.append("q_pre")
    patched = dict(recipe)
    patched["approach_checkpoints"] = checkpoints
    patched["approach_checkpoint_labels"] = checkpoint_labels
    return patched


def _print_session_summary(session: MotionSession) -> None:
    snapshot = session.snapshot()
    print(
        f"motion session: phase={snapshot['phase']} "
        f"attached={snapshot['attached']} "
        f"actions={len(snapshot['actions'])}"
    )
    for action in snapshot["actions"]:
        detail = f" ({action['detail']})" if action.get("detail") else ""
        print(
            f"  [{action['sequence']}] {action['kind']} {action['label']}: "
            f"{action['state']}{detail}"
        )


def _write_session_report(path: Path, session: MotionSession) -> None:
    document = annotate_artifact(
        session.snapshot(),
        kind="motion_session",
        producer="g1_moveit.live_grasp",
    )
    write_json_atomic(path, document)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.direct_approach and args.forward_stage_checkpoints:
        print(
            "--direct-approach and --forward-stage-checkpoints are mutually "
            "exclusive",
            file=sys.stderr,
        )
        return 2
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
    if args.approach_guard_floor < MIN_APPROACH_GUARD_MARGIN_M - 1e-9:
        print(
            "approach guard floor must be at least "
            f"{MIN_APPROACH_GUARD_MARGIN_M * 1000:.1f} mm",
            file=sys.stderr,
        )
        return 2
    if args.approach_guard_fallback < args.approach_guard_floor - 1e-9:
        print(
            "approach guard fallback cannot be below the approach guard floor",
            file=sys.stderr,
        )
        return 2
    if args.approach_attempts <= 0 or args.approach_plan_time <= 0.0:
        print(
            "approach planning attempts and time must be positive",
            file=sys.stderr,
        )
        return 2
    try:
        arm_thresholds = validate_thresholds(
            **_temperature_threshold_kwargs(args),
            hold_timeout_s=args.arm_hold_timeout,
            absolute_timeout_s=args.arm_absolute_timeout,
            lowstate_timeout_s=args.lowstate_timeout,
        )
    except ArmHealthError as exc:
        print(f"invalid arm health thresholds: {exc}", file=sys.stderr)
        return 2
    if args.table_clearance_margin < MIN_TABLE_CLEARANCE_MARGIN_M - 1e-9:
        print(
            "continuous arm/table clearance margin must be at least "
            f"{MIN_TABLE_CLEARANCE_MARGIN_M * 1000:.1f} mm",
            file=sys.stderr,
        )
        return 2
    if (
        not math.isfinite(float(args.open_settle_s))
        or float(args.open_settle_s) < 0.0
        or float(args.open_settle_s) > 3.0
    ):
        print("--open-settle-s must be in [0, 3] s", file=sys.stderr)
        return 2
    if (
        not math.isfinite(float(args.post_grasp_hold_s))
        or float(args.post_grasp_hold_s) < 0.0
        or float(args.post_grasp_hold_s) > 30.0
    ):
        print("--post-grasp-hold-s must be in [0, 30] s", file=sys.stderr)
        return 2
    if not 0 <= int(args.live_scene_anchor_retries) <= 5:
        print(
            "--live-scene-anchor-retries must be in [0, 5]",
            file=sys.stderr,
        )
        return 2
    if (
        not math.isfinite(float(args.live_scene_anchor_retry_delay_s))
        or float(args.live_scene_anchor_retry_delay_s) < 0.0
        or float(args.live_scene_anchor_retry_delay_s) > 2.0
    ):
        print(
            "--live-scene-anchor-retry-delay-s must be in [0, 2] s",
            file=sys.stderr,
        )
        return 2
    if (
        not math.isfinite(float(args.live_scene_anchor_grace_s))
        or float(args.live_scene_anchor_grace_s) < 0.0
        or float(args.live_scene_anchor_grace_s) > 30.0
    ):
        print(
            "--live-scene-anchor-grace-s must be in [0, 30] s",
            file=sys.stderr,
        )
        return 2
    if args.live_table_angle_tol_deg is not None:
        if (
            not math.isfinite(float(args.live_table_angle_tol_deg))
            or float(args.live_table_angle_tol_deg) <= 0.0
            or float(args.live_table_angle_tol_deg)
            > MAX_LIVE_TABLE_ANGLE_TOL_DEG + 1e-9
        ):
            print(
                "live table-angle tolerance override must be in "
                f"(0, {MAX_LIVE_TABLE_ANGLE_TOL_DEG:g}] deg",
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
    if args.direct_approach:
        recipe = direct_approach_recipe(recipe)
    elif args.forward_stage_checkpoints:
        try:
            recipe = forward_stage_recipe(recipe)
        except LiveGraspError as exc:
            print(str(exc), file=sys.stderr)
            return 2

    print(f"plan: {args.plan}")
    print(f"scene gate: scene_age={report['scene_age_s']:.1f}s, "
          f"plan_age={report['plan_age_s']:.1f}s, "
          f"table_margin={report['table_margin_m'] * 1000:.0f}mm")
    print(f"live table safety floor: {args.live_table_margin * 1000:.1f}mm; "
          f"planning guard fallback: "
          f"{args.plan_table_fallback_margin * 1000:.1f}mm")
    print(f"continuous arm/table clearance guard: "
          f"{args.table_clearance_margin * 1000:.1f}mm above the measured table")
    if args.live_table_angle_tol_deg is None:
        print("live table-angle tolerance: safety profile default (2.0 deg)")
    else:
        print(
            "WARNING: live table-angle tolerance override for this run: "
            f"{args.live_table_angle_tol_deg:.2f} deg (default 2.0 deg; "
            f"cap {MAX_LIVE_TABLE_ANGLE_TOL_DEG:.1f} deg); table offset, "
            "bottle centre and clearance gates unchanged"
        )
    print(f"approach table guard fallback: "
          f"{args.approach_guard_fallback * 1000:.1f}mm; hard floor: "
          f"{args.approach_guard_floor * 1000:.0f}mm; "
          f"{args.approach_attempts} attempts / "
          f"{args.approach_plan_time:.1f}s per re-plan")
    print(f"arm health watch: {_temperature_limit_text(arm_thresholds)}; "
          f"non-rest no-progress {args.arm_hold_timeout:.0f} s, "
          f"absolute {args.arm_absolute_timeout:.0f} s; "
          f"/lowstate stale {args.lowstate_timeout:.1f} s")
    print(
        f"post-open settle: {args.open_settle_s:.2f}s; orange-cap anchor "
        f"retries: {args.live_scene_anchor_retries} x "
        f"{args.live_scene_anchor_retry_delay_s:.2f}s; bounded anchor grace: "
        f"{args.live_scene_anchor_grace_s:.2f}s "
        "(anchor-only; table/bottle gates unchanged)"
    )
    _print_recipe(plan, recipe)
    if args.direct_approach:
        print("direct approach mode: saved intermediate checkpoints skipped; "
              "target is q_pre only (all guards unchanged)")
    elif args.forward_stage_checkpoints:
        print(
            "forward-stage checkpoint mode: "
            f"{len(recipe['approach_checkpoints'])} checkpoint(s) = forward "
            "staging poses + q_pre; saved per-segment checkpoints skipped; "
            "all guards and per-piece limits unchanged"
        )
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
        hint = live_scene_hint(plan["scene"])
        if args.resume_descent:
            run_live_grasp(
                node, plan, hint, resume_descent=True,
                hold_s=args.post_grasp_hold_s,
            )
        else:
            node.startup(plan)
            run_live_grasp(
                node, plan, hint, hold_s=args.post_grasp_hold_s
            )
        node.motion_session.succeed()
        return 0
    except Exception as exc:  # always cancel the active goal, then report
        if node is not None:
            node.motion_session.fail(f"{type(exc).__name__}: {exc}")
        print(f"LIVE GRASP FAILED: {type(exc).__name__}: {exc}", file=sys.stderr)
        print(
            "HINT: this runner does not stop the arm stack.  The caller "
            "(g1_grasp_session.sh execute) runs failure recovery automatically; "
            "if you invoked run_live_grasp directly, run "
            "./scripts/recover_after_failure.sh while the stack is still "
            "engaged (return to handover rest, or stop+power off if the arm "
            "is unhealthy).",
            file=sys.stderr,
        )
        return 1
    finally:
        if node is not None:
            node.shutdown_active_goal()
            _print_session_summary(node.motion_session)
            if args.session_report is not None:
                try:
                    _write_session_report(
                        args.session_report, node.motion_session
                    )
                except Exception as exc:  # audit must not hide the real failure
                    print(
                        f"WARNING: could not write session report: {exc}",
                        file=sys.stderr,
                    )
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
