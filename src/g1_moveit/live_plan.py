"""Pure recipe/segment helpers for the live, per-segment grasp runner.

The real-stack runner does not replay one long trajectory.  It keeps the
``/arm_sdk`` session alive, plans every next arm segment from the measured
pose, and uses the saved plan's segment endpoints as fixed checkpoints so the
live replans cannot wander around the task.

This module contains only plain data logic: no ROS imports, no robot access.
That keeps the checkpoint extraction and the per-segment excursion checks
testable without a MoveIt stack.
"""

from __future__ import annotations

import copy
import math
from typing import Dict, List, Mapping, Sequence

import numpy as np

from g1_core.robot_model import (
    FINGER_NAMES,
    LEFT_HAND_JOINTS,
    RIGHT_ARM_JOINTS as RIGHT_ARM_INDICES,
    RIGHT_HAND_JOINTS,
    URDF_JOINT_NAMES,
)

from .hand_bridge import CLOSED

APPROACH_STAGE = "approach_closed"
DESCENT_STAGE = "descend_open"

RIGHT_ARM_JOINTS = tuple(URDF_JOINT_NAMES[i] for i in RIGHT_ARM_INDICES)


class RecipeError(ValueError):
    """The saved plan is not one this runner can execute safely."""


def _vector(value, length: int, label: str) -> List[float]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise RecipeError(f"{label} is not a vector")
    if len(value) != length:
        raise RecipeError(f"{label} has {len(value)} entries, expected {length}")
    out = [float(v) for v in value]
    if not all(math.isfinite(v) for v in out):
        raise RecipeError(f"{label} contains a non-finite value")
    return out


def max_abs_difference(a: Sequence[float], b: Sequence[float]) -> float:
    if len(a) != len(b):
        raise ValueError("joint vectors have different lengths")
    return max((abs(float(x) - float(y)) for x, y in zip(a, b)), default=0.0)


def validate_points(points: Sequence[Mapping], joint_names: Sequence[str]) -> None:
    if len(points) < 2:
        raise RecipeError("a segment needs at least two points")
    previous = None
    for index, point in enumerate(points):
        t = float(point["t"])
        q = _vector(point["q"], len(joint_names), f"point {index} q")
        if not math.isfinite(t):
            raise RecipeError(f"point {index} has a non-finite timestamp")
        if previous is not None and t <= previous:
            raise RecipeError(f"point {index} timestamp is not increasing")
        previous = t


def motion_stats(points: Sequence[Mapping], joint_names: Sequence[str]) -> Dict:
    """Max excursion from the first point and peak implied joint velocity."""
    times = np.asarray([p["t"] for p in points], float)
    qs = np.asarray([p["q"] for p in points], float)
    deltas = np.abs(qs - qs[0])
    peak_index = np.unravel_index(int(deltas.argmax()), deltas.shape)
    velocity = 0.0
    velocity_joint = joint_names[0]
    quickest_index = 0
    for k in range(1, len(points)):
        dt = float(times[k] - times[k - 1])
        if dt <= 1e-12:
            continue
        for j, name in enumerate(joint_names):
            value = abs(float(qs[k, j] - qs[k - 1, j])) / dt
            if value > velocity:
                velocity, quickest_index, velocity_joint = value, k, name
    return {
        "max_excursion_rad": float(deltas.max()),
        "max_excursion_joint": joint_names[int(peak_index[1])],
        "max_excursion_point": int(peak_index[0]),
        "peak_velocity_rad_s": float(velocity),
        "peak_velocity_joint": velocity_joint,
        "peak_velocity_point": int(quickest_index),
    }


def split_stage(
    name: str,
    points: Sequence[Mapping],
    joint_names: Sequence[str],
    *,
    max_excursion: float,
    max_duration: float,
) -> List[Dict]:
    """Split a trajectory into contiguous pieces with local limits.

    A piece includes both boundary points.  The excursion is checked against
    every waypoint of the piece, not just its endpoint, so an out-and-back
    motion cannot hide inside a limit.  Piece times are rebased to zero.
    """
    validate_points(points, joint_names)
    if max_excursion <= 0.0 or max_duration <= 0.0:
        raise ValueError("segment limits must be > 0")
    times = np.asarray([p["t"] for p in points], float)
    qs = np.asarray([p["q"] for p in points], float)
    pieces: List[Dict] = []
    start = 0
    n = len(points)
    while start < n - 1:
        end = start + 1
        while end < n:
            # Keep the splitter at least as strict as the executor admission
            # checks (validate_arm_segment uses plain ``>``).  The old +1e-9
            # slack let a piece whose excursion was 0.4500000004 rad through
            # here and then fail validate_arm_segment's 0.450 rad limit on the
            # robot (2026-12-18, approach checkpoint 2/6).
            if times[end] - times[start] > max_duration:
                break
            if np.max(np.abs(qs[start:end + 1] - qs[start])) > max_excursion:
                break
            end += 1
        stop = end - 1
        if stop <= start:
            step = float(np.max(np.abs(qs[start + 1] - qs[start])))
            raise RecipeError(
                f"{name}: one waypoint step moves {step:.3f} rad, over the "
                f"{max_excursion:.3f} rad segment limit"
            )
        piece_points = [
            {"t": float(times[k] - times[start]), "q": [float(v) for v in qs[k]]}
            for k in range(start, stop + 1)
        ]
        pieces.append({
            "name": f"{name}_{len(pieces) + 1}",
            "duration_s": float(piece_points[-1]["t"]),
            "start_q": piece_points[0]["q"],
            "end_q": piece_points[-1]["q"],
            "points": piece_points,
            "validation": motion_stats(piece_points, joint_names),
        })
        if stop == n - 1:
            break
        start = stop
    return pieces


def _stage(plan: Mapping, name: str) -> Mapping:
    stages = plan.get("stages")
    if not isinstance(stages, Sequence) or isinstance(stages, (str, bytes)):
        raise RecipeError("plan has no stage list")
    finds = [stage for stage in stages if stage.get("name") == name]
    if len(finds) != 1:
        raise RecipeError(f"plan must contain exactly one stage named {name!r}")
    return finds[0]


def _segment_checkpoints(stage: Mapping, label: str) -> List[List[float]]:
    segments = stage.get("segments")
    if not isinstance(segments, Sequence) or isinstance(segments, (str, bytes)) or not segments:
        raise RecipeError(f"{label} has no segments")
    checkpoints: List[List[float]] = []
    previous_end = None
    for index, segment in enumerate(segments):
        points = segment.get("points")
        if not isinstance(points, Sequence) or len(points) < 2:
            raise RecipeError(f"{label} segment {index} has no usable points")
        validate_points(points, RIGHT_ARM_JOINTS)
        start_q = _vector(points[0]["q"], len(RIGHT_ARM_JOINTS),
                          f"{label} segment {index} start")
        end_q = _vector(points[-1]["q"], len(RIGHT_ARM_JOINTS),
                        f"{label} segment {index} end")
        if previous_end is not None and max_abs_difference(previous_end, start_q) > 0.05:
            raise RecipeError(
                f"{label} segment {index} does not start at the previous "
                "segment's endpoint"
            )
        checkpoints.append(end_q)
        previous_end = end_q
    return checkpoints


def _forward_stage_checkpoints(
    target: Mapping,
    saved_checkpoints: Sequence[Sequence[float]],
    q_pre: Sequence[float],
) -> tuple[List[List[float]], List[str]]:
    """Extract the forward-approach staging poses as optional coarse checkpoints.

    ``moveit_plan_staged.py --forward-approach`` records three leg targets in
    ``target.forward_stage_q`` (wind-up, forward lift, rise above table); the
    fourth leg ends at ``q_pre``.  Those poses are the intended phase
    boundaries of the prepared path.  Keeping them lets the live runner plan
    one OMPL leg per phase instead of replanning to every <=0.45 rad segment
    endpoint, without changing any guard or segment limit.

    Only poses that are actually on the saved approach path are accepted: a
    stage target that is farther than 50 mrad from every saved checkpoint (or
    from ``q_pre``) would be an unchecked new target.
    """
    raw = target.get("forward_stage_q")
    if raw is None:
        return [], []
    if not isinstance(raw, Sequence) or isinstance(raw, (str, bytes)):
        raise RecipeError("target.forward_stage_q is not a list")
    raw_labels = target.get("forward_stage_labels")
    if raw_labels is None:
        raw_labels = [f"forward stage {i + 1}" for i in range(len(raw))]
    if (
        not isinstance(raw_labels, Sequence)
        or isinstance(raw_labels, (str, bytes))
        or len(raw_labels) != len(raw)
    ):
        raise RecipeError(
            "target.forward_stage_labels must be a list matching "
            "target.forward_stage_q"
        )
    if not raw:
        return [], []
    candidates = [list(q) for q in saved_checkpoints] + [list(q_pre)]
    stages: List[List[float]] = []
    labels: List[str] = []
    for index, item in enumerate(raw):
        q = _vector(
            item, len(RIGHT_ARM_JOINTS), f"target.forward_stage_q[{index}]"
        )
        nearest = min(max_abs_difference(q, c) for c in candidates)
        if nearest > 0.05 + 1e-9:
            raise RecipeError(
                f"target.forward_stage_q[{index}] is {nearest:.3f} rad off "
                "the saved approach path; refusing to use it as a checkpoint"
            )
        if stages and max_abs_difference(stages[-1], q) <= 1e-3:
            continue
        if max_abs_difference(q, q_pre) <= 1e-3:
            continue
        stages.append(q)
        labels.append(str(raw_labels[index]))
    return stages, labels


def extract_recipe(plan: Mapping) -> Dict:
    """Validate the saved plan and return everything the live runner needs.

    Supported plan layout (the current right-arm bottle plan):
      * stage ``approach_closed``: OMPL approach with the right hand closed;
        its segment endpoints become the fixed checkpoints;
      * one right-hand ``open`` action after that stage;
      * stage ``descend_open``: Cartesian descent with the right hand open;
      * one right-hand ``close`` action after that stage.

    Any extra stage/action is rejected rather than silently ignored.
    """
    if not isinstance(plan, Mapping):
        raise RecipeError("plan is not an object")
    stage_list = plan.get("stages")
    if not isinstance(stage_list, Sequence) or len(stage_list) != 2:
        raise RecipeError(
            "live runner supports exactly two stages "
            f"({APPROACH_STAGE}, {DESCENT_STAGE})"
        )
    names = [stage.get("name") for stage in stage_list]
    if names != [APPROACH_STAGE, DESCENT_STAGE]:
        raise RecipeError(
            f"unexpected stage order {names}; expected "
            f"[{APPROACH_STAGE!r}, {DESCENT_STAGE!r}]"
        )

    target = plan.get("target")
    if not isinstance(target, Mapping):
        raise RecipeError("plan has no target")
    q_pre = _vector(target.get("q_pre"), len(RIGHT_ARM_JOINTS), "target.q_pre")
    q_g = _vector(target.get("q_g"), len(RIGHT_ARM_JOINTS), "target.q_g")
    descent_retract_x_m = float(target.get("descent_retract_x_m", 0.0) or 0.0)
    if not math.isfinite(descent_retract_x_m) or not (
        0.0 <= descent_retract_x_m <= 0.08
    ):
        raise RecipeError(
            "target.descent_retract_x_m must be in [0, 0.08] m, got "
            f"{descent_retract_x_m:g}"
        )
    grasp_position = _vector(
        target.get("grasp_link_position_pelvis"), 3,
        "target.grasp_link_position_pelvis",
    )
    grasp_orientation = _vector(
        target.get("grasp_link_orientation_xyzw"), 4,
        "target.grasp_link_orientation_xyzw",
    )
    side_approach = bool(target.get("side_approach", False))
    side_right_m = float(target.get("side_approach_right_m") or 0.0)
    side_up_m = float(target.get("side_approach_up_m") or 0.0)
    side_low_up_m = float(target.get("side_approach_low_up_m") or 0.0)
    side_low_position = None
    if side_approach:
        if descent_retract_x_m != 0.0:
            raise RecipeError(
                "target.side_approach is mutually exclusive with "
                "target.descent_retract_x_m"
            )
        if not (
            math.isfinite(side_right_m) and 0.0 < side_right_m <= 0.30
        ):
            raise RecipeError(
                "target.side_approach_right_m must be in (0, 0.30] m"
            )
        if not (math.isfinite(side_up_m) and 0.0 < side_up_m <= 0.30):
            raise RecipeError(
                "target.side_approach_up_m must be in (0, 0.30] m"
            )
        if not (
            math.isfinite(side_low_up_m)
            and 0.0 <= side_low_up_m <= side_up_m
        ):
            raise RecipeError(
                "target.side_approach_low_up_m must be in [0, side_up]"
            )
        side_low_position = _vector(
            target.get("side_approach_side_low_position_pelvis"), 3,
            "target.side_approach_side_low_position_pelvis",
        )
        expected_side_low = [
            grasp_position[0],
            grasp_position[1] - side_right_m,
            grasp_position[2] + side_low_up_m,
        ]
        if max_abs_difference(side_low_position, expected_side_low) > 1e-3:
            raise RecipeError(
                "target.side_approach_side_low_position_pelvis does not "
                "match grasp_position + [0, -right, +low_up]"
            )

    approach = _stage(plan, APPROACH_STAGE)
    descent = _stage(plan, DESCENT_STAGE)
    approach_ends = _segment_checkpoints(approach, APPROACH_STAGE)
    descent_ends = _segment_checkpoints(descent, DESCENT_STAGE)
    if max_abs_difference(approach_ends[-1], q_pre) > 0.05:
        raise RecipeError("approach stage endpoint does not match target.q_pre")
    if max_abs_difference(descent_ends[-1], q_g) > 0.05:
        raise RecipeError("descent stage endpoint does not match target.q_g")

    # The final target is the IK solution, not the last sampled trajectory
    # point.  Use earlier segment ends as intermediate checkpoints and the IK
    # solution as the final checkpoint so the loop converges on q_pre.
    approach_checkpoints = approach_ends[:-1] + [q_pre]
    forward_stage_checkpoints, forward_stage_labels = (
        _forward_stage_checkpoints(
            target, approach_ends, q_pre
        )
    )

    hand_actions = plan.get("hand_actions")
    if not isinstance(hand_actions, Sequence) or len(hand_actions) != 2:
        raise RecipeError("plan must contain exactly the open and close hand actions")
    expected = {
        APPROACH_STAGE: ("right", "open"),
        DESCENT_STAGE: ("right", "close"),
    }
    seen = {}
    for action in hand_actions:
        after = action.get("after")
        if after not in expected:
            raise RecipeError(f"unexpected hand action after {after!r}")
        if action.get("side") != "right":
            raise RecipeError("live runner only drives the right hand")
        seen[after] = action.get("action")
    for stage, (_, wanted) in expected.items():
        if seen.get(stage) != wanted:
            raise RecipeError(
                f"expected right hand {wanted!r} after {stage!r}, got {seen.get(stage)!r}"
            )

    hand = plan.get("hand")
    if isinstance(hand, Mapping):
        approach_hand = str(hand.get("approach", ""))
        descent_hand = str(hand.get("descent", ""))
        if "closed" not in approach_hand or "open" not in descent_hand:
            raise RecipeError(
                "plan hand assumptions are not closed-approach/open-descent"
            )

    start = plan.get("start_state")
    if not isinstance(start, Mapping):
        raise RecipeError("plan has no start_state (needed for the hand shape)")
    start_names = list(start.get("joint_names") or [])
    start_positions = list(start.get("positions") or [])
    if len(start_names) != len(start_positions):
        raise RecipeError("start_state name/position lengths differ")
    try:
        approach_hand_q = [
            float(start_positions[start_names.index(name)])
            for name in RIGHT_HAND_JOINTS
        ]
    except ValueError as exc:
        raise RecipeError(f"start_state lacks the right-hand joints: {exc}") from exc
    closed_hand_q = [float(v) for v in CLOSED["right"]]
    hand_error = max_abs_difference(approach_hand_q, closed_hand_q)
    if hand_error > 0.20:
        raise RecipeError(
            "plan's approach hand shape is not the measured closed pose "
            f"(max difference {hand_error:.3f} rad); the closed-hand approach "
            "safety assumption would be invalid"
        )

    required = set(URDF_JOINT_NAMES) | set(LEFT_HAND_JOINTS) | set(RIGHT_HAND_JOINTS)
    missing = [name for name in sorted(required) if name not in start_names]
    if missing:
        raise RecipeError(
            "start_state is not the full 43-joint robot state; missing "
            f"{missing}"
        )

    return {
        "joint_names": list(RIGHT_ARM_JOINTS),
        "approach_checkpoints": approach_checkpoints,
        "forward_stage_checkpoints": forward_stage_checkpoints,
        "forward_stage_labels": forward_stage_labels,
        "q_pre": q_pre,
        "q_g": q_g,
        "descent_retract_x_m": descent_retract_x_m,
        "side_approach": side_approach,
        "side_approach_right_m": side_right_m,
        "side_approach_up_m": side_up_m,
        "side_approach_low_up_m": side_low_up_m,
        "side_approach_side_low_position_pelvis": side_low_position,
        "grasp_position": grasp_position,
        "grasp_orientation_xyzw": grasp_orientation,
        "approach_hand_q": approach_hand_q,
        "closed_hand_q": closed_hand_q,
        "hand_actions": [
            {"side": "right", "action": "open", "after": APPROACH_STAGE},
            {"side": "right", "action": "close", "after": DESCENT_STAGE},
        ],
        "start_state_names": start_names,
        "start_state_positions": [float(v) for v in start_positions],
    }


def message_points(trajectory, joint_names: Sequence[str]) -> List[Dict]:
    """Convert a JointTrajectory/RobotTrajectory message to canonical points."""
    jt = getattr(trajectory, "joint_trajectory", trajectory)
    names = list(getattr(jt, "joint_names", []) or [])
    if set(names) != set(joint_names) or len(names) != len(joint_names):
        raise RecipeError(f"planned joints do not match the right arm: {names}")
    points: List[Dict] = []
    for point in getattr(jt, "points", []):
        stamp = getattr(point, "time_from_start", None)
        if stamp is None:
            raise RecipeError("planner point has no time_from_start")
        t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        positions = [float(v) for v in getattr(point, "positions", [])]
        if len(positions) != len(names):
            raise RecipeError("planner point has the wrong number of positions")
        points.append({
            "t": t,
            "q": [positions[names.index(name)] for name in joint_names],
        })
    return points


def merged_scene(scene: Mapping, live: Mapping) -> Dict:
    """Return a scene copy with table/bottle geometry updated by a live measurement.

    The live service deliberately does not provide reliable object heights
    while the arm is in view, so bottle heights keep the values from the
    scene measurement that produced the plan.  Table plane and bottle xy are
    the live geometry; those are what the collision objects use.
    """
    if not isinstance(live, Mapping) or not live.get("ok"):
        raise RecipeError("live scene is not ok")
    try:
        table = live["table"]
        bottle = live["bottle"]
        normal = _vector(table["plane_normal"], 3, "live table normal")
        offset = float(table["plane_offset"])
        axis_xy = _vector(bottle["axis_base_xy"], 2, "live bottle axis")
    except (KeyError, TypeError, ValueError) as exc:
        raise RecipeError(f"live scene lacks usable geometry: {exc}") from exc
    if not math.isfinite(offset):
        raise RecipeError("live table offset is not finite")
    out = copy.deepcopy(scene)
    out["table"]["plane_normal"] = normal
    out["table"]["plane_offset"] = offset
    out["bottle"]["axis_base_xy"] = axis_xy
    return out


def _table_plane_z(table: Mapping, x: float, y: float) -> float:
    """Height of the measured table plane ``n . p = offset`` at ``(x, y)``."""
    normal = _vector(table.get("plane_normal"), 3, "table plane_normal")
    offset = float(table["plane_offset"])
    if abs(normal[2]) < 0.5:
        raise RecipeError("table plane normal is not pointing up")
    return (offset - normal[0] * x - normal[1] * y) / normal[2]


def _normal_angle(a: Sequence[float], b: Sequence[float]) -> float:
    na = np.asarray(_vector(a, 3, "table normal"), float)
    nb = np.asarray(_vector(b, 3, "table normal"), float)
    na /= max(float(np.linalg.norm(na)), 1e-12)
    nb /= max(float(np.linalg.norm(nb)), 1e-12)
    return math.acos(max(-1.0, min(1.0, float(na @ nb))))


def corrected_descent_target(
    plan_scene: Mapping,
    live_scene: Mapping,
    grasp_position: Sequence[float],
    *,
    max_xy_m: float = 0.020,
    max_z_m: float = 0.030,
    max_angle_rad: float = math.radians(2.0),
) -> Dict:
    """Shift the planned grasp target by the measured live scene offset.

    I-28 showed that the plan target is expressed in the pelvis frame at
    prepare time, while the live scene measured just before descent can show
    the table tilted and the bottle shifted (pelvis/waist deflection or RGB-D
    drift while the arm is in view).  Keeping the old target with the fresh
    live collision objects made the open hand collide with the live bottle at
    91.4% of the Cartesian path.

    This helper keeps the planned grasp height above the table and the plan's
    offset from the bottle, but applies the live bottle xy offset and the
    live table height at that bottle.  The correction is bounded by the same
    live-scene gate magnitudes; any excess raises :class:`RecipeError` so the
    caller fails closed instead of silently chasing a bad measurement.
    """
    pos = _vector(grasp_position, 3, "planned grasp position")
    try:
        plan_bottle = _vector(
            plan_scene["bottle"]["axis_base_xy"], 2, "plan bottle xy"
        )
        live_bottle = _vector(
            live_scene["bottle"]["axis_base_xy"], 2, "live bottle xy"
        )
        plan_table = plan_scene["table"]
        live_table = live_scene["table"]
    except (KeyError, TypeError, ValueError) as exc:
        raise RecipeError(f"cannot correct descent target: {exc}") from exc

    plan_table_z = _table_plane_z(plan_table, plan_bottle[0], plan_bottle[1])
    live_table_z = _table_plane_z(live_table, live_bottle[0], live_bottle[1])
    angle = _normal_angle(
        plan_table["plane_normal"], live_table["plane_normal"]
    )
    height_above_table = pos[2] - plan_table_z
    new_pos = [
        float(live_bottle[0] + (pos[0] - plan_bottle[0])),
        float(live_bottle[1] + (pos[1] - plan_bottle[1])),
        float(live_table_z + height_above_table),
    ]
    dx = new_pos[0] - pos[0]
    dy = new_pos[1] - pos[1]
    dz = new_pos[2] - pos[2]
    correction_xy = math.hypot(dx, dy)
    if correction_xy > float(max_xy_m) + 1e-9:
        raise RecipeError(
            f"live bottle offset would shift grasp target by "
            f"{correction_xy * 1000:.1f} mm > limit {max_xy_m * 1000:.1f} mm"
        )
    if abs(dz) > float(max_z_m) + 1e-9:
        raise RecipeError(
            f"live table height would shift grasp target by "
            f"{dz * 1000:+.1f} mm > limit {max_z_m * 1000:.1f} mm"
        )
    if angle > float(max_angle_rad) + 1e-9:
        raise RecipeError(
            f"live table tilt {math.degrees(angle):.2f} deg > limit "
            f"{math.degrees(max_angle_rad):.2f} deg"
        )
    return {
        "position": new_pos,
        "delta_xy_m": [dx, dy],
        "delta_z_m": dz,
        "xy_correction_m": correction_xy,
        "table_angle_deg": math.degrees(angle),
        "table_height_delta_m": live_table_z - plan_table_z,
        "target_height_above_table_m": height_above_table,
    }
