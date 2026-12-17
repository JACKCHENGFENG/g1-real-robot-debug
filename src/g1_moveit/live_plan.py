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

from .hand_bridge import CLOSED
from .trajectory import URDF_JOINT_NAMES

APPROACH_STAGE = "approach_closed"
DESCENT_STAGE = "descend_open"

RIGHT_ARM_JOINTS = (
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
)

#: Dex3-1 joint order used by hand_bridge and the 43-joint start_state.
FINGER_NAMES = (
    "thumb_0",
    "thumb_1",
    "thumb_2",
    "middle_0",
    "middle_1",
    "index_0",
    "index_1",
)
LEFT_HAND_JOINTS = tuple(f"left_hand_{name}_joint" for name in FINGER_NAMES)
RIGHT_HAND_JOINTS = tuple(f"right_hand_{name}_joint" for name in FINGER_NAMES)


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
            if times[end] - times[start] > max_duration + 1e-9:
                break
            if np.max(np.abs(qs[start:end + 1] - qs[start])) > max_excursion + 1e-9:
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
    grasp_position = _vector(
        target.get("grasp_link_position_pelvis"), 3,
        "target.grasp_link_position_pelvis",
    )
    grasp_orientation = _vector(
        target.get("grasp_link_orientation_xyzw"), 4,
        "target.grasp_link_orientation_xyzw",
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
        "q_pre": q_pre,
        "q_g": q_g,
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
