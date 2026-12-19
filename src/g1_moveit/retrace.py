"""Reverse-path construction for same-stack right-arm returns.

The return path must not drop straight down from a failed approach or descent:
on 2026-12-19 a direct OMPL ``q_pre -> rest`` return swept the table while the
arm was still high, and the operator had to move the table/bottle.  This module
builds a deterministic retrace plan from the forward prepared plan instead:

* reverse the prepared approach (and, if the arm is below ``q_pre``, the
  prepared descent first), preserving the same checkpoints, segments and
  gentle 0.15 rad/s timing;
* bridge from the measured pose to the nearest point on that path (a tiny
  linear bridge when close, an OMPL bridge only when the arm is significantly
  off the prepared path);
* finish with a small ``return_to_rest`` adjustment and close the right hand.

The functions here are pure data logic (no ROS imports) so the selection,
hand-state transitions and seg? limits are testable without MoveIt or a robot.
MoveIt scene application, bridge planning and point-by-point validity checks
live in ``tools/plan_return.py``.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

from g1_core.robot_model import HANDOVER_REST_Q, URDF_JOINT_NAMES
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE as _SAFETY

from . import live_plan as lp

APPROACH_STAGE = lp.APPROACH_STAGE
DESCENT_STAGE = lp.DESCENT_STAGE
RIGHT_ARM = tuple(URDF_JOINT_NAMES[22:29])
DEFAULT_REST_Q = tuple(float(HANDOVER_REST_Q[i]) for i in range(22, 29))

REST_STAGE = "return_to_rest"
PREPARE_STAGE = "retrace_prepare"
BRIDGE_STAGE = "retrace_bridge"
DESCENT_RETRACE_STAGE = "retrace_descent"
APPROACH_RETRACE_STAGE = "retrace_approach"

#: If the arm is within this max-joint distance of the nearest prepared point,
#: start the reverse path directly from that point (run_staged_plan's start
#: tolerance is 50 mrad, so 5 mrad is comfortably inside it).
DIRECT_START_TOLERANCE_RAD = 0.005

#: Above DIRECT_START_TOLERANCE_RAD and up to this distance, a short linear
#: joint-space bridge (validated point-by-point in MoveIt) is safer and much
#: cheaper than another OMPL planning hold.  Beyond it, ask MoveIt for a
#: collision-free bridge to the nearest prepared point.
LINEAR_BRIDGE_MAX_RAD = 0.030

#: A descent point must be at least this much closer than the nearest approach
#: point before the arm is considered "in descent".  This keeps a held q_pre
#: (where approach end and descent start coincide) on the approach-only path.
DESCENT_MODE_MARGIN_RAD = 0.030

#: Hand poses are compared with this max-joint tolerance to decide whether the
#: right hand is already closed.  The measured rest/closed pose is within a few
#: mrad of CLOSED, while an open hand is ~1.5 rad away.
HAND_CLOSED_TOLERANCE_RAD = 0.15

#: The return path is split exactly like the forward plan, so run_staged_plan
#: admission checks stay within the same per-segment limits.
MAX_SEGMENT_EXCURSION_RAD = float(_SAFETY.max_segment_excursion_rad)
MAX_SEGMENT_DURATION_S = float(_SAFETY.max_segment_duration_s)
RETRACE_VELOCITY_RAD_S = 0.15
REST_MIN_DURATION_S = 0.5
HOLD_DURATION_S = 0.4
BRIDGE_MIN_DURATION_S = 0.25

#: Right-hand closed pose from the hand bridge (URDF order).  Kept here as a
#: fallback; plan_return passes the actual CLOSED["right"] values.
DEFAULT_CLOSED_RIGHT_HAND = (
    -0.026, -0.983, -1.622, 1.536, 1.712, 1.541, 1.708,
)

HAND_CURRENT = "current"
HAND_CLOSED = "closed"


class RetraceError(ValueError):
    """The prepared forward plan/measured pose cannot be retraced safely."""


@dataclass(frozen=True)
class _Segment:
    name: str
    points: list[dict[str, Any]]


@dataclass(frozen=True)
class _Nearest:
    distance_rad: float
    stage: str
    segment_index: int
    point_index: int
    q: list[float]
    segment_name: str


@dataclass
class RetracePath:
    """Pure retrace recipe; MoveIt only adds an optional bridge stage."""

    mode: str
    nearest_distance_rad: float
    nearest_stage: str
    nearest_segment: str
    nearest_segment_index: int
    nearest_point_index: int
    current_q: list[float]
    start_q: list[float]
    bridge_kind: str  # "none" | "linear" | "moveit"
    bridge_delta_rad: float
    bridge_hand_state: str
    bridge_insert_index: int
    hand_is_closed_at_start: bool
    time_scale: float
    stages: list[dict[str, Any]] = field(default_factory=list)
    hand_actions: list[dict[str, Any]] = field(default_factory=list)
    reverse_duration_s: float = 0.0
    rest_duration_s: float = 0.0

    @property
    def total_duration_s(self) -> float:
        return sum(float(stage.get("duration_s", 0.0)) for stage in self.stages)

    def stage_hand_states(self) -> list[str]:
        return [str(stage.get("hand_state", HAND_CURRENT)) for stage in self.stages]

    def metadata(self) -> dict[str, Any]:
        return {
            "enabled": True,
            "mode": self.mode,
            "nearest_distance_rad": round(self.nearest_distance_rad, 6),
            "nearest_stage": self.nearest_stage,
            "nearest_segment": self.nearest_segment,
            "nearest_segment_index": self.nearest_segment_index,
            "nearest_point_index": self.nearest_point_index,
            "bridge_kind": self.bridge_kind,
            "bridge_delta_rad": round(self.bridge_delta_rad, 6),
            "bridge_hand_state": self.bridge_hand_state,
            "bridge_insert_index": self.bridge_insert_index,
            "hand_is_closed_at_start": self.hand_is_closed_at_start,
            "time_scale": self.time_scale,
            "reverse_duration_s": round(self.reverse_duration_s, 3),
            "rest_duration_s": round(self.rest_duration_s, 3),
            "stage_hand_states": self.stage_hand_states(),
        }


def _vector(value: Any, length: int, label: str) -> list[float]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise RetraceError(f"{label} is not a vector")
    if len(value) != length:
        raise RetraceError(f"{label} has {len(value)} entries, expected {length}")
    out = [float(v) for v in value]
    if not all(math.isfinite(v) for v in out):
        raise RetraceError(f"{label} contains a non-finite value")
    return out


def max_abs_difference(a: Sequence[float], b: Sequence[float]) -> float:
    if len(a) != len(b):
        raise RetraceError("joint vectors have different lengths")
    return max((abs(float(x) - float(y)) for x, y in zip(a, b)), default=0.0)


def is_hand_closed(
    current_right_hand_q: Sequence[float],
    closed_right_hand_q: Sequence[float] = DEFAULT_CLOSED_RIGHT_HAND,
    *,
    tolerance: float = HAND_CLOSED_TOLERANCE_RAD,
) -> bool:
    current = _vector(current_right_hand_q, 7, "current right hand")
    closed = _vector(closed_right_hand_q, 7, "closed right hand")
    return max_abs_difference(current, closed) <= float(tolerance)


def parse_forward_plan(plan: Mapping[str, Any]) -> tuple[list[_Segment], list[_Segment]]:
    """Validate and extract the forward approach/descent segments."""
    if not isinstance(plan, Mapping):
        raise RetraceError("forward plan is not a JSON object")
    joint_names = plan.get("joint_names")
    if list(joint_names or []) != list(RIGHT_ARM):
        raise RetraceError(
            f"forward plan joint_names {joint_names!r} are not the right arm "
            f"{list(RIGHT_ARM)!r}"
        )
    try:
        # Reuse the same structural/recipe checks the live runner applies.
        lp.extract_recipe(plan)
    except Exception as exc:  # noqa: BLE001 - surface a retrace-specific error
        raise RetraceError(f"forward plan is not a usable grasp plan: {exc}") from exc

    stages = {
        str(stage.get("name")): stage for stage in plan.get("stages", [])
    }
    parsed: dict[str, list[_Segment]] = {}
    for stage_name in (APPROACH_STAGE, DESCENT_STAGE):
        stage = stages.get(stage_name)
        if not isinstance(stage, Mapping):
            raise RetraceError(f"forward plan lacks stage {stage_name!r}")
        segments: list[_Segment] = []
        for index, raw in enumerate(stage.get("segments") or []):
            try:
                points = [
                    {"t": float(point["t"]), "q": [float(v) for v in point["q"]]}
                    for point in raw.get("points") or []
                ]
                lp.validate_points(points, RIGHT_ARM)
            except Exception as exc:  # noqa: BLE001
                raise RetraceError(
                    f"forward {stage_name} segment {index} is unusable: {exc}"
                ) from exc
            segments.append(
                _Segment(
                    name=str(raw.get("name") or f"{stage_name}_{index + 1}"),
                    points=points,
                )
            )
        if not segments:
            raise RetraceError(f"forward {stage_name} has no segments")
        for previous, following in zip(segments, segments[1:]):
            gap = max_abs_difference(
                previous.points[-1]["q"], following.points[0]["q"]
            )
            if gap > 0.05:
                raise RetraceError(
                    f"forward {stage_name} segments are discontinuous by "
                    f"{gap:.3f} rad at {following.name}"
                )
        parsed[stage_name] = segments
    return parsed[APPROACH_STAGE], parsed[DESCENT_STAGE]


def _nearest(segments: Sequence[_Segment], current: Sequence[float], stage: str) -> _Nearest:
    best: _Nearest | None = None
    for segment_index, segment in enumerate(segments):
        for point_index, point in enumerate(segment.points):
            distance = max_abs_difference(current, point["q"])
            if best is None or distance < best.distance_rad - 1e-12:
                best = _Nearest(
                    distance_rad=distance,
                    stage=stage,
                    segment_index=segment_index,
                    point_index=point_index,
                    q=[float(v) for v in point["q"]],
                    segment_name=segment.name,
                )
    if best is None:
        raise RetraceError(f"forward {stage} has no points to retrace")
    return best


def _reverse_points(
    points: Sequence[Mapping[str, Any]], time_scale: float
) -> list[dict[str, Any]]:
    if len(points) < 2:
        raise RetraceError("a segment needs at least two points to reverse")
    first_t = float(points[0]["t"])
    last_t = float(points[-1]["t"])
    duration = last_t - first_t
    if duration <= 0.0:
        raise RetraceError("forward segment duration is not positive")
    return [
        {
            "t": (last_t - float(point["t"])) * float(time_scale),
            "q": [float(v) for v in point["q"]],
        }
        for point in reversed(points)
    ]


def _stage_points(pieces: Sequence[Mapping[str, Any]]) -> list[dict[str, Any]]:
    """Concatenate piece points into strictly increasing stage timestamps."""
    stage_points: list[dict[str, Any]] = []
    offset = 0.0
    for piece in pieces:
        start = offset
        for index, point in enumerate(piece["points"]):
            q = [float(v) for v in point["q"]]
            if (
                index == 0
                and stage_points
                and max_abs_difference(stage_points[-1]["q"], q) <= 1e-9
            ):
                continue
            t = start + float(point["t"])
            if stage_points and t <= stage_points[-1]["t"] + 1e-9:
                t = stage_points[-1]["t"] + 1e-6
            stage_points.append({"t": t, "q": q})
        offset += float(piece["duration_s"])
    return stage_points


def _make_stage(
    name: str,
    pieces: Sequence[Mapping[str, Any]],
    *,
    hand_state: str,
) -> dict[str, Any]:
    if not pieces:
        raise RetraceError(f"stage {name} has no segments")
    stage_points = _stage_points(pieces)
    if len(stage_points) < 2:
        raise RetraceError(f"stage {name} has fewer than two points")
    stats = lp.motion_stats(stage_points, RIGHT_ARM)
    return {
        "name": name,
        "kind": "arm",
        "hand": HAND_CURRENT,
        "hand_state": hand_state,
        "points": stage_points,
        "segments": [copy.deepcopy(dict(piece)) for piece in pieces],
        "duration_s": float(sum(float(piece["duration_s"]) for piece in pieces)),
        "validation": {
            "max_excursion_rad": stats["max_excursion_rad"],
            "max_excursion_joint": stats["max_excursion_joint"],
            "peak_velocity_rad_s": stats["peak_velocity_rad_s"],
            "peak_velocity_joint": stats["peak_velocity_joint"],
            "segments": len(pieces),
        },
    }


def _reverse_stage(
    name: str,
    segments: Sequence[_Segment],
    start_segment: int,
    start_point: int,
    *,
    time_scale: float,
    hand_state: str,
) -> dict[str, Any] | None:
    """Reverse the path from (start_segment, start_point) back to the start."""
    pieces: list[dict[str, Any]] = []
    for segment_index in range(start_segment, -1, -1):
        segment = segments[segment_index]
        points = list(segment.points[: start_point + 1]) if (
            segment_index == start_segment
        ) else list(segment.points)
        if len(points) < 2:
            continue
        reversed_points = _reverse_points(points, time_scale)
        pieces.extend(
            lp.split_stage(
                f"retrace_{segment.name}",
                reversed_points,
                RIGHT_ARM,
                max_excursion=MAX_SEGMENT_EXCURSION_RAD,
                max_duration=MAX_SEGMENT_DURATION_S,
            )
        )
    if not pieces:
        return None
    return _make_stage(name, pieces, hand_state=hand_state)


def _hold_stage(
    current_q: Sequence[float], *, name: str = PREPARE_STAGE
) -> dict[str, Any]:
    q = [float(v) for v in current_q]
    points = [
        {"t": 0.0, "q": q},
        {"t": HOLD_DURATION_S, "q": list(q)},
    ]
    pieces = lp.split_stage(
        name,
        points,
        RIGHT_ARM,
        max_excursion=MAX_SEGMENT_EXCURSION_RAD,
        max_duration=MAX_SEGMENT_DURATION_S,
    )
    return _make_stage(name, pieces, hand_state=HAND_CURRENT)


def _linear_bridge_stage(
    current_q: Sequence[float],
    target_q: Sequence[float],
    *,
    hand_state: str,
    name: str = BRIDGE_STAGE,
) -> dict[str, Any]:
    current = [float(v) for v in current_q]
    target = [float(v) for v in target_q]
    delta = max_abs_difference(current, target)
    if delta <= 0.0:
        raise RetraceError("linear bridge target is identical to the measured pose")
    duration = max(
        BRIDGE_MIN_DURATION_S, delta / RETRACE_VELOCITY_RAD_S
    )
    duration = min(duration, MAX_SEGMENT_DURATION_S)
    steps = max(3, int(math.ceil(duration / 0.05)) + 1)
    points = []
    for index in range(steps):
        u = index / (steps - 1)
        points.append({
            "t": duration * u,
            "q": [
                a + (b - a) * u for a, b in zip(current, target)
            ],
        })
    pieces = lp.split_stage(
        name,
        points,
        RIGHT_ARM,
        max_excursion=MAX_SEGMENT_EXCURSION_RAD,
        max_duration=MAX_SEGMENT_DURATION_S,
    )
    return _make_stage(name, pieces, hand_state=hand_state)


def _rest_stage(
    start_q: Sequence[float],
    rest_q: Sequence[float],
    *,
    name: str = REST_STAGE,
) -> dict[str, Any]:
    start = [float(v) for v in start_q]
    rest = [float(v) for v in rest_q]
    delta = max_abs_difference(start, rest)
    duration = max(REST_MIN_DURATION_S, delta / RETRACE_VELOCITY_RAD_S)
    duration = min(duration, MAX_SEGMENT_DURATION_S)
    steps = max(3, int(math.ceil(duration / 0.05)) + 1)
    points = []
    for index in range(steps):
        u = index / (steps - 1)
        points.append({
            "t": duration * u,
            "q": [a + (b - a) * u for a, b in zip(start, rest)],
        })
    pieces = lp.split_stage(
        name,
        points,
        RIGHT_ARM,
        max_excursion=MAX_SEGMENT_EXCURSION_RAD,
        max_duration=MAX_SEGMENT_DURATION_S,
    )
    return _make_stage(name, pieces, hand_state=HAND_CLOSED)


def build_retrace_path(
    forward_plan: Mapping[str, Any],
    current_arm_q: Sequence[float],
    *,
    rest_q: Sequence[float] = DEFAULT_REST_Q,
    current_right_hand_q: Sequence[float] = DEFAULT_CLOSED_RIGHT_HAND,
    closed_right_hand_q: Sequence[float] = DEFAULT_CLOSED_RIGHT_HAND,
    time_scale: float = 1.0,
) -> RetracePath:
    """Choose and build the reverse path from the measured right-arm pose."""
    if (
        isinstance(time_scale, bool)
        or not isinstance(time_scale, (int, float))
        or not math.isfinite(float(time_scale))
        or float(time_scale) <= 0.0
    ):
        raise RetraceError(
            f"retrace time scale must be a positive number, got {time_scale!r}"
        )
    current = _vector(current_arm_q, 7, "current arm q")
    rest = _vector(rest_q, 7, "rest q")
    current_hand = _vector(current_right_hand_q, 7, "current right hand q")
    closed_hand = _vector(closed_right_hand_q, 7, "closed right hand q")
    hand_closed = is_hand_closed(current_hand, closed_hand)
    approach, descent = parse_forward_plan(forward_plan)

    approach_best = _nearest(approach, current, APPROACH_STAGE)
    descent_best = _nearest(descent, current, DESCENT_STAGE)
    if descent_best.distance_rad + DESCENT_MODE_MARGIN_RAD < approach_best.distance_rad:
        mode = "descent"
        chosen = descent_best
    else:
        mode = "approach"
        chosen = approach_best

    descent_stage = None
    approach_stage = None
    if mode == "descent":
        descent_stage = _reverse_stage(
            DESCENT_RETRACE_STAGE,
            descent,
            chosen.segment_index,
            chosen.point_index,
            time_scale=float(time_scale),
            hand_state=HAND_CURRENT,
        )
        approach_stage = _reverse_stage(
            APPROACH_RETRACE_STAGE,
            approach,
            len(approach) - 1,
            len(approach[-1].points) - 1,
            time_scale=float(time_scale),
            hand_state=HAND_CLOSED,
        )
    else:
        approach_stage = _reverse_stage(
            APPROACH_RETRACE_STAGE,
            approach,
            chosen.segment_index,
            chosen.point_index,
            time_scale=float(time_scale),
            hand_state=HAND_CLOSED,
        )

    reverse_stages: list[dict[str, Any]] = []
    if descent_stage is not None:
        reverse_stages.append(descent_stage)
    if approach_stage is not None:
        reverse_stages.append(approach_stage)

    # Decide how to get from the measured pose onto the reverse path.
    bridge_kind = "none"
    bridge_delta = 0.0
    if reverse_stages:
        bridge_delta = max_abs_difference(current, chosen.q)
        if bridge_delta > LINEAR_BRIDGE_MAX_RAD:
            bridge_kind = "moveit"
        elif bridge_delta > DIRECT_START_TOLERANCE_RAD:
            bridge_kind = "linear"

    descent_retrace_will_run = descent_stage is not None
    if mode == "approach":
        # The approach path was validated with the right hand closed.  If the
        # failure happened after the hand opened at q_pre, close it in place
        # before retracing; otherwise the open hand can contact the hip near
        # rest (documented in I-22).
        needs_prepare_close = not hand_closed
        bridge_hand_state = HAND_CLOSED
    else:
        # Reverse descent keeps the measured hand state (it runs first); the
        # approach portion was validated with a closed hand.
        needs_prepare_close = (not descent_retrace_will_run) and (not hand_closed)
        bridge_hand_state = HAND_CURRENT if descent_retrace_will_run else HAND_CLOSED

    stages: list[dict[str, Any]] = []
    hand_actions: list[dict[str, Any]] = []
    if needs_prepare_close:
        stages.append(_hold_stage(current))
        hand_actions.append({
            "side": "right",
            "action": "close",
            "after": PREPARE_STAGE,
        })

    # Bridge insert point is after the optional prepare hold.  A linear bridge
    # is already a concrete stage; a MoveIt bridge is inserted by plan_return.
    bridge_insert_index = len(stages)
    if bridge_kind == "linear":
        stages.append(
            _linear_bridge_stage(
                current,
                chosen.q,
                hand_state=bridge_hand_state,
            )
        )

    stages.extend(copy.deepcopy(reverse_stages))

    if mode == "descent" and descent_retrace_will_run and not hand_closed:
        hand_actions.append({
            "side": "right",
            "action": "close",
            "after": DESCENT_RETRACE_STAGE,
        })

    last_reverse_q = (
        list(reverse_stages[-1]["points"][-1]["q"])
        if reverse_stages
        else list(current)
    )
    rest_stage = _rest_stage(last_reverse_q, rest)
    stages.append(rest_stage)
    hand_actions.append({
        "side": "right",
        "action": "close",
        "after": REST_STAGE,
    })

    # Basic structural guarantee before MoveIt sees the plan.
    for stage in stages:
        for segment in stage["segments"]:
            validation = segment.get("validation") or {}
            excursion = float(validation.get("max_excursion_rad", 0.0))
            duration = float(segment.get("duration_s", 0.0))
            if excursion > MAX_SEGMENT_EXCURSION_RAD + 1e-9:
                raise RetraceError(
                    f"{segment['name']} excursion {excursion:.3f} rad exceeds "
                    f"{MAX_SEGMENT_EXCURSION_RAD:.2f} rad"
                )
            if duration > MAX_SEGMENT_DURATION_S + 1e-9:
                raise RetraceError(
                    f"{segment['name']} duration {duration:.2f}s exceeds "
                    f"{MAX_SEGMENT_DURATION_S:.1f}s"
                )

    reverse_duration = sum(float(s["duration_s"]) for s in reverse_stages)
    stage_names = {stage["name"] for stage in stages}
    for action in hand_actions:
        if action["after"] not in stage_names:
            raise RetraceError(
                f"hand action references unknown stage {action['after']!r}"
            )
    return RetracePath(
        mode=mode,
        nearest_distance_rad=float(chosen.distance_rad),
        nearest_stage=chosen.stage,
        nearest_segment=chosen.segment_name,
        nearest_segment_index=chosen.segment_index,
        nearest_point_index=chosen.point_index,
        current_q=list(current),
        start_q=list(chosen.q),
        bridge_kind=bridge_kind,
        bridge_delta_rad=float(bridge_delta),
        bridge_hand_state=bridge_hand_state,
        bridge_insert_index=bridge_insert_index,
        hand_is_closed_at_start=hand_closed,
        time_scale=float(time_scale),
        stages=stages,
        hand_actions=hand_actions,
        reverse_duration_s=reverse_duration,
        rest_duration_s=float(rest_stage["duration_s"]),
    )


def assemble_stages(
    path: RetracePath, *, bridge_stage: Mapping[str, Any] | None = None
) -> list[dict[str, Any]]:
    """Insert a MoveIt-planned bridge stage into the pure retrace stages."""
    stages = copy.deepcopy(path.stages)
    if bridge_stage is None:
        return stages
    if path.bridge_kind != "moveit":
        raise RetraceError(
            "a planned bridge stage was supplied but bridge_kind is "
            f"{path.bridge_kind!r}"
        )
    stage = copy.deepcopy(dict(bridge_stage))
    if stage.get("name") != BRIDGE_STAGE:
        raise RetraceError(
            f"bridge stage is named {stage.get('name')!r}, expected {BRIDGE_STAGE!r}"
        )
    index = min(max(0, int(path.bridge_insert_index)), len(stages))
    stages.insert(index, stage)
    names = [s["name"] for s in stages]
    if len(set(names)) != len(names):
        raise RetraceError(f"retrace stage names are not unique: {names}")
    return stages


def bridge_stage_from_points(
    points: Sequence[Mapping[str, Any]],
    *,
    hand_state: str,
) -> dict[str, Any]:
    """Wrap MoveIt bridge points into a retrace stage (split into <=limits)."""
    if not isinstance(points, Sequence) or len(points) < 2:
        raise RetraceError("MoveIt bridge returned fewer than two points")
    pieces = lp.split_stage(
        BRIDGE_STAGE,
        [{"t": float(p["t"]), "q": [float(v) for v in p["q"]]} for p in points],
        RIGHT_ARM,
        max_excursion=MAX_SEGMENT_EXCURSION_RAD,
        max_duration=MAX_SEGMENT_DURATION_S,
    )
    return _make_stage(BRIDGE_STAGE, pieces, hand_state=hand_state)
