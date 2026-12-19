"""Pure validation for arm trajectories, shared by every executor.

This is the safety gate between MoveIt (or a saved plan) and the robot: it
checks the joint set, joint limits, timing, start-pose agreement and implied
velocity, and optionally the per-segment excursion.  It deliberately has no
ROS imports, so the checks can be tested without a robot or DDS and cannot be
skipped because one runner forgot an import.

``execute_plan`` re-exports :class:`PlanRejected` and :func:`validate_plan`
for compatibility; the static and live runners import directly from here.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Mapping, Sequence

from g1_core.robot_model import JOINT_LIMITS, URDF_JOINT_NAMES, arm_sdk_joints

from .arm_messages import point_positions


class PlanRejected(RuntimeError):
    """A trajectory that must not be executed."""


def validate_plan(
    msg,
    measured: Mapping[str, float],
    dof: int = 29,
    max_velocity: float = 0.6,
    max_duration: float = 20.0,
    start_tolerance: float = 0.05,
) -> dict:
    """Raise :class:`PlanRejected` unless every admission check passes."""
    names = list(msg.joint_names)
    if not names:
        raise PlanRejected("plan has no joint names")

    allowed = {URDF_JOINT_NAMES[i] for i in arm_sdk_joints(dof)}
    illegal = [n for n in names if n not in allowed]
    if illegal:
        raise PlanRejected(f"plan drives joints outside /arm_sdk: {illegal}")

    points = list(msg.points)
    if len(points) < 2:
        raise PlanRejected(f"plan has {len(points)} point(s); need at least 2")

    times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
             for p in points]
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
            idx = URDF_JOINT_NAMES.index(name)
            lo, hi = JOINT_LIMITS[idx]
            if not (lo <= value <= hi):
                raise PlanRejected(
                    f"point {k}: {name}={value:+.4f} outside [{lo:+.4f}, {hi:+.4f}]"
                )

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
        for name, a, b in zip(names, points[k - 1].positions,
                              points[k].positions):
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


def excursion_vs_measured(msg, measured: Mapping[str, float]) -> tuple[float, str]:
    """Largest deviation of any trajectory point from the measured pose."""
    worst, worst_joint = 0.0, ""
    for name, values in zip(
        msg.joint_names, zip(*[p.positions for p in msg.points])
    ):
        if name not in measured:
            continue
        delta = max(abs(float(v) - measured[name]) for v in values)
        if delta > worst:
            worst, worst_joint = delta, name
    return worst, worst_joint


def excursion_from_start(msg) -> tuple[float, str]:
    """Largest deviation of any trajectory point from the first point.

    This is the quantity the live runner's splitting step calls "excursion";
    keeping a separate mode preserves the pre-refactor checks exactly.
    """
    points = [point_positions(p) for p in msg.points]
    if not points or not points[0]:
        return 0.0, ""
    start_positions = points[0]
    worst, worst_joint = 0.0, ""
    for joint_index, name in enumerate(msg.joint_names):
        if joint_index >= len(start_positions):
            continue
        start = start_positions[joint_index]
        for positions in points[1:]:
            if joint_index >= len(positions):
                continue
            delta = abs(float(positions[joint_index]) - start)
            if delta > worst:
                worst, worst_joint = delta, name
    return worst, worst_joint


def max_state_deviation(
    actual: Mapping[str, float],
    names: Sequence[str],
    expected: Sequence[float],
) -> tuple[float, str]:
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


@dataclass(frozen=True)
class SegmentLimits:
    """Limits applied to one already-selected arm segment."""

    max_velocity_rad_s: float
    max_duration_s: float
    start_tolerance_rad: float
    max_excursion_rad: float

    def validate(self) -> None:
        values = (
            self.max_velocity_rad_s,
            self.max_duration_s,
            self.start_tolerance_rad,
            self.max_excursion_rad,
        )
        if any(float(v) <= 0.0 for v in values):
            raise ValueError("segment limits must all be > 0")


def validate_arm_segment(
    msg,
    measured: Mapping[str, float],
    limits: SegmentLimits,
    *,
    label: str = "segment",
    dof: int = 29,
    excursion_reference: str = "measured",
) -> dict:
    """Shared admission check for a static or freshly-replanned arm segment.

    ``excursion_reference='measured'`` matches the static runner (distance
    from the last measured pose); ``'start'`` matches the live runner's
    motion statistics (distance from the segment's first point).  Both are
    inclusive of the final point and include the resulting metrics in the
    returned info dictionary.
    """
    limits.validate()
    if excursion_reference not in ("measured", "start"):
        raise ValueError("excursion_reference must be 'measured' or 'start'")
    info = validate_plan(
        msg,
        measured,
        dof=dof,
        max_velocity=limits.max_velocity_rad_s,
        max_duration=limits.max_duration_s,
        start_tolerance=limits.start_tolerance_rad,
    )
    if excursion_reference == "measured":
        excursion, excursion_joint = excursion_vs_measured(msg, measured)
    else:
        excursion, excursion_joint = excursion_from_start(msg)
    info = dict(info)
    info.update(
        excursion_rad=float(excursion),
        excursion_joint=excursion_joint,
    )
    if excursion > limits.max_excursion_rad:
        raise PlanRejected(
            f"{label} would move {excursion:.3f} rad ({excursion_joint}), over "
            f"the {limits.max_excursion_rad:.3f} rad local limit"
        )
    return info
