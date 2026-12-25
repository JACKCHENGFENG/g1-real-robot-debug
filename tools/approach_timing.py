#!/usr/bin/env python3
"""Offline approach-phase timing breakdown and checkpoint probe (P1.5).

The real grasp's approach takes ~59 s wall (I-63/I-66).  Before proposing any
change to the live runner, this tool makes the time account explicit from a
recorded ``grasp_execute`` log:

* motion time = sum of the executed arm segment durations (bounded below by
  the 0.15 rad/s slew limit and the <=0.45 rad per-piece excursion guard);
* gate overhead = approach wall - motion time (per-piece live RGB-D refresh,
  OMPL replan holds, start/health checks, executor settling).

It also reads a staged plan JSON and reports the checkpoint geometry of the
three checkpoint strategies the runner supports (saved / forward-stage /
direct): checkpoint count and the <=0.45 rad piece lower bound implied by the
saved trajectory.  This is a *geometric* lower bound, not an OMPL replay: it
cannot predict wall time, and it never relaxes a guard or touches a robot.

Usage::

    python3 tools/approach_timing.py --log <grasp_execute.log> \\
        [--plan <moveit_plan_staged.json>] [--json]
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence

WS = Path(__file__).resolve().parent.parent
SCHEMA_VERSION = 1

# Slew / excursion guards from the real executor (AGENTS.md hard rules 2 & 8).
SLEW_RAD_S = 0.15
MAX_PIECE_EXCURSION_RAD = 0.45

_ARM_SEGMENT = re.compile(
    r"^\s+arm (?P<label>.*?): (?P<points>\d+) points, "
    r"(?P<duration>[0-9.]+)s, start_dev [0-9.]+ mrad, "
    r"excursion (?P<excursion>[0-9.]+) rad"
)
_APPROACH_COMPLETE = re.compile(
    r"^\s+approach complete: (?P<segments>\d+) arm segment\(s\), "
    r"(?P<wall>[0-9.]+)s wall"
)
_CHECKPOINTS = re.compile(
    r"^approach checkpoints: (?P<saved>\d+) saved -> "
    r"(?P<active>\d+) [\w-]+ checkpoints"
)
_PLANNED_PIECE = re.compile(
    r"^\s+planned (?P<label>.*?) at [0-9.]+ mm guard: "
    r"(?P<points>\d+) points -> (?P<pieces>\d+) piece\(s\)"
)
_REUSED_PIECE = re.compile(
    r"^\s+reusing (?P<label>.*?) piece \d+/\d+ from the same plan"
)
_SCENE_REFRESH = re.compile(r"^\s+live scene \((?P<label>.*?)\)")
_MOTION_GUARD = re.compile(
    r"^\s+motion guard peaks: tracking (?P<tracking>[0-9.]+) rad.*?"
    r"speed (?P<speed>[0-9.]+) rad/s, max\|tau\| (?P<tau>[0-9.]+) N\*m"
)


def _max_abs_diff(a: Sequence[float], b: Sequence[float]) -> float:
    if len(a) != len(b) or not a:
        raise ValueError("q vectors differ in length or are empty")
    return max(abs(float(x) - float(y)) for x, y in zip(a, b))


def parse_execute_log(text: str) -> Dict[str, Any]:
    """Parse a real ``grasp_execute`` log up to ``approach complete``.

    Returns per-segment motion time, source (planned OMPL hold vs reused
    piece), scene refresh count, and the reported approach wall time.
    """
    segments: List[Dict[str, Any]] = []
    scene_refresh_labels: List[str] = []
    approach_wall_s: Optional[float] = None
    reported_segments: Optional[int] = None
    saved_checkpoints: Optional[int] = None
    active_checkpoints: Optional[int] = None
    planned_count = 0
    reused_count = 0
    pending_source: Optional[str] = None
    pending_guard: Optional[float] = None
    pending_pieces: Optional[int] = None
    pending_tracking: Optional[float] = None

    for raw in text.splitlines():
        line = raw.rstrip("\r\n")
        m = _APPROACH_COMPLETE.match(line)
        if m:
            reported_segments = int(m.group("segments"))
            approach_wall_s = float(m.group("wall"))
            break
        m = _CHECKPOINTS.match(line)
        if m:
            saved_checkpoints = int(m.group("saved"))
            active_checkpoints = int(m.group("active"))
            continue
        m = _PLANNED_PIECE.match(line)
        if m:
            pending_source = "planned"
            pending_guard = None
            pending_pieces = int(m.group("pieces"))
            planned_count += 1
            continue
        m = _REUSED_PIECE.match(line)
        if m:
            pending_source = "reused"
            pending_guard = None
            pending_pieces = None
            reused_count += 1
            continue
        m = _SCENE_REFRESH.match(line)
        if m:
            scene_refresh_labels.append(m.group("label").strip())
            continue
        m = _ARM_SEGMENT.match(line)
        if m:
            segments.append({
                "label": m.group("label").strip(),
                "points": int(m.group("points")),
                "duration_s": float(m.group("duration")),
                "excursion_rad": float(m.group("excursion")),
                "source": pending_source or "unknown",
                "planned_pieces": pending_pieces,
                "guard_mm": pending_guard,
            })
            pending_source = None
            pending_pieces = None
            pending_guard = None
            continue
        m = _MOTION_GUARD.match(line)
        if m and segments:
            segments[-1]["tracking_rad"] = float(m.group("tracking"))
            segments[-1]["speed_rad_s"] = float(m.group("speed"))
            segments[-1]["max_tau_nm"] = float(m.group("tau"))

    motion_s = round(sum(s["duration_s"] for s in segments), 3)
    overhead_s = (
        round(approach_wall_s - motion_s, 3)
        if approach_wall_s is not None else None
    )
    # A single piece cannot be shorter than excursion / slew, so the sum over
    # executed pieces is a hard motion lower bound under the current guards.
    motion_floor_s = round(
        sum(s["excursion_rad"] / SLEW_RAD_S for s in segments), 3
    )
    return {
        "schema_version": SCHEMA_VERSION,
        "kind": "approach_timing",
        "approach_wall_s": approach_wall_s,
        "reported_segments": reported_segments,
        "saved_checkpoints": saved_checkpoints,
        "active_checkpoints": active_checkpoints,
        "segments": segments,
        "segment_count": len(segments),
        "motion_s": motion_s,
        "motion_floor_s": motion_floor_s,
        "gate_overhead_s": overhead_s,
        "motion_share": (
            round(motion_s / approach_wall_s, 4)
            if approach_wall_s else None
        ),
        "planned_holds": planned_count,
        "reused_pieces": reused_count,
        "scene_refreshes": len(scene_refresh_labels),
        "scene_refresh_labels": scene_refresh_labels,
    }


def _approach_points(plan: Mapping[str, Any]) -> List[Sequence[float]]:
    """Ordered 7-joint q points of the saved approach_closed trajectory."""
    stages = list(plan.get("stages") or [])
    if not stages or stages[0].get("name") != "approach_closed":
        raise ValueError("plan has no approach_closed first stage")
    points: List[Sequence[float]] = []
    for segment in stages[0].get("segments") or []:
        for point in segment.get("points") or []:
            q = point.get("q")
            if isinstance(q, Sequence) and len(q) == 7:
                points.append([float(v) for v in q])
    return points


def _nearest_point(q: Sequence[float], points: Sequence[Sequence[float]]) -> int:
    return min(
        range(len(points)),
        key=lambda i: _max_abs_diff(q, points[i]),
    )


def _pieces_lower_bound(
    points: Sequence[Sequence[float]],
    start_index: int,
    end_index: int,
) -> int:
    """Minimum number of <=0.45 rad pieces to bridge two trajectory indices.

    Uses the endpoint max-abs joint difference (the same metric the executor's
    ``max_excursion`` guard uses) as a conservative lower bound on pieces.
    """
    if end_index <= start_index:
        return 0
    span = _max_abs_diff(points[start_index], points[end_index])
    return max(1, math.ceil(span / MAX_PIECE_EXCURSION_RAD - 1e-9))


def checkpoint_strategy_bounds(plan: Mapping[str, Any]) -> Dict[str, Any]:
    """Compare the three checkpoint strategies geometrically on a saved plan.

    ``saved`` uses the approach segment endpoints; ``forward-stage`` uses the
    plan's forward staging poses plus q_pre; ``direct`` uses q_pre alone.  The
    piece counts are lower bounds on the <=0.45 rad slicing of a *perfect*
    monotone path along the saved trajectory; real OMPL replans can need more.
    """
    target = plan.get("target") or {}
    q_pre = target.get("q_pre")
    if not isinstance(q_pre, Sequence) or len(q_pre) != 7:
        raise ValueError("plan target has no 7-joint q_pre")
    points = _approach_points(plan)
    if len(points) < 2:
        raise ValueError("plan approach_closed has no trajectory points")

    saved: List[List[float]] = []
    for segment in (plan["stages"][0].get("segments") or []):
        end_q = segment.get("end_q")
        if isinstance(end_q, Sequence) and len(end_q) == 7:
            saved.append([float(v) for v in end_q])
    if not saved or _max_abs_diff(saved[-1], q_pre) > 0.05:
        saved = saved[:-1] + [[float(v) for v in q_pre]]

    forward = [
        [float(v) for v in q]
        for q in (target.get("forward_stage_q") or [])
        if isinstance(q, Sequence) and len(q) == 7
    ]
    forward.append([float(v) for v in q_pre])

    strategies = {
        "saved": saved,
        "forward-stage": forward,
        "direct": [[float(v) for v in q_pre]],
    }
    result: Dict[str, Any] = {}
    for name, checkpoints in strategies.items():
        indices = [0] + [_nearest_point(q, points) for q in checkpoints]
        # Ensure monotonic indices along the saved trajectory.
        for i in range(1, len(indices)):
            indices[i] = max(indices[i], indices[i - 1])
        bounds = [
            _pieces_lower_bound(points, indices[i - 1], indices[i])
            for i in range(1, len(indices))
        ]
        result[name] = {
            "checkpoints": len(checkpoints),
            "piece_lower_bound": sum(bounds),
            "pieces_per_checkpoint": bounds,
            "ompl_replan_holds": len(checkpoints),
            "scene_refreshes_lower_bound": sum(bounds),
        }
    return {
        "schema_version": SCHEMA_VERSION,
        "kind": "checkpoint_strategy_bounds",
        "approach_trajectory_points": len(points),
        "slew_rad_s": SLEW_RAD_S,
        "max_piece_excursion_rad": MAX_PIECE_EXCURSION_RAD,
        "strategies": result,
        "notes": [
            "geometric lower bound on <=0.45 rad pieces, not an OMPL replay; "
            "guard detours make real piece counts higher (especially direct)",
            "reducing checkpoints removes OMPL replan holds but lengthens "
            "each live leg, which can change the IK branch (I-62)",
        ],
    }


def format_report(timing: Optional[Dict[str, Any]],
                  bounds: Optional[Dict[str, Any]]) -> str:
    lines: List[str] = []
    if timing:
        lines.append("=== approach timing breakdown ===")
        wall = timing["approach_wall_s"]
        motion = timing["motion_s"]
        overhead = timing["gate_overhead_s"]
        lines.append(f"approach wall      : {wall:.2f} s"
                     if wall is not None else "approach wall      : n/a")
        lines.append(f"motion (executed)  : {motion:.2f} s "
                     f"({timing['segment_count']} piece(s))")
        lines.append(f"motion floor       : {timing['motion_floor_s']:.2f} s "
                     f"(sum excursion / {SLEW_RAD_S} rad/s)")
        lines.append(f"gate overhead      : {overhead:.2f} s"
                     if overhead is not None else "gate overhead      : n/a")
        lines.append(f"checkpoints        : {timing['saved_checkpoints']} saved "
                     f"-> {timing['active_checkpoints']} active")
        lines.append(f"planned OMPL holds : {timing['planned_holds']}")
        lines.append(f"reused pieces      : {timing['reused_pieces']}")
        lines.append(f"live scene refresh : {timing['scene_refreshes']}")
        lines.append("per piece:")
        for idx, seg in enumerate(timing["segments"], start=1):
            lines.append(
                f"  {idx:2d}. {seg['label'][:40]:40s} "
                f"{seg['duration_s']:5.2f}s "
                f"exc {seg['excursion_rad']:.3f} rad "
                f"[{seg['source']}]"
            )
    if bounds:
        lines.append("=== checkpoint strategy (geometric lower bound) ===")
        for name, item in bounds["strategies"].items():
            lines.append(
                f"  {name:14s}: {item['checkpoints']:2d} checkpoint(s), "
                f">={item['piece_lower_bound']:2d} piece(s) "
                f"(OMPL holds {item['ompl_replan_holds']})"
            )
        lines.append("notes: " + " ".join(bounds["notes"]))
    if timing and timing["gate_overhead_s"] is not None:
        lines.append("=== compression verdict ===")
        lines.append(
            f"motion is >= {timing['motion_floor_s']:.1f} s under the "
            "0.15 rad/s slew guard; the remaining "
            f"~{timing['gate_overhead_s']:.1f} s is live-scene / OMPL "
            "safety gates. Cutting checkpoints trades gate holds for longer "
            "live legs and IK-branch risk (I-62); do not change the live "
            "runner without a real-robot retest."
        )
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, help="grasp_execute log to parse")
    parser.add_argument("--plan", type=Path, help="staged plan JSON to probe")
    parser.add_argument("--json", action="store_true", help="emit JSON")
    args = parser.parse_args(argv)
    if not args.log and not args.plan:
        parser.error("provide --log and/or --plan")
    timing = None
    bounds = None
    if args.log:
        timing = parse_execute_log(args.log.read_text(encoding="utf-8"))
    if args.plan:
        bounds = checkpoint_strategy_bounds(
            json.loads(args.plan.read_text(encoding="utf-8"))
        )
    if args.json:
        print(json.dumps({"timing": timing, "bounds": bounds},
                         ensure_ascii=False, indent=2))
    else:
        print(format_report(timing, bounds))
    return 0


if __name__ == "__main__":
    sys.exit(main())
