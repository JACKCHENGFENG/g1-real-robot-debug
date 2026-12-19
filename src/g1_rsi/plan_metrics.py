"""Offline plan metrics for P0 scorecards (gravity torque, duration, guards).

This is a *characterisation* helper, not a thermal certification: it uses the
same gravity feed-forward model as the runtime estimator and integrates
``tau**2`` over each planned stage.  Real winding temperature also depends on
ambient, starts, holds and motor efficiency; the episode/thermal model later
calibrates that mapping.  No robot/ROS access is required.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence

WS = Path(__file__).resolve().parents[2]
SCHEMA_VERSION = 1


def _trapz(values: Sequence[float], times: Sequence[float]) -> float:
    if len(values) < 2 or len(times) != len(values):
        return 0.0
    total = 0.0
    for index in range(1, len(values)):
        dt = float(times[index]) - float(times[index - 1])
        if dt <= 0.0:
            continue
        total += 0.5 * (float(values[index]) + float(values[index - 1])) * dt
    return total


def _stage_metrics(
    stage: Mapping[str, Any],
    *,
    full_q_reference: Sequence[float],
    right_arm_names: Sequence[str],
    gravity,
    urdf_names: Sequence[str],
) -> Dict[str, Any]:
    segments = list(stage.get("segments") or [])
    points: List[Mapping[str, Any]] = []
    times: List[float] = []
    offset = 0.0
    for segment in segments:
        seg_points = list(segment.get("points") or [])
        if not seg_points:
            continue
        # Plan segments each start their own t at 0.  Concatenating them for
        # stage KPIs must use cumulative time; otherwise the trapezoid
        # integral sees non-monotonic x and the "duration" is only the last
        # piece (I-50: C40's 4-piece descent reported 0.798 s instead of
        # 10.198 s).
        local = [float(point.get("t") or 0.0) for point in seg_points]
        base = local[0]
        for point, t in zip(seg_points, local):
            points.append(point)
            times.append(offset + (t - base))
        offset = times[-1] if times else offset
    if not points:
        return {"available": False, "segments": len(segments)}
    indices = [urdf_names.index(name) for name in right_arm_names]
    per_joint_tau: Dict[str, List[float]] = {name: [] for name in right_arm_names}
    for point in points:
        q = list(full_q_reference)
        arm_q = point.get("q") or []
        for name, value in zip(right_arm_names, arm_q):
            q[urdf_names.index(name)] = float(value)
        torques = gravity.torques(q)
        for name, index in zip(right_arm_names, indices):
            per_joint_tau[name].append(abs(float(torques.get(index, 0.0))))
    per_joint = []
    for name in right_arm_names:
        values = per_joint_tau[name]
        per_joint.append({
            "joint": name,
            "peak_abs_tau_nm": round(max(values, default=0.0), 3),
            "integral_tau2": round(_trapz([v * v for v in values], times), 1),
        })
    per_joint_sorted = sorted(
        per_joint, key=lambda item: item["integral_tau2"], reverse=True
    )
    by_joint = {item["joint"]: item for item in per_joint}
    duration = round(times[-1] - times[0], 3) if len(times) > 1 else 0.0
    return {
        "available": True,
        "segments": len(segments),
        "points": len(points),
        "duration_s": duration,
        "per_joint": per_joint_sorted,
        "j22_peak_nm": by_joint.get("right_shoulder_pitch_joint", {}).get(
            "peak_abs_tau_nm"
        ),
        "j22_integral_tau2": by_joint.get("right_shoulder_pitch_joint", {}).get(
            "integral_tau2"
        ),
        "j23_peak_nm": by_joint.get("right_shoulder_roll_joint", {}).get(
            "peak_abs_tau_nm"
        ),
        "j23_integral_tau2": by_joint.get("right_shoulder_roll_joint", {}).get(
            "integral_tau2"
        ),
    }


def compute_plan_metrics(
    plan_path: str | Path,
    *,
    workspace: str | Path = WS,
) -> Dict[str, Any]:
    """Compute compact metrics for one staged plan JSON file."""
    ws = Path(workspace).resolve()
    path = Path(plan_path)
    if not path.is_absolute():
        path = (ws / path).resolve()
    if not path.is_file():
        return {
            "schema_version": SCHEMA_VERSION,
            "available": False,
            "plan_path": str(plan_path),
            "error": "plan file not found",
        }
    plan = json.loads(path.read_text(encoding="utf-8"))
    try:
        from g1_core.robot_model import (
            GRAVITY_JOINTS_WITH_WAIST,
            URDF_JOINT_NAMES,
        )
        from g1_moveit.gravity import GravityFeedforward
    except ImportError as exc:
        return {
            "schema_version": SCHEMA_VERSION,
            "available": False,
            "plan_path": str(plan_path),
            "error": f"gravity/robot model import failed: {exc}",
        }
    gravity = GravityFeedforward(joints=GRAVITY_JOINTS_WITH_WAIST)
    start = plan.get("start_state") or {}
    start_names = list(start.get("joint_names") or [])
    start_positions = list(start.get("positions") or [])
    if len(start_names) != len(start_positions) or not start_names:
        return {
            "schema_version": SCHEMA_VERSION,
            "available": False,
            "plan_path": str(plan_path),
            "error": "plan has no valid start_state",
        }
    full_q = [
        float(start_positions[start_names.index(name)])
        if name in start_names else 0.0
        for name in URDF_JOINT_NAMES
    ]
    right_arm_names = list(plan.get("joint_names") or URDF_JOINT_NAMES[22:29])
    stages = list(plan.get("stages") or [])
    by_stage: Dict[str, Any] = {}
    for stage in stages:
        name = str(stage.get("name") or "stage")
        by_stage[name] = _stage_metrics(
            stage,
            full_q_reference=full_q,
            right_arm_names=right_arm_names,
            gravity=gravity,
            urdf_names=URDF_JOINT_NAMES,
        )
    target = plan.get("target") if isinstance(plan.get("target"), Mapping) else {}
    scene = plan.get("scene") if isinstance(plan.get("scene"), Mapping) else {}
    approach = by_stage.get("approach_closed", {"available": False})
    descent = by_stage.get("descend_open", {"available": False})
    return {
        "schema_version": SCHEMA_VERSION,
        "kind": "plan_metrics",
        "available": True,
        "plan_path": str(path),
        "artifact_id": plan.get("artifact_id"),
        "created_at": plan.get("created_at"),
        "pre_grasp_height_m": target.get("pre_grasp_height_above_grasp_m"),
        "target_grasp_position": target.get("grasp_link_position_pelvis"),
        "q_pre": target.get("q_pre"),
        "bottle_xy": (scene.get("bottle") or {}).get("axis_base_xy"),
        "approach": approach,
        "descent": descent,
        "j22_approach_integral_tau2": approach.get("j22_integral_tau2"),
        "j23_approach_integral_tau2": approach.get("j23_integral_tau2"),
        "j22_descent_integral_tau2": descent.get("j22_integral_tau2"),
        "j22_peak_nm": max(
            float(approach.get("j22_peak_nm") or 0.0),
            float(descent.get("j22_peak_nm") or 0.0),
        ),
        "j23_peak_nm": max(
            float(approach.get("j23_peak_nm") or 0.0),
            float(descent.get("j23_peak_nm") or 0.0),
        ),
        "notes": [
            "gravity torque is the runtime estimator model, not a measured "
            "winding temperature; use episode calibration + real telemetry",
        ],
    }
