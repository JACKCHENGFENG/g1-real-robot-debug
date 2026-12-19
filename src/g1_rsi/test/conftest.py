"""Shared synthetic run/episode fixtures for g1_rsi tests (no robot, no ROS)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

WS = Path(__file__).resolve().parents[3]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))


@pytest.fixture
def synthetic_run(tmp_path):
    """A small but realistic failed-descent run directory + stdout log."""
    run_id = "20261219T000000Z-grasp_execute-1-abc123"
    run_dir = tmp_path / "runs" / run_id
    run_dir.mkdir(parents=True)
    (run_dir / "run.json").write_text(json.dumps({
        "schema_version": 1,
        "run_id": run_id,
        "started_at": "2026-12-19T08:00:00.000+00:00",
        "kind": "grasp_execute",
        "plan_artifact_id": "plan-sha",
        "scene_artifact_id": "scene-sha",
        "safety_profile": {"name": "real_default", "sha256": "safety-sha"},
        "argv": [
            "tools/grasp_session.py", "execute", "--yes",
            "--handover-rest-tolerance", "0.16", "--gravity-waist",
            "--live-target-correction", "--live-table-angle-tol-deg", "4.0",
            "--live-scene-anchor-grace-s", "20.0", "--checkpoint-tolerance", "0.08",
        ],
    }), encoding="utf-8")
    events = [
        {"seq": 1, "ts": "2026-12-19T08:00:00.100+00:00", "event": "execute_authorized",
         "services": {"ai_sport": 0, "g1_arm_example": 1, "video_hub_pc4": 1}},
        {"seq": 2, "ts": "2026-12-19T08:00:00.200+00:00", "event": "arm_health_prestart",
         "healthy": True, "summary": {
             "left": {"max_temperature_c": 50.0},
             "right": {"max_temperature_c": 56.0},
         }},
        {"seq": 3, "ts": "2026-12-19T08:00:02.000+00:00", "event": "stack_started"},
        {"seq": 4, "ts": "2026-12-19T08:00:03.000+00:00", "event": "selfcheck_passed",
         "joint": "right_elbow_joint", "delta_rad": -0.1},
        {"seq": 5, "ts": "2026-12-19T08:01:05.000+00:00", "event": "live_session_recorded",
         "phase": "holding", "actions": []},
        {"seq": 6, "ts": "2026-12-19T08:01:05.010+00:00", "event": "execute_failed",
         "error": "command failed (exit 1): ros2 run g1_moveit run_live_grasp ..."},
        {"seq": 7, "ts": "2026-12-19T08:01:07.000+00:00", "event": "failure_recovery",
         "outcome": "left_engaged", "detail": {
             "outcome": "left_engaged",
             "status": "left_engaged",
             "power_off_required": False,
             "warnings": ["right_shoulder_pitch_joint (index 22) winding temperature 96 C >= winding warn 85 C (sensors 61/96)"],
             "health_after": {"warnings": ["right_shoulder_pitch_joint (index 22) winding temperature 96 C >= winding warn 85 C (sensors 61/96)"]},
             "return": {"returncode": 1, "ok": False, "duration_s": 19.5, "timed_out": False},
             "return_attempts": [
                 {"attempt": 1, "return": {"ok": False}, "post_action": "left_engaged"},
                 {"attempt": 2, "return": {"ok": False}, "post_action": "left_engaged"},
             ],
             "operator_message": "ACTION REQUIRED",
         }},
        {"seq": 8, "ts": "2026-12-19T08:01:08.000+00:00", "event": "run_finished",
         "status": "failed", "return_code": 1},
    ]
    (run_dir / "events.jsonl").write_text(
        "\n".join(json.dumps(e) for e in events) + "\n", encoding="utf-8"
    )
    actions = [
        {"sequence": 1, "kind": "arm", "label": "approach checkpoint 1/5",
         "state": "succeeded", "detail": None, "started_at": 100.0, "finished_at": 103.2},
        {"sequence": 2, "kind": "arm", "label": "q_pre",
         "state": "succeeded", "detail": None, "started_at": 104.0, "finished_at": 112.0},
        {"sequence": 3, "kind": "hand", "label": "right hand open",
         "state": "succeeded", "detail": None, "started_at": 112.1, "finished_at": 113.5},
        {"sequence": 4, "kind": "arm", "label": "descent",
         "state": "succeeded", "detail": None, "started_at": 114.0, "finished_at": 117.3},
        {"sequence": 5, "kind": "arm", "label": "descent",
         "state": "failed",
         "detail": "LiveGraspError: descent stopped by motion guard (live_scene): live bottle centre differs by 30.1 mm (limit 20.0)",
         "started_at": 118.0, "finished_at": 121.3},
    ]
    (run_dir / "live_session.json").write_text(json.dumps({
        "phase": "holding", "attached": True, "success": False,
        "failed_reason": "LiveGraspError: descent stopped by motion guard (live_scene): live bottle centre differs by 30.1 mm (limit 20.0)",
        "actions": actions,
    }), encoding="utf-8")
    plan = {
        "artifact_id": "plan-sha",
        "created_at": "2026-12-19T07:59:00+00:00",
        "target": {
            "pre_grasp_height_above_grasp_m": 0.25,
            "q_pre": [0.1] * 7,
            "q_g": [0.2] * 7,
            "grasp_link_position_pelvis": [0.42, -0.07, 0.06],
        },
        "scene": {
            "measured_at": "2026-12-19T07:58:00+00:00",
            "table": {"plane_normal": [0, 0, 1], "plane_offset": -0.063},
            "bottle": {"axis_base_xy": [0.428, -0.025], "axis_source": "orange_cap"},
        },
        "table_guard": {"top_margin_m": 0.02, "x_min": 0.3398},
        "approach_table_guard": {"top_margin_m": 0.2, "x_min": 0.3398},
        "stages": [
            {"name": "approach_closed", "segments": [
                {"name": "a1", "points": [{"t": 0.0, "q": [0.1] * 7}, {"t": 3.0, "q": [0.2] * 7}]},
                {"name": "a2", "points": [{"t": 0.0, "q": [0.2] * 7}, {"t": 2.5, "q": [0.3] * 7}]},
            ]},
            {"name": "descend_open", "segments": [
                {"name": "d1", "points": [{"t": 0.0, "q": [0.3] * 7}, {"t": 3.2, "q": [0.4] * 7}]},
            ]},
        ],
    }
    (run_dir / "plan.json").write_text(json.dumps(plan), encoding="utf-8")
    (run_dir / "scene.json").write_text(json.dumps({
        "artifact_id": "scene-sha", "measured_at": "2026-12-19T07:58:00+00:00",
        "bottle": {"axis_base_xy": [0.428, -0.025], "axis_source": "orange_cap"},
    }), encoding="utf-8")
    (run_dir / "preview.json").write_text(json.dumps({"plan_artifact_id": "plan-sha"}), encoding="utf-8")
    log_path = tmp_path / "run_live.log"
    log_path.write_text("\n".join([
        "live scene (startup): table d=0.2mm/0.12deg, bottle dxy=1.0mm, axis_source=orange_cap",
        "live scene (descent pre-plan): table d=0.7mm/2.98deg, bottle dxy=7.4mm, axis_source=orange_cap",
        "live target correction (descent): xy=(-5.0, +5.5) mm, dz=+20.4 mm, table tilt=2.86 deg; target [+0.4171, -0.0661, +0.0842]",
        "WARNING: right_shoulder_pitch_joint (index 22) winding temperature 95 C >= winding warn 85 C (sensors 57/95)",
        "SAFETY STOP (live_scene): live bottle centre differs by 30.1 mm (limit 20.0)",
        "LIVE GRASP FAILED: LiveGraspError: descent stopped by motion guard (live_scene): live bottle centre differs by 30.1 mm (limit 20.0)",
        "  action result error_code=0",
        "  action result error_code=-5",
        "  live scene (descent pre-plan): orange-cap anchor missing; using last valid orange_cap bottle from 7.49s ago with the current table (bounded grace 20.0s)",
    ]) + "\n", encoding="utf-8")
    annotation = {
        "incident_ids": ["I-45"],
        "manual_recovery": {
            "script": "scripts/return_right_arm.sh", "result": "success",
            "rest_deviation_rad": 0.0125, "log": "log/g1_agent/return.log",
        },
        "operator_observations": {"j22_peak_winding_c": 114.0},
    }
    return {
        "run_dir": run_dir,
        "run_id": run_id,
        "log_path": log_path,
        "annotation": annotation,
    }
