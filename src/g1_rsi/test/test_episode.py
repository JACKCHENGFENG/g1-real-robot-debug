"""Tests for Episode v1 export/validation/index (pure offline)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from g1_rsi import episode as ep
from g1_rsi import taxonomy


def test_export_episode_from_synthetic_run(synthetic_run, tmp_path):
    episode = ep.export_episode(
        synthetic_run["run_dir"],
        log_path=synthetic_run["log_path"],
        annotations=synthetic_run["annotation"],
        incident_ids=["I-45"],
        workspace=tmp_path,
    )
    assert episode["schema_version"] == 1
    assert episode["kind"] == "rsi_episode"
    assert episode["episode_id"] == synthetic_run["run_id"]
    assert episode["plan"]["pre_grasp_height_m"] == 0.25
    # Stage durations must sum their segments, not take the last local t.
    assert episode["plan"]["approach"]["duration_s"] == pytest.approx(5.5)
    assert episode["plan"]["descent"]["duration_s"] == pytest.approx(3.2)
    assert episode["outcome"]["success"] is False
    assert episode["outcome"]["stage_reached"] == "descent"
    assert episode["outcome"]["failure_stage"] == "descent"
    classes = episode["outcome"]["failure_classes"]
    assert "motion_guard_live_scene" in classes
    assert "perception_outlier" in classes
    assert "recovery_failed" in classes
    assert "thermal_stop" in classes
    assert "thermal_risk" in classes
    # 114 C from the operator annotation overrides the 96 C health warning.
    assert episode["metrics"]["peak_winding_c"] == pytest.approx(114.0)
    assert episode["metrics"]["j22_winding_peak_c"] == pytest.approx(114.0)
    assert episode["metrics"]["peak_casing_c"] is None
    assert episode["metrics"]["recovery_attempts"] == 2
    assert episode["recovery"]["manual_recovery"]["result"] == "success"
    assert episode["recovery"]["outcome"] == "left_engaged"
    assert episode["action_ledger"][-1]["state"] == "failed"
    assert episode["metrics"]["arm_segments"] == 4
    assert episode["metrics"]["arm_failed"] == 1
    assert episode["metrics"]["arm_succeeded"] == 3
    assert episode["metrics"]["live_scene_samples"] == 2
    assert episode["metrics"]["live_scene_max_table_angle_deg"] == pytest.approx(2.98)
    assert episode["metrics"]["fallback_uses"] == 1
    assert episode["metrics"]["error_codes"] == {"0": 1, "-5": 1}
    assert episode["evidence"]["logs"] == [str(synthetic_run["log_path"].relative_to(tmp_path))]
    assert "continuous_telemetry_stream" in episode["missing"]
    # The annotated 114 C and the events 96 C both carried through; no 95 C
    # log warning may lower the maximum.
    assert max(
        obs["temperature_c"]
        for obs in episode["telemetry"]["temperature_observations"]
    ) == pytest.approx(96.0)
    assert ep.validate_episode(episode)["valid"] is True


def test_export_old_run_without_live_session_or_predescent(tmp_path):
    run_dir = tmp_path / "old_run"
    run_dir.mkdir()
    (run_dir / "run.json").write_text(json.dumps({
        "run_id": "old", "kind": "grasp_execute", "argv": [],
        "started_at": "2026-12-18T11:00:00+00:00",
    }), encoding="utf-8")
    (run_dir / "events.jsonl").write_text("\n".join(json.dumps(e) for e in [
        {"seq": 1, "ts": "2026-12-18T11:00:01+00:00", "event": "execute_failed",
         "error": "stale: no /lowstate for 1.0 s"},
        {"seq": 2, "ts": "2026-12-18T11:00:02+00:00", "event": "run_finished",
         "status": "failed"},
    ]) + "\n", encoding="utf-8")
    episode = ep.export_episode(run_dir, workspace=tmp_path)
    assert episode["outcome"]["failure_stage"] == "startup"
    assert episode["outcome"]["success"] is False
    assert "sensor_stale" in episode["outcome"]["failure_classes"]
    assert episode["recovery"]["outcome"] is None
    assert "predescent_diagnostics" in episode["missing"]
    assert ep.validate_episode(episode)["valid"] is True


def test_parse_log_telemetry_is_narrow_but_complete():
    text = "\n".join([
        "live scene (q_pre pre-plan): table d=4.8mm/2.03deg, bottle dxy=14.8mm, axis_source=orange_cap",
        "live scene (descent pre-plan): table d=0.7mm/2.98deg, bottle dxy=7.4mm, axis_source=orange_cap",
        "live target correction (descent): xy=(-5.0, +5.5) mm, dz=+20.4 mm, table tilt=2.86 deg; target [+0.4, -0.06, +0.08]",
        "WARNING: right_shoulder_pitch_joint (index 22) winding temperature 93 C >= winding warn 85 C (sensors 57/93)",
        "WARNING: right_shoulder_pitch_joint (index 22) casing temperature 58 C >= casing warn 70 C (sensors 58/58)",
        "  SAFETY STOP (arm_health): temperature: right_shoulder_pitch_joint (index 22) winding temperature 95 C >= winding stop 95 C (sensors 60/95)",
        "  action result error_code=0",
        "  action result error_code=-5",
        "  action result error_code=0",
        "  WARNING: q_pre: GOAL_TOLERANCE_VIOLATED (-5) but measured arm is 51.2 mrad ...",
        "  live scene (descent pre-plan): orange-cap anchor missing; using last valid orange_cap bottle from 7.49s ago with the current table (bounded grace 20.0s)",
        "approach complete: 6 arm segment(s), 41.1s wall; right max 86 C / left max 50 C; right rest deviation 2028.6 mrad",
    ])
    parsed = ep.parse_log_telemetry(text)
    assert parsed["peak_winding_c"] == pytest.approx(95.0)
    assert parsed["peak_casing_c"] == pytest.approx(58.0)
    assert parsed["per_joint_winding_peak_c"]["right_shoulder_pitch_joint"] == pytest.approx(95.0)
    assert parsed["live_scene_max"]["count"] == 2
    assert parsed["live_scene_max"]["max_bottle_xy_mm"] == pytest.approx(14.8)
    assert parsed["live_scene_max"]["max_table_angle_deg"] == pytest.approx(2.98)
    assert parsed["target_corrections"][0]["delta_xy_mm"] == [-5.0, 5.5]
    assert parsed["error_codes"] == {"0": 2, "-5": 1}
    assert parsed["goal_tolerance_warnings"] == 1
    assert parsed["fallback_uses"] == 1
    assert parsed["safety_stops"][0]["kind"] == "arm_health"
    assert parsed["approach_complete"]["segments"] == 6
    assert parsed["failures"] == []


def test_taxonomy_stage_and_config_helpers():
    actions = [
        {"kind": "arm", "label": "approach checkpoint 1/5", "state": "succeeded"},
        {"kind": "arm", "label": "q_pre", "state": "succeeded"},
        {"kind": "hand", "label": "right hand open", "state": "succeeded"},
        {"kind": "arm", "label": "descent", "state": "failed"},
    ]
    stage, failure, label = taxonomy.classify_stage(
        actions, failed_reason="descent stopped", success=False
    )
    assert stage == "hand_open"
    assert failure == "descent"
    assert label == "descent"
    stage, failure, _ = taxonomy.classify_stage(actions, success=True)
    assert stage == "grasp_close"
    assert failure is None
    config = taxonomy.extract_config([
        "execute", "--yes", "--checkpoint-tolerance", "0.08",
        "--live-scene-anchor-grace-s", "20.0", "--live-target-correction",
    ])
    assert config == {
        "yes": True,
        "checkpoint_tolerance": 0.08,
        "live_scene_anchor_grace_s": 20.0,
        "live_target_correction": True,
    }
    classes = taxonomy.classify_failure_text(
        "descent stopped by motion guard (live_scene): live bottle centre differs by 30.1 mm"
    )
    assert "motion_guard_live_scene" in classes
    assert "perception_outlier" in classes
    assert "table_guard" in taxonomy.classify_failure_text(
        "forward approach_table_guard x_min 0.34 does not cover measured table edge"
    )


def test_write_load_index_and_validation(tmp_path, synthetic_run):
    episodes = []
    for index in range(2):
        run = json.loads(json.dumps({
            "run_id": f"run-{index}",
        }))
        run_dir = tmp_path / f"run-{index}"
        run_dir.mkdir()
        (run_dir / "run.json").write_text(json.dumps({
            "run_id": f"run-{index}", "kind": "grasp_execute", "argv": [],
            "started_at": "2026-12-19T08:00:00+00:00",
        }), encoding="utf-8")
        (run_dir / "events.jsonl").write_text(json.dumps({
            "seq": 1, "ts": "2026-12-19T08:00:02+00:00",
            "event": "run_finished", "status": "failed",
        }) + "\n", encoding="utf-8")
        episode = ep.export_episode(run_dir, workspace=tmp_path)
        path = ep.write_episode(episode, tmp_path / "episodes" / f"run-{index}.json")
        loaded = ep.load_episode(path)
        assert loaded["episode_id"] == f"run-{index}"
        episodes.append(loaded)
    index = ep.build_index(tmp_path / "episodes", workspace=tmp_path)
    assert index["count"] == 2
    assert index["success_count"] == 0
    assert len(index["entries"]) == 2
    assert (tmp_path / "episodes" / "index.json").is_file()

    bad = dict(episodes[0])
    bad["schema_version"] = 2
    with pytest.raises(ep.EpisodeError, match="schema_version"):
        ep.validate_episode(bad)
    bad2 = dict(episodes[0])
    bad2["outcome"] = {"success": "yes", "failure_classes": []}
    with pytest.raises(ep.EpisodeError):
        ep.validate_episode(bad2)
