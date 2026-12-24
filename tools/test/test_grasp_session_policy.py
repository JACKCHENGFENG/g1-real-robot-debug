"""Offline tests for PolicyBundle -> grasp_session execute flag mapping."""

from __future__ import annotations

import json
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import grasp_session as gs  # noqa: E402


def _exec_args(*extra):
    return gs.build_parser().parse_args(["execute", "--yes", *extra])


def test_forward_stage_checkpoints_is_an_opt_in_execute_flag():
    assert _exec_args().forward_stage_checkpoints is False
    assert _exec_args().direct_approach is False
    assert _exec_args("--forward-stage-checkpoints").forward_stage_checkpoints is True


def test_scene_timeout_override_is_optional_and_bounded():
    assert _exec_args().scene_timeout is None
    assert _exec_args("--scene-timeout", "12").scene_timeout == 12.0
    assert gs.validate_scene_timeout(None) is None
    assert gs.validate_scene_timeout(10.5) == 10.5
    for bad in (1.9, 30.1, float("nan"), float("inf")):
        try:
            gs.validate_scene_timeout(bad)
        except gs.SessionError as exc:
            assert "--scene-timeout must be in [2, 30] s" in str(exc)
        else:  # pragma: no cover
            raise AssertionError(f"scene timeout {bad!r} must be rejected")


def test_close_thumb_delay_is_optional_and_bounded():
    assert _exec_args().close_thumb_delay is None
    assert _exec_args("--close-thumb-delay", "0.8").close_thumb_delay == 0.8
    assert gs.validate_close_thumb_delay(None) == 0.0
    assert gs.validate_close_thumb_delay(0.8) == 0.8
    for bad in (-0.1, 2.1, float("nan"), float("inf")):
        try:
            gs.validate_close_thumb_delay(bad)
        except gs.SessionError as exc:
            assert "--close-thumb-delay must be in [0, 2.0] s" in str(exc)
        else:  # pragma: no cover
            raise AssertionError(f"thumb delay {bad!r} must be rejected")


def test_close_thumb_delay_launch_argument_keeps_a_decimal_point():
    """I-64: ROS 2 rejects -p close_thumb_delay:=1 as an INTEGER override."""
    assert (
        gs.close_thumb_delay_launch_arg(1.0)
        == "hand_close_thumb_delay:=1.000"
    )
    assert (
        gs.close_thumb_delay_launch_arg(0.004)
        == "hand_close_thumb_delay:=0.004"
    )


def test_prepare_accepts_close_thumb_delay_for_sim_verify():
    """I-64: prepare records/rehearses the same staged close as execute."""
    default = gs.build_parser().parse_args(["prepare"])
    assert default.close_thumb_delay is None
    assert (
        gs.build_parser()
        .parse_args(["prepare", "--close-thumb-delay", "1.0"])
        .close_thumb_delay
        == 1.0
    )


def test_preview_records_the_staged_close_delay(tmp_path, monkeypatch):
    """I-64: execute can inherit the delay that prepare rehearsed."""
    plan_file = tmp_path / "plan.json"
    scene_file = tmp_path / "scene.json"
    preview_file = tmp_path / "preview.json"
    plan = {"target": {}, "table_guard": {}, "approach_table_guard": {}}
    scene = {"bottle": {"axis_base_xy": [0.38, 0.0]}, "table": {}}
    plan_file.write_text(json.dumps(plan))
    scene_file.write_text(json.dumps(scene))
    monkeypatch.setattr(gs, "PLAN", plan_file)
    monkeypatch.setattr(gs, "SCENE", scene_file)
    monkeypatch.setattr(gs, "PREVIEW", preview_file)
    gs._write_preview(plan, scene, 1.0)
    doc = json.loads(preview_file.read_text())
    assert doc["close_thumb_delay_s"] == 1.0
    gs._write_preview(plan, scene, None)
    assert json.loads(preview_file.read_text())["close_thumb_delay_s"] is None


def test_execute_inherits_the_prepared_close_thumb_delay():
    """I-64: execute uses the preview delay unless explicitly overridden."""
    assert gs.resolve_close_thumb_delay(None, 1.0) == (1.0, None)
    assert gs.resolve_close_thumb_delay(None, 0.0) == (0.0, None)
    # Old previews lack the field: fall back to 0 and warn instead of
    # silently using a simultaneous close.
    delay, warning = gs.resolve_close_thumb_delay(None, None)
    assert delay == 0.0
    assert "no close_thumb_delay_s" in warning
    assert gs.resolve_close_thumb_delay(0.5, None) == (0.5, None)
    assert gs.resolve_close_thumb_delay(1.0, 1.0) == (1.0, None)
    delay, warning = gs.resolve_close_thumb_delay(0.5, 1.0)
    assert delay == 0.5
    assert "differs from the prepared preview" in warning
    delay, warning = gs.resolve_close_thumb_delay(0.0, 1.0)
    assert delay == 0.0 and warning
    try:
        gs.resolve_close_thumb_delay(3.0, None)
    except gs.SessionError as exc:
        assert "--close-thumb-delay" in str(exc)
    else:  # pragma: no cover
        raise AssertionError("out-of-range delay must be rejected")


def test_approach_down_deg_override_is_optional_and_bounded():
    assert gs.build_parser().parse_args(["prepare"]).approach_down_deg is None
    assert (
        gs.build_parser()
        .parse_args(["prepare", "--approach-down-deg", "15"])
        .approach_down_deg
        == 15.0
    )
    assert gs.validate_approach_down_deg(None) is None
    assert gs.validate_approach_down_deg(10.0) == 10.0
    for bad in (-0.1, 30.1, float("nan"), float("inf")):
        try:
            gs.validate_approach_down_deg(bad)
        except gs.SessionError as exc:
            assert "--approach-down-deg must be in [0, 30] deg" in str(exc)
        else:  # pragma: no cover
            raise AssertionError(f"approach-down {bad!r} must be rejected")


def test_low_grasp_height_requires_an_upright_palm():
    """I-66: lower than 0.10 m only with --approach-down-deg <= 5."""
    assert gs.validate_grasp_height_above_table(None) is None
    assert gs.validate_grasp_height_above_table(0.10) == 0.10
    assert gs.validate_grasp_height_above_table(0.09, 0.0) == 0.09
    assert gs.validate_grasp_height_above_table(0.085, 5.0) == 0.085
    assert gs.validate_grasp_height_above_table(0.11, 15.0) == 0.11
    for bad, down in (
        (0.09, None),
        (0.09, 15.0),
        (0.085, 6.0),
        (0.09, float("nan")),
        (0.09, float("inf")),
        (0.09, -5.0),
        (0.07, 0.0),
        (0.14, 0.0),
    ):
        try:
            gs.validate_grasp_height_above_table(bad, down)
        except gs.SessionError as exc:
            message = str(exc)
            assert (
                "--grasp-height-above-table" in message
                or "--approach-down-deg" in message
            )
        else:  # pragma: no cover
            raise AssertionError(
                f"height {bad!r} with approach-down {down!r} must be rejected"
            )


def test_candidate_policy_fills_unset_execute_and_recovery_flags(capsys):
    args = _exec_args("--policy-bundle", "policies/grasp/candidate_grace20.yaml")
    meta = gs._apply_policy_bundle_to_execute(args)
    assert meta["policy_id"] == "grasp.candidate.grace20.v1"
    assert meta["version"] == 1
    assert len(meta["policy_hash"]) == 64
    assert args.checkpoint_tolerance == 0.08
    assert args.live_table_angle_tol_deg == 4.0
    assert args.live_scene_anchor_grace_s == 20.0
    assert args.live_target_correction is True
    assert args.direct_approach is False
    assert args.live_scene_anchor_retries == 2
    assert args.live_scene_anchor_retry_delay_s == 0.4
    assert args.open_settle_s == 0.5
    assert args.return_attempts == 2
    assert args.return_retry_delay == 0.5
    assert "policy bundle: grasp.candidate.grace20.v1" in capsys.readouterr().out


def test_baseline_policy_fills_conservative_defaults(capsys):
    args = _exec_args("--policy-bundle", "policies/grasp/baseline.yaml")
    meta = gs._apply_policy_bundle_to_execute(args)
    assert meta["policy_id"] == "grasp.baseline.v0"
    assert args.checkpoint_tolerance == 0.05
    assert args.live_table_angle_tol_deg == 2.0
    assert args.live_scene_anchor_grace_s == 0.0
    assert args.live_target_correction is False
    assert args.live_scene_anchor_retries == 2
    assert args.open_settle_s == 0.5
    assert args.return_attempts == 2


def test_explicit_cli_flags_override_policy_and_warn(capsys):
    args = _exec_args(
        "--policy-bundle", "policies/grasp/candidate_grace20.yaml",
        "--checkpoint-tolerance", "0.06",
        "--live-scene-anchor-grace-s", "0",
    )
    gs._apply_policy_bundle_to_execute(args)
    assert args.checkpoint_tolerance == 0.06
    assert args.live_scene_anchor_grace_s == 0.0
    # Unset fields still come from the policy.
    assert args.live_table_angle_tol_deg == 4.0
    captured = capsys.readouterr()
    assert "explicit --checkpoint-tolerance 0.06 overrides policy value 0.08" in captured.err
    assert "explicit --live-scene-anchor-grace-s 0.0 overrides policy value 20.0" in captured.err


def test_policy_bundle_is_optional_and_no_policy_means_legacy_defaults(capsys):
    args = _exec_args()
    assert gs._apply_policy_bundle_to_execute(args) is None
    assert args.checkpoint_tolerance is None
    assert args.live_scene_anchor_grace_s is None
    assert args.return_attempts is None
    assert gs._live_extra_flags(args) == []
    assert capsys.readouterr().out == ""


def test_invalid_policy_bundle_refuses_before_any_command(tmp_path, capsys):
    bad = tmp_path / "bad.yaml"
    bad.write_text(
        "schema_version: 1\nkind: grasp_policy\npolicy_id: grasp.bad.v0\n"
        "version: 0\nparent_policy_id: null\ndescription: bad\n"
        "safety_profile_sha256: " + "0" * 64 + "\n"
        "mutable_surface:\n  grasp: {}\n  perception: {}\n  recovery: {}\n",
        encoding="utf-8",
    )
    args = _exec_args("--policy-bundle", str(bad))
    try:
        gs._apply_policy_bundle_to_execute(args)
    except gs.SessionError as exc:
        assert "invalid policy bundle" in str(exc)
    else:  # pragma: no cover
        raise AssertionError("invalid bundle must be rejected")
    assert args.checkpoint_tolerance is None


def test_live_extra_flags_and_recovery_command_mapping(monkeypatch):
    args = _exec_args(
        "--policy-bundle", "policies/grasp/candidate_grace20.yaml",
        "--live-scene-anchor-retries", "3",
        "--live-scene-anchor-retry-delay-s", "0.2",
        "--open-settle-s", "0.7",
        "--return-attempts", "3",
        "--return-retry-delay", "0.1",
    )
    gs._apply_policy_bundle_to_execute(args)
    assert gs._live_extra_flags(args) == [
        "--live-scene-anchor-retries", "3",
        "--live-scene-anchor-retry-delay-s", "0.2",
        "--open-settle-s", "0.7",
    ]
    captured = {}

    class Proc:
        returncode = 0
        stdout = json.dumps({"status": "arm_at_rest", "outcome": "arm_at_rest"})
        stderr = ""

    def fake_run(cmd, **kwargs):
        captured["cmd"] = list(cmd)
        return Proc()

    monkeypatch.setattr(gs.subprocess, "run", fake_run)
    monkeypatch.setattr(gs.time, "sleep", lambda *_: None)
    result = gs._run_failure_recovery(args)
    assert result["outcome"] == "arm_at_rest"
    cmd = captured["cmd"]
    assert cmd[cmd.index("--return-attempts") + 1] == "3"
    assert cmd[cmd.index("--return-retry-delay") + 1] == "0.1"
