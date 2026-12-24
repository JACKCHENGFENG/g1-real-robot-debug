"""Tests for prepare candidate ordering/argv and sim-verify wiring (I-44..I-66)."""

from __future__ import annotations

import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import grasp_session as gs  # noqa: E402


def test_default_prepare_candidates_keep_20cm_first():
    candidates = gs._prepare_candidates()
    assert candidates[0][0] == 0.20
    assert [height for height, *_ in candidates].count(0.20) >= 1
    assert any(height == 0.25 for height, *_ in candidates)
    assert any(height == 0.18 for height, *_ in candidates)


def test_preferred_25cm_height_moves_to_front_without_dropping_fallbacks():
    default = gs._prepare_candidates()
    preferred = gs._prepare_candidates(0.25)
    assert preferred[0][0] == 0.25
    assert preferred[0][1:] == (200, 120.0, 0.20)
    assert len(preferred) == len(default)
    # Every default height remains available as a fallback.
    assert {item[0] for item in default} <= {item[0] for item in preferred}


def test_preferred_custom_height_is_inserted_first():
    candidates = gs._prepare_candidates(0.21)
    assert candidates[0] == (0.21, 200, 120.0, 0.20)
    assert candidates[1][0] == 0.20


def test_prepare_cli_accepts_pre_grasp_height():
    args = gs.build_parser().parse_args(["prepare", "--pre-grasp-height", "0.25"])
    assert args.pre_grasp_height == 0.25
    default = gs.build_parser().parse_args(["prepare"])
    assert default.pre_grasp_height is None


def test_prepare_cli_accepts_descent_retraction():
    args = gs.build_parser().parse_args(
        [
            "prepare",
            "--target-retract-x",
            "0.02",
            "--pre-grasp-retract-x",
            "0.05",
        ]
    )
    assert args.target_retract_x == 0.02
    assert args.pre_grasp_retract_x == 0.05
    default = gs.build_parser().parse_args(["prepare"])
    assert default.target_retract_x == 0.0
    assert default.pre_grasp_retract_x is None


def test_prepare_cli_accepts_retract_then_forward_descent():
    args = gs.build_parser().parse_args(
        ["prepare", "--descent-retract-x", "0.04"]
    )
    assert args.descent_retract_x == 0.04
    assert gs.build_parser().parse_args(["prepare"]).descent_retract_x == 0.0
    staged = gs.build_parser().parse_args(["prepare", "--approach-staging"])
    assert staged.approach_staging is True
    assert gs.build_parser().parse_args(["prepare"]).approach_staging is False


def test_planner_command_uses_exactly_one_retraction_mode():
    plain = gs._planner_command(0.25, 200, 120.0, 0.20)
    assert "--descent-retract-x" not in plain
    assert plain[plain.index("--target-retract-x") + 1] == "0.0000"
    assert plain[plain.index("--pre-grasp-retract-x") + 1] == "0.0000"

    target = gs._planner_command(
        0.25, 200, 120.0, 0.20,
        target_retract_x=0.02, pre_grasp_retract_x=0.02,
    )
    assert "--descent-retract-x" not in target
    assert target[target.index("--target-retract-x") + 1] == "0.0200"
    assert target[target.index("--pre-grasp-retract-x") + 1] == "0.0200"

    # I-50 regression: the C40 prepare path crashed with "bad operand type
    # for unary +: 'list'" before reaching the planner.  The argv builder must
    # be a plain list with the descent flag and no target/pre-grasp retract.
    c40 = gs._planner_command(
        0.25, 200, 120.0, 0.20, descent_retract_x=0.04,
    )
    assert isinstance(c40, list)
    assert c40[c40.index("--descent-retract-x") + 1] == "0.0400"
    assert "--target-retract-x" not in c40
    assert "--pre-grasp-retract-x" not in c40
    assert "--approach-staging" not in c40

    staged = gs._planner_command(
        0.25, 200, 120.0, 0.20,
        descent_retract_x=0.04, approach_staging=True,
    )
    assert "--approach-staging" in staged


def test_prepare_cli_and_command_support_low_side_approach():
    args = gs.build_parser().parse_args([
        "prepare", "--side-approach", "--side-right", "0.14",
        "--side-up", "0.14", "--side-low-up", "0.03",
    ])
    assert args.side_approach is True
    assert args.side_right == 0.14
    assert args.side_up == 0.14
    assert args.side_low_up == 0.03
    default = gs.build_parser().parse_args(["prepare"])
    assert default.side_approach is False
    assert default.side_right == 0.14

    cmd = gs._planner_command(
        0.25, 200, 120.0, 0.15,
        side_approach=True, side_right=0.14, side_up=0.14,
        side_low_up=0.03,
    )
    assert isinstance(cmd, list)
    assert "--side-approach" in cmd
    assert cmd[cmd.index("--side-right") + 1] == "0.1400"
    assert cmd[cmd.index("--side-up") + 1] == "0.1400"
    assert cmd[cmd.index("--side-low-up") + 1] == "0.0300"
    assert "--target-retract-x" not in cmd
    assert "--descent-retract-x" not in cmd
    assert "--approach-staging" not in cmd


def test_prepare_cli_and_command_support_forward_approach():
    args = gs.build_parser().parse_args(["prepare", "--forward-approach"])
    assert args.forward_approach is True
    assert gs.build_parser().parse_args(["prepare"]).forward_approach is False
    cmd = gs._planner_command(
        0.20, 200, 120.0, 0.20,
        descent_retract_x=0.03, forward_approach=True,
    )
    assert "--forward-approach" in cmd
    assert cmd[cmd.index("--descent-retract-x") + 1] == "0.0300"
    assert "--side-approach" not in cmd


def test_side_approach_guard_margin_is_200mm_when_high_or_hybrid():
    """I-59: side entry keeps the 200 mm guard for a high pre-grasp or hybrid."""
    assert gs.side_approach_margin(
        forward_approach=False, side_up=0.14
    ) == 0.15
    assert gs.side_approach_margin(
        forward_approach=False, side_up=0.20
    ) == 0.20
    assert gs.side_approach_margin(
        forward_approach=True, side_up=0.14
    ) == 0.20
    assert gs.side_approach_margin(
        forward_approach=True, side_up=0.20
    ) == 0.20


def test_prepare_cli_supports_forward_plus_side_hybrid():
    args = gs.build_parser().parse_args([
        "prepare", "--forward-approach", "--side-approach",
        "--side-right", "0.14", "--side-up", "0.20",
        "--side-low-up", "0.0",
    ])
    assert args.forward_approach is True
    assert args.side_approach is True
    assert args.side_up == 0.20
    assert args.side_low_up == 0.0
    cmd = gs._planner_command(
        0.25, 200, 120.0, 0.20,
        side_approach=True, side_right=0.14, side_up=0.20,
        side_low_up=0.0, forward_approach=True,
    )
    assert "--forward-approach" in cmd
    assert "--side-approach" in cmd
    assert cmd[cmd.index("--side-up") + 1] == "0.2000"
    assert cmd[cmd.index("--side-low-up") + 1] == "0.0000"


def test_prepare_cli_and_command_support_sag_compensated_grasp_height():
    """I-55: raise the target above the table to absorb the measured ~13 mm
    real-arm sag without touching kp/kd or relaxing the 10 mm table guard."""
    default = gs.build_parser().parse_args(["prepare"])
    assert default.grasp_height_above_table is None
    args = gs.build_parser().parse_args(
        ["prepare", "--grasp-height-above-table", "0.11"]
    )
    assert args.grasp_height_above_table == 0.11

    # Omitted when unset: the planner keeps its MuJoCo-validated default 0.10.
    plain = gs._planner_command(
        0.20, 200, 120.0, 0.20,
        descent_retract_x=0.03, forward_approach=True,
    )
    assert "--grasp-height-above-table" not in plain

    cmd = gs._planner_command(
        0.20, 200, 120.0, 0.20,
        descent_retract_x=0.03, forward_approach=True,
        grasp_height_above_table=0.11,
    )
    assert isinstance(cmd, list)
    assert cmd[cmd.index("--grasp-height-above-table") + 1] == "0.1100"


def test_sim_verify_rehearses_the_prepared_staged_close():
    """I-64: --sim-verify passes the thumb delay to the MuJoCo replay."""
    plain = gs._sim_verify_command(0.0)
    assert "--close-thumb-delay" not in plain
    assert plain[plain.index("--plan") + 1] == str(gs.PLAN)
    delayed = gs._sim_verify_command(1.0)
    assert delayed[delayed.index("--close-thumb-delay") + 1] == "1.000"
    assert delayed[-2:] == ["--close-thumb-delay", "1.000"]


def test_prepare_command_supports_a_lower_upright_grasp():
    """I-66: lower grasp height is forwarded together with the palm tilt."""
    cmd = gs._planner_command(
        0.25, 200, 120.0, 0.20,
        side_approach=True, side_right=0.14, side_up=0.20,
        side_low_up=0.0, forward_approach=True,
        grasp_height_above_table=0.085, approach_down_deg=0.0,
    )
    assert cmd[cmd.index("--grasp-height-above-table") + 1] == "0.0850"
    assert cmd[cmd.index("--approach-down-deg") + 1] == "0.00"
