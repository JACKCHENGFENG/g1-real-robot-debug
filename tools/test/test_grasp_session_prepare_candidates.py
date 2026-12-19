"""Tests for prepare's preferred pre-grasp height ordering (I-44)."""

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
