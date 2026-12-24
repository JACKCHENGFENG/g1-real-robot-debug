"""I-65/I-66: pure validation of the offline planner's grasp options."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

pytest.importorskip("mujoco", reason="MuJoCo not installed")

import moveit_plan_staged as planner  # noqa: E402


def _parse(*extra):
    return planner.build_parser().parse_args(list(extra))


def _validate(*extra):
    return planner.validate_options(_parse(*extra))


def test_defaults_and_standard_upright_low_grasp_are_accepted():
    _validate()
    _validate("--grasp-height-above-table", "0.08", "--approach-down-deg", "0")
    _validate("--grasp-height-above-table", "0.085", "--approach-down-deg", "5")
    _validate("--grasp-height-above-table", "0.10", "--approach-down-deg", "30")
    _validate("--grasp-height-above-table", "0.13", "--approach-down-deg", "0")


def test_low_grasp_with_a_tilted_palm_is_rejected():
    for down in ("5.1", "10", "15", "30"):
        with pytest.raises(SystemExit) as excinfo:
            _validate("--grasp-height-above-table", "0.085", "--approach-down-deg", down)
        assert "upright palm" in str(excinfo.value)


def test_grasp_height_bounds_are_enforced():
    for height in ("0.079", "0.131", "nan", "inf"):
        with pytest.raises(SystemExit) as excinfo:
            _validate("--grasp-height-above-table", height)
        assert "grasp height" in str(excinfo.value)


def test_tilt_range_is_checked_before_the_low_height_rule():
    """0.085 + 45 must report the tilt error, not the upright-palm error."""
    with pytest.raises(SystemExit) as excinfo:
        _validate("--grasp-height-above-table", "0.085", "--approach-down-deg", "45")
    message = str(excinfo.value)
    assert "approach down" in message
    assert "upright palm" not in message


def test_nan_tilt_is_rejected_even_for_a_low_grasp():
    with pytest.raises(SystemExit) as excinfo:
        _validate("--grasp-height-above-table", "0.09", "--approach-down-deg", "nan")
    assert "approach down" in str(excinfo.value)


def test_side_approach_is_still_mutually_exclusive_with_retractions():
    with pytest.raises(SystemExit) as excinfo:
        _validate("--side-approach", "--target-retract-x", "0.02")
    assert "mutually exclusive" in str(excinfo.value)
