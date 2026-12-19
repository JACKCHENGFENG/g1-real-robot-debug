"""Tests for the continuous measured-arm/table clearance guard."""

from __future__ import annotations

import pytest

from g1_moveit.table_guard import TableClearanceError, TableClearanceGuard


def _scene(x0, x1):
    return {
        "table": {
            "plane_normal": [0.0, 0.0, 1.0],
            "plane_offset": -0.05,
            "x_min": x0,
            "x_max": x1,
            "y_min": -1.0,
            "y_max": 1.0,
        }
    }


def _zero_pose(guard: TableClearanceGuard):
    return {name: 0.0 for name in guard.joint_names}


def test_table_guard_is_clear_when_table_is_outside_workspace():
    guard = TableClearanceGuard()
    guard.configure(_scene(5.0, 6.0), margin_m=0.01)
    assert guard.check(_zero_pose(guard)) is None


def test_table_guard_detects_robot_table_contact():
    guard = TableClearanceGuard()
    guard.configure(_scene(-1.0, 1.0), margin_m=0.01)
    fault = guard.check(_zero_pose(guard))
    assert fault is not None
    assert "clearance below 10.0 mm" in fault
    assert "guard contact with" in fault


def test_table_guard_requires_a_complete_measured_pose():
    guard = TableClearanceGuard()
    guard.configure(_scene(5.0, 6.0), margin_m=0.01)
    q = _zero_pose(guard)
    q.pop(next(iter(q)))
    with pytest.raises(TableClearanceError, match="missing measured joints"):
        guard.check(q)


def test_table_guard_rejects_bad_margin():
    guard = TableClearanceGuard()
    with pytest.raises(ValueError, match="margin must be positive"):
        guard.configure(_scene(5.0, 6.0), margin_m=0.0)
