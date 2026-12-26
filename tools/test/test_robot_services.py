"""Regression tests for G1 service on/off status semantics.

Unitree's ``ServiceList`` status is 0=on and 1=off, opposite to the usual
"1 means true" convention.  A misreading during the I-67 investigation was
corrected in the incident record; these tests keep the code mapping explicit.
"""

from __future__ import annotations

import sys
from pathlib import Path

WS = Path(__file__).resolve().parent.parent.parent
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))

import robot_services as rs  # noqa: E402


def test_status_zero_means_on():
    assert rs.STATUS_ON == 0
    assert rs.service_is_on(0)
    assert rs.service_meaning(0) == "on"


def test_status_one_means_off():
    assert rs.STATUS_OFF == 1
    assert not rs.service_is_on(1)
    assert rs.service_meaning(1) == "off"


def test_unknown_status_is_not_treated_as_on_or_off():
    assert not rs.service_is_on(None)
    assert not rs.service_is_on(2)
    assert rs.service_meaning(None) == "?"
    assert rs.service_meaning(5) == "?"


def test_switch_on_off_maps_to_expected_status():
    # ServiceSwitch(name, True) starts the service; ServiceSwitch(name, False)
    # stops it.  The following ServiceList status is 0 for on, 1 for off.
    assert rs.service_status(True) == rs.STATUS_ON
    assert rs.service_status(False) == rs.STATUS_OFF
    assert rs.service_is_on(rs.service_status(True))
    assert not rs.service_is_on(rs.service_status(False))


def test_ai_sport_can_never_be_switched():
    assert "ai_sport" in rs.FORBIDDEN
    assert "ai_sport" not in rs.ALLOWED
