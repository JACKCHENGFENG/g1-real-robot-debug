"""Safety-profile immutability, hard floors and stable identity."""

from __future__ import annotations

import pytest

from g1_core.safety_profile import (
    DEFAULT_SAFETY_PROFILE,
    MIN_LIVE_TABLE_MARGIN_M,
    SafetyProfile,
    SafetyProfileError,
    profile_from_dict,
    verify_profile_descriptor,
)


def test_defaults_preserve_the_pre_refactor_values():
    profile = DEFAULT_SAFETY_PROFILE
    assert profile.max_excursion_rad == 0.6
    assert profile.incoming_start_tolerance_rad == 0.10
    assert profile.max_plan_velocity_rad_s == 0.6
    assert profile.weight_rate_per_s == 0.5
    assert profile.command_velocity_rad_s == 0.5
    assert profile.handover_rest_tolerance_rad == 0.10
    assert profile.max_segment_excursion_rad == 0.45
    assert profile.max_segment_duration_s == 8.0
    assert profile.live_table_margin_m == 0.005
    assert profile.plan_table_fallback_margin_m == 0.010
    assert profile.table_clearance_margin_m == 0.010
    assert profile.scene_max_age_s == 180.0
    assert profile.torque_limit_scale == 0.60
    assert profile.max_tracking_error_rad == 0.20


def test_hard_floors_cannot_be_lowered_but_stricter_values_are_allowed():
    with pytest.raises(SafetyProfileError, match="hard floor"):
        DEFAULT_SAFETY_PROFILE.with_overrides(
            live_table_margin_m=MIN_LIVE_TABLE_MARGIN_M - 1e-6
        )
    with pytest.raises(SafetyProfileError, match="hard floor"):
        DEFAULT_SAFETY_PROFILE.with_overrides(
            table_clearance_margin_m=0.004
        )
    with pytest.raises(SafetyProfileError):
        DEFAULT_SAFETY_PROFILE.with_overrides(
            plan_table_fallback_margin_m=0.004
        )
    with pytest.raises(SafetyProfileError):
        DEFAULT_SAFETY_PROFILE.with_overrides(max_excursion_rad=0.45)
    with pytest.raises(SafetyProfileError):
        DEFAULT_SAFETY_PROFILE.with_overrides(torque_limit_scale=0.0)
    with pytest.raises(SafetyProfileError):
        DEFAULT_SAFETY_PROFILE.with_overrides(not_a_field=1)

    stricter = DEFAULT_SAFETY_PROFILE.with_overrides(
        max_excursion_rad=0.5,
        live_table_margin_m=0.008,
        plan_table_fallback_margin_m=0.012,
        plan_table_guard_margin_m=0.025,
        torque_limit_scale=0.5,
    )
    stricter.validate()
    assert stricter.sha256() != DEFAULT_SAFETY_PROFILE.sha256()


def test_profile_hash_is_stable_and_overrides_are_immutable():
    first = SafetyProfile()
    second = SafetyProfile()
    assert first.sha256() == second.sha256()
    original = first.as_dict()
    first.with_overrides(max_excursion_rad=0.55)
    assert first.as_dict() == original == DEFAULT_SAFETY_PROFILE.as_dict()


def test_round_trip_and_descriptor_verification():
    profile = DEFAULT_SAFETY_PROFILE.with_overrides(
        live_table_margin_m=0.007,
        plan_table_fallback_margin_m=0.011,
    )
    rebuilt = profile_from_dict(profile.as_dict())
    assert rebuilt == profile
    assert rebuilt.sha256() == profile.sha256()
    descriptor = profile.descriptor()
    verify_profile_descriptor(descriptor, profile)
    with pytest.raises(SafetyProfileError, match="different safety profile"):
        verify_profile_descriptor(
            descriptor, DEFAULT_SAFETY_PROFILE.with_overrides(
                live_table_margin_m=0.008,
                plan_table_fallback_margin_m=0.011,
            )
        )
