"""Versioned, hashable safety envelope shared by every execution path.

Before this module, the same thresholds lived in trajectory admission,
runtime guards, table guards, CLI parsers and launch files.  A drift between
two copies was invisible until a real run.  The values are unchanged; they
now have one definition and one content hash that can be recorded in plans
and runs.

Hard floors live in code here and cannot be lowered through a profile:
the live table margin must stay >= 5 mm and the continuous table-clearance
margin must stay >= 5 mm.  A profile may only make limits stricter.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass, fields, replace
from typing import Any, Mapping

SCHEMA_VERSION = 1

#: Absolute lower bounds enforced by :meth:`SafetyProfile.validate`.
MIN_LIVE_TABLE_MARGIN_M = 0.005
MIN_TABLE_CLEARANCE_MARGIN_M = 0.005


class SafetyProfileError(ValueError):
    """The requested safety envelope is invalid or below a hard floor."""


@dataclass(frozen=True)
class SafetyProfile:
    """All tunable safety limits that shape arm/hand execution.

    Defaults reproduce the pre-refactor behaviour exactly.  The profile is
    immutable; use :meth:`with_overrides` to derive a stricter one.
    """

    schema_version: int = SCHEMA_VERSION
    name: str = "real_default"

    # --- /arm_sdk trajectory admission (trajectory.py) --------------------
    weight_rate_per_s: float = 0.5
    command_velocity_rad_s: float = 0.5
    trajectory_timeout_s: float = 1.0
    max_excursion_rad: float = 0.6
    incoming_start_tolerance_rad: float = 0.10
    max_plan_velocity_rad_s: float = 0.6
    handover_rest_tolerance_rad: float = 0.10

    # --- planning / segmentation (offline planners + live runner) ---------
    max_segment_excursion_rad: float = 0.45
    max_segment_duration_s: float = 8.0
    live_start_tolerance_rad: float = 0.05
    live_checkpoint_tolerance_rad: float = 0.05
    live_hand_rest_tolerance_rad: float = 0.12
    live_waist_tolerance_rad: float = 0.08

    # --- scene / table geometry -------------------------------------------
    scene_max_age_s: float = 180.0
    live_table_margin_m: float = 0.005
    plan_table_fallback_margin_m: float = 0.010
    plan_table_guard_margin_m: float = 0.020
    table_clearance_margin_m: float = 0.010
    minimum_table_clearance_margin_m: float = 0.005
    live_table_offset_tolerance_m: float = 0.010
    live_table_angle_tolerance_rad: float = math.radians(2.0)
    live_bottle_xy_tolerance_m: float = 0.020
    live_scene_timeout_s: float = 5.0

    # --- runtime motion guard ---------------------------------------------
    torque_limit_scale: float = 0.60
    max_tracking_error_rad: float = 0.20
    tracking_error_hold_s: float = 0.30
    max_measured_speed_rad_s: float = 0.80
    startup_grace_s: float = 3.0
    lowstate_timeout_s: float = 1.0
    feedback_timeout_s: float = 1.0

    # --- preflight / fixture comparison -----------------------------------
    preflight_pose_tolerance_rad: float = 0.02

    def validate(self) -> None:
        """Reject non-positive limits and any value below a hard floor."""
        values = asdict(self)
        for name, value in values.items():
            if name in ("schema_version", "name"):
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise SafetyProfileError(f"{name} must be a number, got {value!r}")
            if not math.isfinite(float(value)) or float(value) <= 0.0:
                raise SafetyProfileError(f"{name} must be finite and > 0, got {value!r}")

        if self.schema_version != SCHEMA_VERSION:
            raise SafetyProfileError(
                f"unsupported safety profile schema {self.schema_version}"
            )
        if not str(self.name).strip():
            raise SafetyProfileError("safety profile name must not be empty")
        if self.live_table_margin_m < MIN_LIVE_TABLE_MARGIN_M - 1e-12:
            raise SafetyProfileError(
                f"live_table_margin_m cannot be below the hard floor "
                f"{MIN_LIVE_TABLE_MARGIN_M * 1000:.0f} mm"
            )
        if self.table_clearance_margin_m < MIN_TABLE_CLEARANCE_MARGIN_M - 1e-12:
            raise SafetyProfileError(
                f"table_clearance_margin_m cannot be below the hard floor "
                f"{MIN_TABLE_CLEARANCE_MARGIN_M * 1000:.0f} mm"
            )
        if self.minimum_table_clearance_margin_m < MIN_TABLE_CLEARANCE_MARGIN_M - 1e-12:
            raise SafetyProfileError(
                "minimum_table_clearance_margin_m cannot be below the hard floor"
            )
        if self.plan_table_fallback_margin_m < self.live_table_margin_m - 1e-12:
            raise SafetyProfileError(
                "plan_table_fallback_margin_m must not be below live_table_margin_m"
            )
        if self.plan_table_guard_margin_m < self.live_table_margin_m - 1e-12:
            raise SafetyProfileError(
                "plan_table_guard_margin_m must not be below live_table_margin_m"
            )
        if not 0.0 < self.torque_limit_scale <= 1.0:
            raise SafetyProfileError("torque_limit_scale must be in (0, 1]")
        if self.max_segment_excursion_rad >= self.max_excursion_rad:
            raise SafetyProfileError(
                "max_segment_excursion_rad must be below max_excursion_rad"
            )

    def with_overrides(self, **overrides: Any) -> "SafetyProfile":
        """Return a validated copy with stricter values (never mutates)."""
        known = {field.name for field in fields(self)}
        unknown = set(overrides) - known
        if unknown:
            raise SafetyProfileError(f"unknown safety profile fields: {sorted(unknown)}")
        candidate = replace(self, **overrides)
        candidate.validate()
        return candidate

    def as_dict(self) -> dict:
        return asdict(self)

    def canonical_json(self) -> str:
        return json.dumps(
            self.as_dict(), sort_keys=True, separators=(",", ":"),
            ensure_ascii=False, allow_nan=False,
        )

    def sha256(self) -> str:
        return hashlib.sha256(self.canonical_json().encode("utf-8")).hexdigest()

    def descriptor(self) -> dict:
        """The compact block embedded in plans and run manifests."""
        return {
            "name": self.name,
            "schema_version": self.schema_version,
            "sha256": self.sha256(),
        }


DEFAULT_SAFETY_PROFILE = SafetyProfile()
DEFAULT_SAFETY_PROFILE.validate()


def profile_from_dict(
    values: Mapping[str, Any], *, strict: bool = True
) -> SafetyProfile:
    """Build a profile from a mapping (e.g. a persisted config/plan block)."""
    known = {field.name for field in fields(SafetyProfile)}
    unknown = set(values) - known
    if strict and unknown:
        raise SafetyProfileError(f"unknown safety profile fields: {sorted(unknown)}")
    candidate = SafetyProfile(
        **{k: v for k, v in values.items() if k in known}
    )
    candidate.validate()
    return candidate


def verify_profile_descriptor(
    descriptor: Mapping[str, Any],
    current: SafetyProfile = DEFAULT_SAFETY_PROFILE,
) -> None:
    """Raise if an artifact was produced under a different safety profile."""
    if not isinstance(descriptor, Mapping):
        raise SafetyProfileError("safety_profile block must be a mapping")
    expected = current.descriptor()
    if descriptor.get("sha256") != expected["sha256"]:
        raise SafetyProfileError(
            "artifact was produced with a different safety profile "
            f"({descriptor.get('sha256')!r} != {expected['sha256']!r}); "
            "regenerate the plan"
        )
