"""Single source of truth for the grasp-height and palm-tilt limits.

I-65 (2026-12-23) made the palm approach tilt adjustable; I-66 (2026-12-24)
extended the grasp height below 0.10 m for an upright palm.  The same limits
are enforced by the offline planner, the prepare/execute CLI and the MuJoCo
geometry, so they live here instead of being duplicated in three files.

Validators raise ``ValueError`` with plain messages; each caller wraps them in
its own CLI error type (``SystemExit`` / ``SessionError`` / ``ValueError``).
"""

from __future__ import annotations

import math

#: Grasp-link height above the measured table plane (metres).
GRASP_HEIGHT_MIN_M = 0.08
GRASP_HEIGHT_MAX_M = 0.13
GRASP_HEIGHT_DEFAULT_M = 0.10
#: Downward tilt of the palm approach axis (degrees below horizontal).
APPROACH_DOWN_MIN_DEG = 0.0
APPROACH_DOWN_MAX_DEG = 30.0
APPROACH_DOWN_DEFAULT_DEG = 30.0
#: Below the default height the fingers must point horizontally (I-66).
LOW_GRASP_MAX_DOWN_DEG = 5.0
#: Legacy default threshold below which the upright-palm rule applies.
DEFAULT_GRASP_HEIGHT_M = GRASP_HEIGHT_DEFAULT_M


def validate_approach_down_deg(value) -> float:
    """Return the validated tilt in degrees (``None`` -> default 30)."""
    deg = APPROACH_DOWN_DEFAULT_DEG if value is None else float(value)
    if (
        not math.isfinite(deg)
        or deg < APPROACH_DOWN_MIN_DEG
        or deg > APPROACH_DOWN_MAX_DEG
    ):
        raise ValueError(
            f"approach down tilt must be in "
            f"[{APPROACH_DOWN_MIN_DEG:g}, {APPROACH_DOWN_MAX_DEG:g}] deg, got "
            f"{value!r}"
        )
    return deg


def validate_grasp_height(value, approach_down_deg=None) -> float:
    """Return the validated grasp height in metres (``None`` -> default 0.10).

    The tilt is validated here as well, so a NaN/out-of-range tilt cannot
    bypass the upright-palm rule for heights below 0.10 m.
    """
    height = GRASP_HEIGHT_DEFAULT_M if value is None else float(value)
    if (
        not math.isfinite(height)
        or height < GRASP_HEIGHT_MIN_M - 1e-9
        or height > GRASP_HEIGHT_MAX_M + 1e-9
    ):
        raise ValueError(
            f"grasp height above table must be in "
            f"[{GRASP_HEIGHT_MIN_M:g}, {GRASP_HEIGHT_MAX_M:g}] m, got {value!r}"
        )
    down = validate_approach_down_deg(approach_down_deg)
    if height < DEFAULT_GRASP_HEIGHT_M - 1e-9 and down > LOW_GRASP_MAX_DOWN_DEG + 1e-9:
        raise ValueError(
            "grasp height below "
            f"{DEFAULT_GRASP_HEIGHT_M:g} m requires an upright palm "
            f"(approach down <= {LOW_GRASP_MAX_DOWN_DEG:g} deg); got height "
            f"{height:g} m with approach down {down:g} deg"
        )
    return height


def resolve_grasp_pose(height=None, approach_down_deg=None) -> tuple[float, float]:
    """Validate and return ``(grasp_height_m, approach_down_deg)``.

    Tilt range is checked first so an out-of-range tilt is reported as a tilt
    error even when a lower height would also be invalid.
    """
    down = validate_approach_down_deg(approach_down_deg)
    return validate_grasp_height(height, down), down
