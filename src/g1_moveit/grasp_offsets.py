"""Retraction offsets for the open-hand descent (2026-12-19, I-47).

The real robot's open fingers caught the bottle cap during the straight
vertical descent: the hand came from directly above the grasp pose and the
thumb/fingers swept through the cap.  The operator's fix is to keep the hand
a little closer to the robot while it goes down, then close.

All offsets are in the pelvis frame and measured **towards the robot**
(negative x).  The default is zero, which keeps the previous straight descent
unchanged.  ``pre_grasp_retract_x`` may be larger than
``target_retract_x``: then the approach ends further back and the open hand
descends diagonally towards the grasp pose, so it still has extra cap
clearance around the height where the fingers pass the cap.

These are bounded, deliberately small offsets.  They do not change the hand
orientation, the grasp height, the table guards, the cap/anchor gates or the
SafetyProfile; they only move the descent line backwards.
"""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

import numpy as np

#: Largest grasp-target retraction accepted by the planner and prepare.
MAX_TARGET_RETRACT_X_M = 0.080
#: Largest pre-grasp retraction accepted by the planner and prepare.
MAX_PRE_GRASP_RETRACT_X_M = 0.100
#: Largest retract-then-forward descent offset (I-48).
MAX_DESCENT_RETRACT_X_M = 0.080
#: Approach staging offset from the pre-grasp target (I-51): move the closed
#: hand up on the robot's right side first, then rotate/translate over the
#: table at height.  The 2026-12-19 C40 approach swept low behind the visible
#: table edge (palm z ~0.05 m) and the real arm touched the table there.
APPROACH_STAGING_BACK_M = 0.16
APPROACH_STAGING_RIGHT_M = 0.30
APPROACH_STAGING_UP_M = 0.08


def resolve_retractions(
    target_retract_x: float = 0.0,
    pre_grasp_retract_x: Optional[float] = None,
) -> Tuple[float, float]:
    """Validate and normalise ``(target_retract_x, pre_grasp_retract_x)``.

    ``pre_grasp_retract_x`` defaults to ``target_retract_x`` (a vertical
    descent at the retracted x).  It must not be smaller than the target
    retraction: the pre-grasp should never start closer to the bottle than
    the grasp pose itself.
    """
    target = float(target_retract_x)
    if not np.isfinite(target):
        raise ValueError("target retraction must be finite")
    if target < 0.0 or target > MAX_TARGET_RETRACT_X_M:
        raise ValueError(
            "target retraction must be between "
            f"0 and {MAX_TARGET_RETRACT_X_M:.3f} m, got {target:g}"
        )
    pre = target if pre_grasp_retract_x is None else float(pre_grasp_retract_x)
    if not np.isfinite(pre):
        raise ValueError("pre-grasp retraction must be finite")
    if pre < 0.0 or pre > MAX_PRE_GRASP_RETRACT_X_M:
        raise ValueError(
            "pre-grasp retraction must be between "
            f"0 and {MAX_PRE_GRASP_RETRACT_X_M:.3f} m, got {pre:g}"
        )
    if pre < target:
        raise ValueError(
            "pre-grasp retraction must be >= target retraction "
            f"({pre:g} < {target:g}); the approach must not start closer to "
            "the bottle than the grasp pose"
        )
    return target, pre


def retracted_targets(
    base_target: Sequence[float],
    pre_grasp_height: float,
    target_retract_x: float = 0.0,
    pre_grasp_retract_x: Optional[float] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return ``(grasp_target, pre_grasp_target)`` retracted towards the robot.

    ``base_target`` is the un-retracted grasp link position.  The grasp target
    is shifted by ``-target_retract_x`` in pelvis x; the pre-grasp is shifted
    by ``-pre_grasp_retract_x`` and raised by ``pre_grasp_height`` in z.
    """
    target_retract, pre_retract = resolve_retractions(
        target_retract_x, pre_grasp_retract_x
    )
    height = float(pre_grasp_height)
    if not np.isfinite(height) or height <= 0.0:
        raise ValueError(f"pre-grasp height must be > 0, got {height:g}")
    base = np.asarray(base_target, float)
    if base.shape != (3,):
        raise ValueError("base target must have three coordinates")
    grasp = base + np.array([-target_retract, 0.0, 0.0])
    pre = base + np.array([-pre_retract, 0.0, height])
    return grasp, pre


def resolve_descent_retract(
    descent_retract_x: float = 0.0,
    target_retract_x: float = 0.0,
    pre_grasp_retract_x: Optional[float] = None,
) -> float:
    """Validate the I-48 retract-then-forward mode.

    In this mode the open hand descends **vertically** at
    ``grasp_x - descent_retract_x`` below the cap, then moves forward to the
    un-retracted grasp target and closes.  It is mutually exclusive with the
    simple target/pre-grasp retraction flags, which keep the final close point
    retracted as well.
    """
    value = float(descent_retract_x or 0.0)
    if not np.isfinite(value):
        raise ValueError("descent retraction must be finite")
    if value < 0.0 or value > MAX_DESCENT_RETRACT_X_M:
        raise ValueError(
            "descent retraction must be between "
            f"0 and {MAX_DESCENT_RETRACT_X_M:.3f} m, got {value:g}"
        )
    if value > 0.0 and (
        float(target_retract_x or 0.0) != 0.0
        or pre_grasp_retract_x is not None
    ):
        raise ValueError(
            "--descent-retract-x is mutually exclusive with "
            "--target-retract-x/--pre-grasp-retract-x"
        )
    return value


def descent_retract_targets(
    base_target: Sequence[float],
    pre_grasp_height: float,
    descent_retract_x: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return ``(grasp_target, pre_grasp_target, retract_waypoint)``.

    The final grasp target is the un-retracted ``base_target``.  Both the
    pre-grasp and the intermediate waypoint sit ``descent_retract_x`` towards
    the robot (pelvis -x); the waypoint is at the grasp height, so the path
    from the pre-grasp down to it is vertical and the next move is forward.
    """
    retract = resolve_descent_retract(descent_retract_x)
    height = float(pre_grasp_height)
    if not np.isfinite(height) or height <= 0.0:
        raise ValueError(f"pre-grasp height must be > 0, got {height:g}")
    base = np.asarray(base_target, float)
    if base.shape != (3,):
        raise ValueError("base target must have three coordinates")
    grasp = base.copy()
    pre = base + np.array([-retract, 0.0, height])
    waypoint = base + np.array([-retract, 0.0, 0.0])
    return grasp, pre, waypoint


def approach_staging_target(pre_grasp_target: Sequence[float]) -> np.ndarray:
    """Return the high, right-side staging pose for the closed-hand approach.

    The hand rises on the robot's right side (pelvis -y) and slightly behind
    the visible table edge (pelvis -x), then moves over the table at height to
    the pre-grasp.  This is the user's 2026-12-19 instruction: "hand first
    extends up on the right, then slowly rotates over the table".
    """
    pre = np.asarray(pre_grasp_target, float)
    if pre.shape != (3,):
        raise ValueError("pre-grasp target must have three coordinates")
    return pre + np.array([
        -APPROACH_STAGING_BACK_M,
        -APPROACH_STAGING_RIGHT_M,
        APPROACH_STAGING_UP_M,
    ])
