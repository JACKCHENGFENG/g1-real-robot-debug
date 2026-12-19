"""Pure control logic for the G1 teleoperation stack.

This module deliberately imports nothing from the Unitree SDK, DDS or ROS 2.
Everything here must stay testable on a laptop with no robot, no simulator and
no network: the transport layer lives in :mod:`g1_teleop.transport` and only
*consumes* what this module produces.

Joint numbering follows the ``unitree_hg`` ``LowCmd``/``LowState`` motor array
for a 29-DoF G1: legs 0-11, waist 12-14, left arm 15-21, right arm 22-28.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Dict, Iterable, List, Sequence, Tuple

import numpy as np

from g1_core.robot_model import (
    BODY_JOINT_LIMITS,
    LEFT_ARM_JOINTS,
    MOTOR_ARRAY_SIZE,
    NUM_G1_MOTORS,
    RIGHT_ARM_JOINTS,
    URDF_JOINT_NAMES,
    WAIST_JOINTS,
)

# PD gains, grouped. These mirror the values validated in the MuJoCo scripts
# (simulate_python/test/g1_pound_mochi.py) and are conservative on purpose:
# low enough that a bad target pose cannot yank the robot.
GAINS: Dict[str, Tuple[float, float]] = {
    "legs": (100.0, 5.0),
    "waist": (55.0, 3.0),
    "arm": (25.0, 1.5),
}

# Motor mode: 0x01 = servo (position/velocity/torque hybrid).
MODE_SERVO = 0x01
# Released: zero gains, the joint is handed back to the loco policy.
MODE_RELEASE = 0x00


@dataclass(frozen=True)
class JointInfo:
    """Static description of one motor slot in the G1 motor array."""

    index: int
    name: str
    urdf_name: str
    group: str
    lower: float
    upper: float

    @property
    def limit(self) -> Tuple[float, float]:
        return (self.lower, self.upper)


# The limits and ordering come from g1_core.robot_model (single source of
# truth).  test_core.py still re-reads the URDF and asserts equality.
_LEGS = tuple(range(0, 12))


def _group_for(index: int) -> str:
    if index in _LEGS:
        return "legs"
    if index in WAIST_JOINTS:
        return "waist"
    if index in LEFT_ARM_JOINTS or index in RIGHT_ARM_JOINTS:
        return "arm"
    raise ValueError(f"no group for motor index {index}")


JOINTS: Tuple[JointInfo, ...] = tuple(
    JointInfo(
        index,
        urdf_name.removesuffix("_joint"),
        urdf_name,
        _group_for(index),
        BODY_JOINT_LIMITS[index][0],
        BODY_JOINT_LIMITS[index][1],
    )
    for index, urdf_name in enumerate(URDF_JOINT_NAMES)
)

assert len(JOINTS) == NUM_G1_MOTORS

JOINT_NAMES: Tuple[str, ...] = tuple(j.name for j in JOINTS)
URDF_JOINT_NAMES: Tuple[str, ...] = tuple(j.urdf_name for j in JOINTS)
LOWER_LIMITS: np.ndarray = np.array([j.lower for j in JOINTS], dtype=float)
UPPER_LIMITS: np.ndarray = np.array([j.upper for j in JOINTS], dtype=float)

# Groups as index arrays. "arms" is exactly the /arm_sdk subset that
# g1_moveit/trajectory.py is allowed to drive.
GROUPS: Dict[str, np.ndarray] = {
    "legs": np.arange(0, 12),
    "waist": np.arange(12, 15),
    "left_arm": np.arange(15, 22),
    "right_arm": np.arange(22, 29),
    "arms": np.arange(15, 29),
    "upper_body": np.arange(12, 29),
}


def group_indices(*groups: str) -> np.ndarray:
    """Return the sorted, de-duplicated motor indices for the given groups."""
    idx: List[int] = []
    for name in groups:
        if name not in GROUPS:
            raise KeyError(f"unknown joint group {name!r}; known: {sorted(GROUPS)}")
        idx.extend(int(i) for i in GROUPS[name])
    return np.array(sorted(set(idx)), dtype=int)


def clamp_to_limits(q: np.ndarray, indices: Iterable[int] | None = None) -> np.ndarray:
    """Clamp ``q`` into the URDF limits, optionally only at ``indices``."""
    q = np.array(q, dtype=float, copy=True)
    if q.shape != (NUM_G1_MOTORS,):
        raise ValueError(f"expected {NUM_G1_MOTORS} joint values, got shape {q.shape}")
    sel = np.arange(NUM_G1_MOTORS) if indices is None else np.asarray(list(indices), dtype=int)
    q[sel] = np.clip(q[sel], LOWER_LIMITS[sel], UPPER_LIMITS[sel])
    return q


def gains_for(indices: Iterable[int]) -> Tuple[np.ndarray, np.ndarray]:
    """Return ``(kp, kd)`` arrays for the given motor indices."""
    sel = np.asarray(list(indices), dtype=int)
    kp = np.zeros(len(sel), dtype=float)
    kd = np.zeros(len(sel), dtype=float)
    for n, i in enumerate(sel):
        kp[n], kd[n] = GAINS[JOINTS[i].group]
    return kp, kd


def default_gains() -> Tuple[np.ndarray, np.ndarray]:
    """``(kp, kd)`` for all 29 motors, grouped by body part."""
    return gains_for(range(NUM_G1_MOTORS))


def smoothstep(alpha: float) -> float:
    """C1-continuous 0..1 ramp: no overshoot, zero velocity at both ends."""
    alpha = min(max(float(alpha), 0.0), 1.0)
    return alpha * alpha * (3.0 - 2.0 * alpha)


def interpolate(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    """Blend two joint vectors with a smoothstep profile."""
    blend = smoothstep(alpha)
    return (1.0 - blend) * np.asarray(q0, dtype=float) + blend * np.asarray(q1, dtype=float)


# --------------------------------------------------------------------------
# Named poses
# --------------------------------------------------------------------------

def stand_pose() -> np.ndarray:
    """The validated standing pose used by the MuJoCo scripts.

    Slightly crouched legs, arms hanging with a small elbow bend, radians.
    Values match ``STAND_Q`` in g1_pound_mochi.py.
    """
    return np.array(
        [
            -0.08, 0.00, 0.00, 0.18, -0.10, 0.00,
            -0.08, 0.00, 0.00, 0.18, -0.10, 0.00,
            0.00, 0.00, 0.00,
            0.10, 0.10, 0.00, 0.35, 0.00, 0.00, 0.00,
            0.10, -0.10, 0.00, 0.35, 0.00, 0.00, 0.00,
        ],
        dtype=float,
    )


def arms_raised_pose(base: np.ndarray | None = None) -> np.ndarray:
    """Small, slow arm lift on top of the stand pose.

    Deliberately ~20% of the earlier large demo motion: shoulder pitch lift,
    slight outward roll, modest elbow bend.
    """
    q = stand_pose() if base is None else np.array(base, dtype=float, copy=True)
    q[[15, 22]] = [-0.23, -0.23]
    q[[16, 23]] = [0.14, -0.14]
    q[[18, 25]] = [0.48, 0.48]
    q[[20, 27]] = [0.05, 0.05]
    return q


# --------------------------------------------------------------------------
# Command container
# --------------------------------------------------------------------------

@dataclass
class MotorCommand:
    """A fully resolved command for the 29 G1 motors (first 29 array slots)."""

    q: np.ndarray
    dq: np.ndarray | None = None
    kp: np.ndarray | None = None
    kd: np.ndarray | None = None
    tau: np.ndarray | None = None
    mode: np.ndarray | None = None

    def __post_init__(self) -> None:
        n = NUM_G1_MOTORS
        self.q = np.asarray(self.q, dtype=float).reshape(n)
        self.dq = np.zeros(n) if self.dq is None else np.asarray(self.dq, dtype=float).reshape(n)
        self.tau = np.zeros(n) if self.tau is None else np.asarray(self.tau, dtype=float).reshape(n)
        self.mode = (
            np.full(n, MODE_SERVO, dtype=np.uint8)
            if self.mode is None
            else np.asarray(self.mode, dtype=np.uint8).reshape(n)
        )
        kp_default, kd_default = default_gains()
        self.kp = (
            kp_default if self.kp is None else np.asarray(self.kp, dtype=float).reshape(n)
        )
        self.kd = (
            kd_default if self.kd is None else np.asarray(self.kd, dtype=float).reshape(n)
        )

    def held_at(self, q: np.ndarray) -> "MotorCommand":
        """Same gains and feed-forward, but asking the motors to hold ``q``."""
        return MotorCommand(q=np.asarray(q, dtype=float), kp=self.kp, kd=self.kd, tau=self.tau)


# --------------------------------------------------------------------------
# Safety
# --------------------------------------------------------------------------

class SafetyLimiter:
    """Clip a target pose to joint limits and to a velocity budget.

    Two independent guards, both cheap:

    * position guard -- the target can never leave the URDF range;
    * rate guard -- the target moves toward the request by at most
      ``max_velocity * dt`` per tick, so an input jump becomes a ramp.
    """

    def __init__(self, max_velocity: float = 2.0, dt: float = 0.002) -> None:
        if max_velocity <= 0.0:
            raise ValueError("max_velocity must be positive")
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        self.max_velocity = float(max_velocity)
        self.dt = float(dt)

    def project(self, target: np.ndarray, current: np.ndarray) -> np.ndarray:
        target = clamp_to_limits(np.asarray(target, dtype=float))
        current = np.asarray(current, dtype=float)
        max_step = self.max_velocity * self.dt
        return current + np.clip(target - current, -max_step, max_step)


# --------------------------------------------------------------------------
# Phase sequencing
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class Phase:
    """One blended transition from ``q_from`` to ``q_to`` over ``duration`` s."""

    name: str
    q_from: np.ndarray
    q_to: np.ndarray
    duration: float

    def __post_init__(self) -> None:
        if self.duration < 0.0:
            raise ValueError(f"phase {self.name!r}: duration must be >= 0")
        object.__setattr__(self, "q_from", np.asarray(self.q_from, dtype=float))
        object.__setattr__(self, "q_to", np.asarray(self.q_to, dtype=float))

    def sample(self, elapsed: float) -> np.ndarray:
        if self.duration <= 0.0:
            return np.array(self.q_to, dtype=float, copy=True)
        return interpolate(self.q_from, self.q_to, elapsed / self.duration)


class PoseSequencer:
    """Play a list of :class:`Phase` objects against a monotonic clock.

    ``sample(t)`` is a pure function of ``t``, so the whole thing is trivially
    testable and needs no wall clock of its own.
    """

    def __init__(self, phases: Sequence[Phase], loop: bool = True) -> None:
        if not phases:
            raise ValueError("at least one phase is required")
        self._phases: Tuple[Phase, ...] = tuple(phases)
        self._loop = bool(loop)
        self._duration = sum(p.duration for p in self._phases)
        if self._loop and self._duration <= 0.0:
            raise ValueError("looping requires a positive total duration")

    @property
    def phases(self) -> Tuple[Phase, ...]:
        return self._phases

    @property
    def duration(self) -> float:
        return self._duration

    def sample(self, t: float) -> Tuple[str, np.ndarray]:
        """Return ``(phase_name, q)`` for ``t`` seconds since start."""
        t = max(float(t), 0.0)
        if self._loop and self._duration > 0.0:
            t = t % self._duration
        remaining = t
        for phase in self._phases:
            if remaining <= phase.duration or phase is self._phases[-1]:
                return phase.name, phase.sample(remaining)
            remaining -= phase.duration
        last = self._phases[-1]
        return last.name, np.array(last.q_to, dtype=float, copy=True)

    def finished(self, t: float) -> bool:
        return (not self._loop) and float(t) >= self._duration


def default_sequence(
    hold_time: float = 3.0,
    lift_time: float = 2.0,
    return_time: float = 2.0,
    loop: bool = True,
) -> PoseSequencer:
    """The teleop demo: hold, lift the arms, bring them back, repeat."""
    stand = stand_pose()
    up = arms_raised_pose(stand)
    return PoseSequencer(
        [
            Phase("hold", stand, stand, hold_time),
            Phase("lift", stand, up, lift_time),
            Phase("return", up, stand, return_time),
        ],
        loop=loop,
    )


# --------------------------------------------------------------------------
# Reporting helpers
# --------------------------------------------------------------------------

def wrap_to_pi(angle: float) -> float:
    """Wrap an angle into [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def rms_error(a: np.ndarray, b: np.ndarray) -> float:
    """Root-mean-square difference between two joint vectors."""
    diff = np.asarray(a, dtype=float) - np.asarray(b, dtype=float)
    return float(np.sqrt(np.mean(diff * diff)))


def tracking_report(
    target: np.ndarray,
    measured: np.ndarray,
    indices: Iterable[int] | None = None,
    tolerance: float = 0.05,
) -> Dict[str, float | bool]:
    """Compare commanded and measured positions for a subset of joints."""
    sel = np.arange(NUM_G1_MOTORS) if indices is None else np.asarray(list(indices), dtype=int)
    err = np.asarray(measured, dtype=float)[sel] - np.asarray(target, dtype=float)[sel]
    worst = float(np.max(np.abs(err))) if err.size else 0.0
    return {
        "rms": float(np.sqrt(np.mean(err * err))) if err.size else 0.0,
        "max_abs": worst,
        "within_tolerance": worst <= tolerance,
    }


Clock = Callable[[], float]
