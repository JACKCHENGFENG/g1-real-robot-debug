"""Execute MoveIt2 arm trajectories on a real G1 through ``/arm_sdk``.

The G1 keeps its own locomotion controller running while an external process
drives the upper body. That hand-over is not implicit: the ``/arm_sdk``
protocol reserves ``motor_cmd[29]`` as a **weight** channel. Ramping it 0 -> 1
hands the arms over to us; ramping it 1 -> 0 gives them back. Publishing
positions without touching the weight does nothing, which is the single most
common reason "the arms don't move".

Trajectory in, ``LowCmd`` out:

    sensor_msgs/JointState   <-  /arm_sdk state

    /g1_arm_trajectory (trajectory_msgs/JointTrajectory)
              |
              v
      +-------------------+      weight ramp, slew limit, joint limits
      | ArmSdkCommander   | --------------------------------------+
      +-------------------+                                       |
                                                                  v
                                              /arm_sdk (unitree_hg/LowCmd)

Only arm and waist joints are ever written; every other slot is left at
``mode=0, kp=kd=0`` so the locomotion controller keeps full authority.

The interesting logic lives in plain classes with no ROS dependency, so
``test_trajectory.py`` can exercise interpolation, the weight ramp, the
watchdog and the slew limiter without a robot.
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

NUM_G1_MOTORS = 29
MOTOR_ARRAY_SIZE = 35
WEIGHT_INDEX = 29  # motor_cmd[29].q carries the arm_sdk hand-over weight

# Arm joints driven through /arm_sdk, per DoF variant. Waist is included: the
# arm SDK owns 12-14 as well, and MoveIt plans the waist as part of the chain.
ARM_SDK_JOINTS_29: Tuple[int, ...] = tuple(range(12, 15)) + tuple(range(15, 29))
ARM_SDK_JOINTS_23: Tuple[int, ...] = (
    (12,) + tuple(range(15, 20)) + tuple(range(22, 27))
)

URDF_JOINT_NAMES: Tuple[str, ...] = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
)

GAIN_TABLE: Dict[int, Tuple[float, float]] = {
    # Arms: the values the reference arm_sdk example uses. Do NOT raise these
    # to stiffen tracking: kp=150/kd=3 was tried on 2026-12-14 to kill the
    # ~0.17 rad gravity droop at full reach, and the arm oscillated violently.
    # The droop has to be handled by commanding past it, not by gain.
    15: (60.0, 1.5), 16: (60.0, 1.5), 17: (60.0, 1.5), 18: (60.0, 1.5),
    19: (60.0, 1.5), 20: (60.0, 1.5), 21: (60.0, 1.5),
    22: (60.0, 1.5), 23: (60.0, 1.5), 24: (60.0, 1.5), 25: (60.0, 1.5),
    26: (60.0, 1.5), 27: (60.0, 1.5), 28: (60.0, 1.5),
    # Waist holds more of the body up, so it gets 4x the gains.
    12: (240.0, 6.0), 13: (240.0, 6.0), 14: (240.0, 6.0),
}

JOINT_LIMITS: Dict[int, Tuple[float, float]] = {
    12: (-2.618, 2.618), 13: (-0.52, 0.52), 14: (-0.52, 0.52),
    15: (-3.0892, 2.6704), 16: (-1.5882, 2.2515), 17: (-2.618, 2.618),
    18: (-1.0472, 2.0944), 19: (-1.972222054, 1.972222054),
    20: (-1.614429558, 1.614429558), 21: (-1.614429558, 1.614429558),
    22: (-3.0892, 2.6704), 23: (-2.2515, 1.5882), 24: (-2.618, 2.618),
    25: (-1.0472, 2.0944), 26: (-1.972222054, 1.972222054),
    27: (-1.614429558, 1.614429558), 28: (-1.614429558, 1.614429558),
}

# Weight ramp used by the reference implementation: 1.0 over 2.0 s.
DEFAULT_WEIGHT_RATE = 0.5  # per second
DEFAULT_MAX_VELOCITY = 0.5  # rad/s, matching the reference max_joint_velocity
DEFAULT_TRAJECTORY_TIMEOUT = 1.0  # s without a new trajectory -> hold last pose

DEFAULT_TRAJECTORY_TOPIC = "/g1_arm_trajectory"
DEFAULT_ARM_SDK_TOPIC = "/arm_sdk"
DEFAULT_STATE_TOPIC = "/lowstate"
DEFAULT_ACTION_NAME = "/g1_arm_controller/follow_joint_trajectory"

# Defaults for the check applied to EVERY incoming trajectory, whatever sent it
# (execute_plan.py, MoveIt's execution manager, or the RViz Execute button).
DEFAULT_MAX_EXCURSION = 0.6      # rad any joint may travel from its current pose
DEFAULT_START_TOLERANCE = 0.10   # rad the first waypoint may differ from measured
DEFAULT_MAX_PLAN_VELOCITY = 0.6  # rad/s implied between waypoints

# Gravity feed-forward is opt-in and applies to both arms.  The right arm
# drives the bottle grasp; the left arm holds its measured pose during the
# arm_sdk session.  Left-arm feed-forward was added after the I-14 arm-sdk
# handover droop (left closed hand into the hip).
DEFAULT_GRAVITY_JOINTS: Tuple[int, ...] = tuple(range(15, 29))

# Rest pose of the built-in standing controller for the arm-sdk joints,
# measured on 2026-12-17 after a reboot.  A fresh /arm_sdk stack must start
# from this pose: with weight 0 the built-in controller owns the arms, and
# its target is this rest pose.  Starting a fresh ramp from a lifted arm lets
# the built-in controller pull it back during the ramp even if our hold
# target is fixed (docs/incidents.md I-23).  Keep the current stack engaged
# for a return from a lifted pose; do not stop and start a new stack there.
DEFAULT_HANDOVER_REST_Q: Dict[int, float] = {
    12: 0.00039, 13: -0.0005, 14: -0.0339,
    15: 0.29086, 16: 0.20498, 17: -0.02574, 18: 0.98599,
    19: 0.06331, 20: 0.05152, 21: 0.00682,
    22: 0.29013, 23: -0.20965, 24: 0.03082, 25: 0.98375,
    26: -0.10617, 27: 0.04828, 28: -0.00131,
}
DEFAULT_HANDOVER_REST_TOLERANCE = 0.10  # rad, any arm-sdk joint



# --------------------------------------------------------------------------
# Frames
# --------------------------------------------------------------------------

@dataclass
class LowCmdFrame:
    """A ``unitree_hg/LowCmd`` payload in plain numpy arrays (35 slots)."""

    mode: np.ndarray = field(default_factory=lambda: np.zeros(MOTOR_ARRAY_SIZE, dtype=np.uint8))
    q: np.ndarray = field(default_factory=lambda: np.zeros(MOTOR_ARRAY_SIZE))
    dq: np.ndarray = field(default_factory=lambda: np.zeros(MOTOR_ARRAY_SIZE))
    tau: np.ndarray = field(default_factory=lambda: np.zeros(MOTOR_ARRAY_SIZE))
    kp: np.ndarray = field(default_factory=lambda: np.zeros(MOTOR_ARRAY_SIZE))
    kd: np.ndarray = field(default_factory=lambda: np.zeros(MOTOR_ARRAY_SIZE))
    mode_machine: int = 0
    weight: float = 0.0

    def __post_init__(self) -> None:
        for name in ("mode", "q", "dq", "tau", "kp", "kd"):
            arr = np.asarray(getattr(self, name))
            if arr.shape != (MOTOR_ARRAY_SIZE,):
                raise ValueError(f"{name} must have {MOTOR_ARRAY_SIZE} slots, got {arr.shape}")

    def arm_positions(self) -> np.ndarray:
        """The commanded positions at the arm-sdk slots only."""
        return np.array([self.q[i] for i in range(MOTOR_ARRAY_SIZE) if self.kp[i] > 0.0])

    def is_released(self) -> bool:
        return self.weight <= 0.0 and not np.any(self.kp > 0.0)


def arm_sdk_joints(dof: int = NUM_G1_MOTORS) -> Tuple[int, ...]:
    if dof == 23:
        return ARM_SDK_JOINTS_23
    if dof == 29:
        return ARM_SDK_JOINTS_29
    raise ValueError(f"dof must be 23 or 29, got {dof!r}")


def build_hold_frame(
    positions: Dict[int, float],
    weight: float,
    dof: int = NUM_G1_MOTORS,
    mode_machine: int = 0,
) -> LowCmdFrame:
    """Build a frame commanding ``positions`` at the arm-sdk joints."""
    joints = arm_sdk_joints(dof)
    unknown = set(positions) - set(joints)
    if unknown:
        raise ValueError(f"joints {sorted(unknown)} are not driven by /arm_sdk for {dof} DoF")
    frame = LowCmdFrame(mode_machine=mode_machine, weight=float(weight))
    # With zero weight the arms belong to the locomotion controller again, so
    # the frame carries no gains at all -- exactly the empty final message the
    # reference arm_sdk implementation sends when it hands back.
    if weight > 0.0:
        for idx in joints:
            kp, kd = GAIN_TABLE[idx]
            frame.mode[idx] = 0x01
            frame.kp[idx] = kp
            frame.kd[idx] = kd
            frame.q[idx] = float(positions.get(idx, 0.0))
    # The weight channel: q carries the hand-over weight, nothing else.
    frame.q[WEIGHT_INDEX] = float(weight)
    return frame


def clamp_joint(idx: int, value: float) -> float:
    lo, hi = JOINT_LIMITS.get(idx, (-np.inf, np.inf))
    return float(min(max(value, lo), hi))


def handover_rest_violation(
    measured_q: Sequence[float],
    joints: Sequence[int],
    rest_q: Optional[Mapping[int, float]] = None,
    tolerance: float = DEFAULT_HANDOVER_REST_TOLERANCE,
) -> Optional[Tuple[int, float]]:
    """Worst arm-sdk joint outside the built-in rest pose, if any.

    This is the hard gate for a fresh handover (weight still below 1).  It
    returns ``(joint_index, deviation_rad)`` for the worst violation, or
    ``None`` when the arm-sdk joints are at rest.  Missing rest entries are
    ignored so the same helper works for the 23-DoF arm-sdk subset.
    """
    rest = DEFAULT_HANDOVER_REST_Q if rest_q is None else rest_q
    values = np.asarray(measured_q, dtype=float)
    worst_idx: Optional[int] = None
    worst = 0.0
    for idx in joints:
        idx = int(idx)
        if idx not in rest or idx >= values.size:
            continue
        deviation = abs(float(values[idx]) - float(rest[idx]))
        if deviation > worst:
            worst = deviation
            worst_idx = idx
    if worst_idx is not None and worst > float(tolerance):
        return worst_idx, worst
    return None


def apply_gravity_feedforward(
    frame: LowCmdFrame,
    torques: Dict[int, float],
    scale: float = 1.0,
    allowed_joints: Sequence[int] = DEFAULT_GRAVITY_JOINTS,
) -> Dict[int, float]:
    """Put model gravity torques into an active frame.

    The /arm_sdk weight channel is the hand-over blend between the built-in
    controller and this command.  Scaling the feed-forward by that weight makes
    it enter and leave with the same ramp as the position command.  ``scale``
    is an additional conservative factor; it does not change kp/kd.
    """
    if frame.weight <= 0.0 or scale <= 0.0:
        return {}
    allowed = set(int(i) for i in allowed_joints)
    applied: Dict[int, float] = {}
    for idx, torque in torques.items():
        idx = int(idx)
        if idx not in allowed or idx >= MOTOR_ARRAY_SIZE:
            continue
        if frame.kp[idx] <= 0.0:
            continue
        value = float(torque) * float(scale) * float(frame.weight)
        frame.tau[idx] = value
        applied[idx] = value
    return applied


# --------------------------------------------------------------------------
# Trajectories
# --------------------------------------------------------------------------

@dataclass
class Trajectory:
    """A joint-space trajectory in plain arrays: times (N,), positions (N, J)."""

    joint_names: List[str]
    times: np.ndarray
    positions: np.ndarray
    velocities: Optional[np.ndarray] = None

    def __post_init__(self) -> None:
        self.times = np.asarray(self.times, dtype=float).reshape(-1)
        self.positions = np.asarray(self.positions, dtype=float)
        if self.positions.ndim != 2:
            raise ValueError("positions must be 2-D (points x joints)")
        if self.positions.shape[0] != self.times.size:
            raise ValueError(
                f"{self.times.size} timestamps for {self.positions.shape[0]} points"
            )
        if self.times.size == 0:
            raise ValueError("trajectory must have at least one point")
        if np.any(np.diff(self.times) < 0.0):
            raise ValueError("timestamps must be non-decreasing")
        if self.velocities is not None:
            self.velocities = np.asarray(self.velocities, dtype=float)
            if self.velocities is not None and self.velocities.size == 0:
                self.velocities = None

    def __len__(self) -> int:
        return int(self.times.size)

    @property
    def duration(self) -> float:
        return float(self.times[-1])

    @property
    def joint_count(self) -> int:
        return int(self.positions.shape[1])

    def sample(self, t: float) -> Dict[str, float]:
        """Interpolate the trajectory at absolute time ``t`` (s)."""
        t = float(t)
        if t <= self.times[0]:
            row = self.positions[0]
        elif t >= self.times[-1]:
            row = self.positions[-1]
        else:
            hi = int(np.searchsorted(self.times, t, side="right"))
            lo = hi - 1
            span = self.times[hi] - self.times[lo]
            alpha = 0.0 if span <= 0.0 else (t - self.times[lo]) / span
            if self.velocities is not None:
                row = self._hermite(lo, hi, span, alpha)
            else:
                row = (1.0 - alpha) * self.positions[lo] + alpha * self.positions[hi]
        return {name: float(v) for name, v in zip(self.joint_names, row)}

    def _hermite(self, lo: int, hi: int, span: float, alpha: float) -> np.ndarray:
        """Cubic Hermite: honours waypoint velocities where MoveIt provides them."""
        p0, p1 = self.positions[lo], self.positions[hi]
        v0, v1 = self.velocities[lo] * span, self.velocities[hi] * span  # type: ignore[index]
        a2 = alpha * alpha
        a3 = a2 * alpha
        h00 = 2 * a3 - 3 * a2 + 1
        h10 = a3 - 2 * a2 + alpha
        h01 = -2 * a3 + 3 * a2
        h11 = a3 - a2
        return h00 * p0 + h10 * v0 + h01 * p1 + h11 * v1

    def subset(self, indices: Sequence[int]) -> "Trajectory":
        return Trajectory(
            joint_names=[self.joint_names[i] for i in indices],
            times=self.times.copy(),
            positions=self.positions[:, list(indices)].copy(),
            velocities=None if self.velocities is None else self.velocities[:, list(indices)].copy(),
        )


def trajectory_from_joint_trajectory(msg) -> Trajectory:
    """Convert a ``trajectory_msgs/JointTrajectory`` into a :class:`Trajectory`."""
    names = list(msg.joint_names)
    if not names:
        raise ValueError("JointTrajectory has no joint_names")
    if not msg.points:
        raise ValueError("JointTrajectory has no points")
    times: List[float] = []
    positions: List[List[float]] = []
    velocities: List[List[float]] = []
    any_velocity = False
    for point in msg.points:
        stamp = point.time_from_start
        times.append(float(stamp.sec) + float(stamp.nanosec) * 1e-9)
        positions.append([float(v) for v in point.positions])
        vel = [float(v) for v in point.velocities] if point.velocities else []
        if len(vel) == len(names):
            any_velocity = True
        else:
            vel = [0.0] * len(names)
        velocities.append(vel)
    return Trajectory(
        joint_names=names,
        times=np.array(times),
        positions=np.array(positions),
        velocities=np.array(velocities) if any_velocity else None,
    )



def validate_incoming_trajectory(
    trajectory: "Trajectory",
    measured: dict[str, float],
    max_excursion: float = DEFAULT_MAX_EXCURSION,
    start_tolerance: float = DEFAULT_START_TOLERANCE,
    max_velocity: float = DEFAULT_MAX_PLAN_VELOCITY,
) -> dict:
    """Reject trajectories that would move the arms dangerously.

    This runs for *every* path that reaches the robot, including the ones the
    RViz Execute button sends, so the safety story does not depend on which
    client produced the plan.

    Raises :class:`ValueError` with a human-readable reason instead of moving.
    """
    names = list(trajectory.joint_names)
    if not names:
        raise ValueError("trajectory has no joints")
    missing = [n for n in names if n not in measured]
    if missing:
        raise ValueError(f"no measured position for {missing}")

    first = {n: float(v) for n, v in zip(names, trajectory.positions[0])}
    worst_start, worst_joint = 0.0, ""
    for name, value in first.items():
        delta = abs(value - measured[name])
        if delta > worst_start:
            worst_start, worst_joint = delta, name
    if worst_start > start_tolerance:
        raise ValueError(
            f"trajectory starts {worst_start:.3f} rad from the measured pose at "
            f"{worst_joint} (limit {start_tolerance:.3f})"
        )

    peak_excursion, excursion_joint = 0.0, ""
    for name, column in zip(names, trajectory.positions.T):
        excursion = float(np.max(np.abs(column - measured[name])))
        if excursion > peak_excursion:
            peak_excursion, excursion_joint = excursion, name
    if peak_excursion > max_excursion:
        raise ValueError(
            f"{excursion_joint} would travel {peak_excursion:.3f} rad from its "
            f"current pose (limit {max_excursion:.3f})"
        )

    times = trajectory.times
    peak_velocity, velocity_joint = 0.0, ""
    for k in range(1, len(times)):
        dt = float(times[k] - times[k - 1])
        if dt <= 0.0:
            continue
        for name, column in zip(names, trajectory.positions.T):
            v = abs(float(column[k] - column[k - 1])) / dt
            if v > peak_velocity:
                peak_velocity, velocity_joint = v, name
    if peak_velocity > max_velocity:
        raise ValueError(
            f"implied velocity {peak_velocity:.3f} rad/s at {velocity_joint} "
            f"(limit {max_velocity:.3f})"
        )

    return {
        "start_deviation": worst_start,
        "peak_excursion": peak_excursion,
        "excursion_joint": excursion_joint,
        "peak_velocity": peak_velocity,
    }


# --------------------------------------------------------------------------
# Commander state machine
# --------------------------------------------------------------------------

class CommandState:
    IDLE = "idle"
    ENGAGING = "engaging"
    RUNNING = "running"
    HOLDING = "holding"
    RELEASING = "releasing"


class ArmSdkCommander:
    """Turns trajectories into ``/arm_sdk`` frames, one tick at a time.

    Pure logic: hand it the current time, the measured arm positions and the
    robot's ``mode_machine``; it hands back the frame to publish (or ``None``
    while idle). This keeps the whole safety story unit-testable.
    """

    def __init__(
        self,
        dof: int = NUM_G1_MOTORS,
        weight_rate: float = DEFAULT_WEIGHT_RATE,
        max_velocity: float = DEFAULT_MAX_VELOCITY,
        trajectory_timeout: float = DEFAULT_TRAJECTORY_TIMEOUT,
    ) -> None:
        if weight_rate <= 0.0:
            raise ValueError("weight_rate must be positive")
        if max_velocity <= 0.0:
            raise ValueError("max_velocity must be positive")
        self.dof = dof
        self.joints = arm_sdk_joints(dof)
        self.weight_rate = float(weight_rate)
        self.max_velocity = float(max_velocity)
        self.trajectory_timeout = float(trajectory_timeout)

        self.state = CommandState.IDLE
        self.weight = 0.0
        self.trajectory: Optional[Trajectory] = None
        self._trajectory_start = 0.0
        self._run_start: Optional[float] = None
        self._trajectory_received_at = 0.0
        # Pose captured for the weight ramp.  It must stay fixed: following
        # the measured pose here would make the arm_sdk side agree with a
        # built-in controller that is moving the arm, instead of holding the
        # requested start pose.
        self._engage_hold: Dict[int, float] = {}
        # Set when a client cancellation/fault must keep the arms engaged
        # (hold) rather than hand them back to the built-in controller.
        self.manual_hold = False
        # _desired is the instantaneous goal, _target the slew-limited output
        # that actually goes on the wire. Keeping them apart is what makes the
        # velocity limit meaningful.
        self._desired: Dict[int, float] = {idx: 0.0 for idx in self.joints}
        self._target: Dict[int, float] = {idx: 0.0 for idx in self.joints}
        self._measured: Dict[int, float] = {idx: 0.0 for idx in self.joints}
        self._mode_machine = 0
        self._last_tick_time: Optional[float] = None
        self.frames_emitted = 0

    # -- inputs ------------------------------------------------------------

    def set_measured(self, motor_q: Sequence[float]) -> None:
        """Feed the latest measured positions (35-slot or 29-slot array)."""
        values = np.asarray(motor_q, dtype=float)
        for idx in self.joints:
            if idx < values.size:
                self._measured[idx] = float(values[idx])
        if self.state == CommandState.IDLE:
            for idx in self.joints:
                self._target[idx] = self._measured[idx]
                self._desired[idx] = self._measured[idx]

    def set_mode_machine(self, value: int) -> None:
        self._mode_machine = int(value)

    def _capture_engage_hold(self) -> None:
        """Freeze the pose that will be held while the weight ramps in."""
        if self.trajectory is None:
            return
        # Joints not mentioned by the trajectory stay where they are measured
        # now; commanded joints hold the trajectory's first point.
        hold = {idx: float(self._measured.get(idx, self._desired[idx]))
                for idx in self.joints}
        for name, value in self.trajectory.sample(0.0).items():
            idx = self.joint_index_for(name)
            if idx in hold:
                hold[idx] = float(value)
        self._engage_hold = hold

    def submit(self, trajectory: Trajectory, now: float) -> None:
        """Queue ``trajectory``. Its clock starts when we actually take over."""
        self.trajectory = self._restrict(trajectory)
        self._trajectory_received_at = float(now)
        self.manual_hold = False
        if self.state in (CommandState.IDLE, CommandState.RELEASING):
            # The weight still has to ramp in. Starting the trajectory clock
            # now would make the arm skip the beginning of the path and slew
            # toward a later waypoint -- on hardware that is a visible jerk.
            # The clock is armed in tick() once weight reaches 1.0.
            self._capture_engage_hold()
            self.state = CommandState.ENGAGING
            self._run_start = None
        elif self.state == CommandState.ENGAGING:
            # Still ramping in: keep the ramp, just replace the path. The clock
            # is armed when the weight reaches 1.0.
            self._capture_engage_hold()
            pass
        else:
            # RUNNING or HOLDING: we already own the arms, so start the new path
            # immediately. Forgetting to leave HOLDING was a real bug -- the
            # second goal of a sequence was accepted, reported success after the
            # settle timeout, and never moved the arm.
            self.state = CommandState.RUNNING
            self._run_start = float(now)

    def motion_elapsed(self, now: float) -> float:
        """Seconds since the trajectory actually started being followed."""
        if self._run_start is None:
            return 0.0
        return float(now) - self._run_start

    def request_release(self) -> None:
        """Give the arms back (ramps the weight down, then idles)."""
        self.manual_hold = False
        if self.state in (CommandState.IDLE,):
            self.weight = 0.0
            return
        self.state = CommandState.RELEASING

    def request_hold(self) -> None:
        """Keep control and hold the measured pose (cancellation/fault).

        This is deliberately *not* :meth:`request_release`: handing a
        non-resting arm back to the built-in controller can drop it to the
        boot posture.  Take full arm_sdk authority at the measured pose
        instead, and do not auto-release this hold.
        """
        if self.state == CommandState.IDLE:
            return
        for idx in self.joints:
            self._desired[idx] = clamp_joint(
                idx, self._measured.get(idx, self._desired[idx])
            )
            self._target[idx] = self._desired[idx]
        self.weight = 1.0
        self.state = CommandState.HOLDING
        self.manual_hold = True
        self._run_start = None

    # -- helpers -----------------------------------------------------------

    def joint_index_for(self, name: str) -> int:
        """Map a URDF joint name to its motor index, or ``-1`` if unknown."""
        try:
            return URDF_JOINT_NAMES.index(name)
        except ValueError:
            return -1

    def _restrict(self, trajectory: Trajectory) -> Trajectory:
        """Keep only joints this commander is allowed to drive."""
        allowed = [i for i, n in enumerate(trajectory.joint_names)
                   if self.joint_index_for(n) in self.joints]
        if not allowed:
            raise ValueError(
                "trajectory contains no arm/waist joints; "
                f"got {trajectory.joint_names}"
            )
        return trajectory.subset(allowed)

    def _slew(self, dt: float) -> None:
        """Move ``_target`` toward ``_desired`` by at most max_velocity*dt."""
        max_step = self.max_velocity * dt
        for idx in self.joints:
            goal = clamp_joint(idx, self._desired[idx])
            current = self._target[idx]
            delta = goal - current
            if abs(delta) > max_step:
                self._target[idx] = current + (max_step if delta > 0.0 else -max_step)
            else:
                self._target[idx] = goal

    # -- the tick ----------------------------------------------------------

    def tick(
        self,
        now: float,
        measured_q: Optional[Sequence[float]] = None,
    ) -> Optional[LowCmdFrame]:
        """Advance the state machine and return the frame to publish."""
        now = float(now)
        if measured_q is not None:
            self.set_measured(measured_q)
        dt = 0.002 if self._last_tick_time is None else max(now - self._last_tick_time, 1e-6)
        self._last_tick_time = now

        if self.state == CommandState.IDLE:
            return None

        if self.state == CommandState.ENGAGING:
            self.weight = min(1.0, self.weight + self.weight_rate * dt)
            # Hold the trajectory's start pose while the weight ramps in.
            # Following the measured pose here would let a built-in move (or
            # gravity droop) drag the arm_sdk target along with it.
            for idx in self.joints:
                self._desired[idx] = clamp_joint(
                    idx,
                    self._engage_hold.get(
                        idx, self._measured.get(idx, self._desired[idx])
                    ),
                )
                self._target[idx] = self._desired[idx]
            if self.weight >= 1.0:
                self.state = CommandState.RUNNING
                # Arm the trajectory clock only now, so t=0 means "the arms are
                # actually ours". Without this the path skips its first
                # weight_ramp seconds and the arm jerks toward a later waypoint.
                self._run_start = now

        elif self.state == CommandState.RUNNING:
            assert self.trajectory is not None
            elapsed = self.motion_elapsed(now)
            if elapsed - self.trajectory.duration > self.trajectory_timeout:
                # The trajectory should have finished long ago; stop chasing it.
                self.state = CommandState.HOLDING
            else:
                desired = self.trajectory.sample(min(elapsed, self.trajectory.duration))
                for name, value in desired.items():
                    idx = self.joint_index_for(name)
                    if idx in self._desired:
                        self._desired[idx] = float(value)
            self._slew(dt)

        elif self.state == CommandState.HOLDING:
            self._slew(dt)

        elif self.state == CommandState.RELEASING:
            self.weight = max(0.0, self.weight - self.weight_rate * dt)
            if self.weight <= 0.0:
                self.state = CommandState.IDLE
                # One final empty frame so the robot knows the hand-over is done.
                self.frames_emitted += 1
                return build_hold_frame(
                    self._target, weight=0.0, dof=self.dof,
                    mode_machine=self._mode_machine,
                )

        frame = build_hold_frame(
            self._target,
            weight=self.weight,
            dof=self.dof,
            mode_machine=self._mode_machine,
        )
        self.frames_emitted += 1
        return frame

    # -- introspection -----------------------------------------------------

    @property
    def is_active(self) -> bool:
        return self.state != CommandState.IDLE

    def status(self) -> Dict[str, object]:
        return {
            "state": self.state,
            "weight": round(self.weight, 3),
            "frames": self.frames_emitted,
            "trajectory_joints": None if self.trajectory is None else self.trajectory.joint_names,
            "trajectory_duration": None if self.trajectory is None else self.trajectory.duration,
        }


# --------------------------------------------------------------------------
# ROS 2 node
# --------------------------------------------------------------------------

def _ros_imports():
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from unitree_hg.msg import LowCmd, LowState

    return (
        rclpy, Node, QoSProfile, HistoryPolicy, ReliabilityPolicy,
        JointTrajectory, JointTrajectoryPoint, LowCmd, LowState,
        FollowJointTrajectory, ActionServer, GoalResponse, CancelResponse,
    )


def make_node_class():
    """Build the node class lazily so importing this module needs no ROS."""
    (
        rclpy, Node, QoSProfile, HistoryPolicy, ReliabilityPolicy,
        JointTrajectory, JointTrajectoryPoint, LowCmd, LowState,
        FollowJointTrajectory, ActionServer, GoalResponse, CancelResponse,
    ) = _ros_imports()

    class G1TrajectoryNode(Node):
        """Replays MoveIt2 arm trajectories onto ``/arm_sdk`` at a fixed rate."""

        def __init__(self, **kwargs) -> None:
            super().__init__("g1_trajectory", **kwargs)
            self.declare_parameter("dof", NUM_G1_MOTORS)
            self.declare_parameter("trajectory_topic", DEFAULT_TRAJECTORY_TOPIC)
            self.declare_parameter("arm_sdk_topic", DEFAULT_ARM_SDK_TOPIC)
            self.declare_parameter("state_topic", DEFAULT_STATE_TOPIC)
            self.declare_parameter("rate_hz", 500.0)
            self.declare_parameter("weight_rate", DEFAULT_WEIGHT_RATE)
            self.declare_parameter("max_velocity", DEFAULT_MAX_VELOCITY)
            self.declare_parameter("trajectory_timeout", DEFAULT_TRAJECTORY_TIMEOUT)
            self.declare_parameter("auto_release_after", 5.0)
            self.declare_parameter("settle_tolerance", 0.05)
            self.declare_parameter("settle_timeout", 6.0)
            self.declare_parameter("max_excursion", DEFAULT_MAX_EXCURSION)
            self.declare_parameter("start_tolerance", DEFAULT_START_TOLERANCE)
            self.declare_parameter("max_plan_velocity", DEFAULT_MAX_PLAN_VELOCITY)
            self.declare_parameter(
                "handover_rest_tolerance", DEFAULT_HANDOVER_REST_TOLERANCE
            )
            self.declare_parameter("gravity_ff", False)
            self.declare_parameter("gravity_scale", 1.0)
            self.declare_parameter("gravity_model", "")
            self.declare_parameter("serve_action", True)
            self.declare_parameter("action_name", DEFAULT_ACTION_NAME)
            self.declare_parameter("single_publisher", True)

            dof = int(self.get_parameter("dof").value)
            self.rate_hz = float(self.get_parameter("rate_hz").value)
            self.trajectory_topic = str(self.get_parameter("trajectory_topic").value)
            self.arm_sdk_topic = str(self.get_parameter("arm_sdk_topic").value)
            self.state_topic = str(self.get_parameter("state_topic").value)
            self.auto_release_after = float(self.get_parameter("auto_release_after").value)
            self.settle_tolerance = float(self.get_parameter("settle_tolerance").value)
            self.settle_timeout = float(self.get_parameter("settle_timeout").value)
            self.max_excursion = float(self.get_parameter("max_excursion").value)
            self.start_tolerance = float(self.get_parameter("start_tolerance").value)
            self.max_plan_velocity = float(self.get_parameter("max_plan_velocity").value)
            self.handover_rest_tolerance = float(
                self.get_parameter("handover_rest_tolerance").value
            )
            if self.handover_rest_tolerance <= 0.0:
                raise ValueError(
                    "handover_rest_tolerance must be positive, got "
                    f"{self.handover_rest_tolerance}"
                )
            self.gravity_ff = bool(self.get_parameter("gravity_ff").value)
            self.gravity_scale = float(self.get_parameter("gravity_scale").value)
            self.gravity_model = str(self.get_parameter("gravity_model").value)
            if self.gravity_ff and not (0.0 < self.gravity_scale <= 1.0):
                raise ValueError(
                    f"gravity_scale must be in (0, 1], got {self.gravity_scale}"
                )

            self.commander = ArmSdkCommander(
                dof=dof,
                weight_rate=float(self.get_parameter("weight_rate").value),
                max_velocity=float(self.get_parameter("max_velocity").value),
                trajectory_timeout=float(self.get_parameter("trajectory_timeout").value),
            )

            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            # Before we become a second owner of /arm_sdk.  See
            # docs/incidents.md I-1: on 2026-12-14 a bad restart left two of
            # these nodes publishing 500 Hz frames with different targets and
            # the arm thrashed.  Nothing has been published yet at this point
            # (the timer is created below), so the wait costs nothing.
            if bool(self.get_parameter("single_publisher").value):
                self._refuse_if_someone_else_publishes()

            self.gravity = None
            if self.gravity_ff:
                # Import lazily: simulations and tests without MuJoCo can still
                # import this module, and a node started without the option
                # must not need the gravity model at all.
                from .gravity import GravityFeedforward

                self.gravity = GravityFeedforward(
                    model_path=self.gravity_model or None,
                    joints=DEFAULT_GRAVITY_JOINTS,
                )
                self.gravity_applied: Dict[int, float] = {}
                self.get_logger().info(
                    f"gravity feed-forward enabled on joints "
                    f"{list(DEFAULT_GRAVITY_JOINTS)} at scale {self.gravity_scale}"
                )
            self.cmd_pub = self.create_publisher(LowCmd, self.arm_sdk_topic, qos)
            self.create_subscription(LowState, self.state_topic, self._on_state, qos)
            self.create_subscription(
                JointTrajectory, self.trajectory_topic, self._on_trajectory, qos
            )
            self.create_timer(1.0 / self.rate_hz, self._on_timer)

            self._measured_q: Optional[List[float]] = None
            self._last_trajectory_time: Optional[float] = None
            self._idle_since: Optional[float] = None
            self.frames_published = 0

            self.action_server = None
            if bool(self.get_parameter("serve_action").value):
                self.action_name = str(self.get_parameter("action_name").value)
                self.action_server = ActionServer(
                    self,
                    FollowJointTrajectory,
                    self.action_name,
                    execute_callback=self._execute_goal,
                    goal_callback=lambda _goal: GoalResponse.ACCEPT,
                    cancel_callback=lambda _goal: CancelResponse.ACCEPT,
                )
                self.get_logger().info(f"serving action {self.action_name}")

            self.get_logger().info(
                f"{self.trajectory_topic} -> {self.arm_sdk_topic} at {self.rate_hz:.0f} Hz "
                f"({dof} DoF, {len(self.commander.joints)} arm/waist joints)"
            )

        def _refuse_if_someone_else_publishes(self) -> None:
            """Become the only publisher of ``arm_sdk_topic``, or do not run.

            ``scripts/run_g1_moveit.sh`` scans the process table for this, but a
            hand-rolled restart can slip past it -- that is exactly what
            happened on 2026-12-14 (docs/incidents.md I-1).  Two nodes at 500 Hz
            with different targets make the arm fight itself, so this is a hard
            refusal rather than a warning.

            The check waits for DDS discovery: a publisher that is already
            there only shows up in the graph after its announcement arrives.
            2 s is short, but the failure mode is a 500 Hz publisher that has
            been running for minutes, so it has announced itself long ago.  The
            weight channel is still 0 and no frame has been sent, so nothing
            happens on the robot during the wait.
            """
            deadline = time.monotonic() + 2.0
            while True:
                try:
                    # No name filter: both stacks use the node name
                    # "g1_trajectory", so comparing names would hide exactly
                    # the duplicate we are looking for.  This call happens
                    # before our own publisher exists, so every entry is
                    # somebody else.
                    others = list(
                        self.get_publishers_info_by_topic(self.arm_sdk_topic))
                except Exception as exc:  # graph API unavailable: stay permissive
                    self.get_logger().warning(
                        f"single-publisher check skipped: {exc}")
                    return
                if others:
                    names = ", ".join(sorted({i.node_name for i in others}))
                    message = (
                        f"{self.arm_sdk_topic} is already published by {names}. "
                        "Refusing to start a second owner: two of these nodes "
                        "make the arm fight itself (docs/incidents.md I-1). "
                        "Stop the other stack with "
                        "'scripts/run_g1_moveit.sh stop' first, or pass "
                        "--allow-multiple-publishers if this is deliberate.")
                    self.get_logger().error(message)
                    raise RuntimeError(message)
                if time.monotonic() >= deadline:
                    return
                time.sleep(0.1)

        # -- callbacks -----------------------------------------------------

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds / 1e9

        def _on_state(self, msg) -> None:
            self._measured_q = [float(m.q) for m in msg.motor_state]
            self.commander.set_mode_machine(int(getattr(msg, "mode_machine", 0)))

        def _measured_dict(self):
            if self._measured_q is None:
                return None
            return {name: float(self._measured_q[i])
                    for i, name in enumerate(URDF_JOINT_NAMES)}

        def _guard(self, trajectory):
            """Run the shared safety check; log and reject on failure."""
            measured = self._measured_dict()
            if measured is None:
                raise ValueError("no measured state yet")
            # I-23: a fresh /arm_sdk handover from a lifted pose lets the
            # built-in controller drag the arm toward its rest target during
            # the weight ramp.  Refuse that goal before a single frame is
            # sent.  Once the stack is engaged (weight 1) returns and retries
            # on the same stack remain allowed.
            if self.commander.weight < 1.0 - 1e-9:
                violation = handover_rest_violation(
                    self._measured_q,
                    self.commander.joints,
                    tolerance=self.handover_rest_tolerance,
                )
                if violation is not None:
                    idx, deviation = violation
                    raise ValueError(
                        "refusing fresh /arm_sdk handover: measured "
                        f"{URDF_JOINT_NAMES[idx]}={self._measured_q[idx]:+.3f} rad "
                        f"is {deviation:.3f} rad from the built-in rest pose "
                        f"{DEFAULT_HANDOVER_REST_Q[idx]:+.3f} rad "
                        f"(tolerance {self.handover_rest_tolerance:.3f} rad). "
                        "This goal was refused before a new handover or "
                        "trajectory could start. Keep the current engaged stack "
                        "for return/retry, or bring the arms to rest before "
                        "starting a new /arm_sdk stack."
                    )
            info = validate_incoming_trajectory(
                trajectory, measured,
                max_excursion=self.max_excursion,
                start_tolerance=self.start_tolerance,
                max_velocity=self.max_plan_velocity,
            )
            self.get_logger().info(
                f"plan accepted: start_dev={info['start_deviation'] * 1000:.1f}mrad "
                f"excursion={info['peak_excursion']:.3f}rad "
                f"({info['excursion_joint']}) "
                f"peak_v={info['peak_velocity']:.3f}rad/s"
            )
            return info

        def _on_trajectory(self, msg) -> None:
            try:
                trajectory = trajectory_from_joint_trajectory(msg)
            except ValueError as exc:
                self.get_logger().error(f"bad trajectory: {exc}")
                return
            try:
                self._guard(trajectory)
            except ValueError as exc:
                self.get_logger().error(f"REJECTED trajectory: {exc}")
                return
            now = self._now()
            self.commander.submit(trajectory, now)
            self._last_trajectory_time = now
            self.get_logger().info(
                f"trajectory accepted: {len(trajectory)} points, "
                f"{trajectory.duration:.2f}s, {len(trajectory.joint_names)} joints"
            )

        def _execute_goal(self, goal_handle):
            """FollowJointTrajectory: hand the goal to the commander, report back.

            The actual publishing happens on the fixed-rate timer; this callback
            only tracks progress so MoveIt2 gets truthful feedback and a result.

            Feedback fields are ``JointTrajectoryPoint`` messages, not float
            arrays -- assigning a list raises an assertion inside the generated
            message class and aborts the goal.
            """
            request = goal_handle.request
            try:
                trajectory = trajectory_from_joint_trajectory(request.trajectory)
                # Same safety net the topic path gets: applies to goals from
                # MoveIt's execution manager and from the RViz Execute button.
                self._guard(trajectory)
            except ValueError as exc:
                self.get_logger().error(f"REJECTED goal: {exc}")
                failure = FollowJointTrajectory.Result()
                failure.error_code = -1  # INVALID_GOAL
                failure.error_string = str(exc)
                goal_handle.abort()
                return failure

            now = self._now()
            self.commander.submit(trajectory, now)
            self._last_trajectory_time = now
            # The weight ramp happens before the path starts; budget for it.
            engage = 1.0 / self.commander.weight_rate
            deadline = (now + engage + trajectory.duration
                        + self.commander.trajectory_timeout + self.settle_timeout + 5.0)

            # Where the path ends: used to decide when the motion is really done.
            final_positions = {
                self.commander.joint_index_for(n): float(v)
                for n, v in trajectory.sample(trajectory.duration).items()
            }
            settle_deadline: Optional[float] = None

            try:
                while True:
                    time.sleep(0.02)
                    if goal_handle.is_cancel_requested:
                        # A safety cancel must not hand a non-home arm back to
                        # the built-in controller.  Keep /arm_sdk engaged and
                        # hold the measured pose; a deliberate stack stop is a
                        # separate operation.
                        self.get_logger().info(
                            "goal canceled by client; holding current pose "
                            "(manual hold)"
                        )
                        self.commander.request_hold()
                        goal_handle.canceled()
                        return FollowJointTrajectory.Result()

                    now_i = self._now()
                    # 0 until the weight has ramped in, so the goal does not
                    # report success before the arms have actually moved.
                    elapsed = self.commander.motion_elapsed(now_i)
                    if elapsed >= trajectory.duration:
                        # The clock says "done", but our slew limiter may still
                        # be catching up. Reporting success here would tell
                        # MoveIt the motion finished while the arm keeps moving.
                        if settle_deadline is None:
                            settle_deadline = now_i + self.settle_timeout
                        lag = 0.0
                        if self._measured_q is not None:
                            lag = max(
                                (abs(self._measured_q[i] - v)
                                 for i, v in final_positions.items() if i >= 0),
                                default=0.0,
                            )
                        if lag <= self.settle_tolerance:
                            break
                        if now_i > settle_deadline:
                            # Never report success for a motion that did not
                            # arrive: MoveIt would believe the arm is there and
                            # plan the next move from a fiction.
                            self.get_logger().error(
                                f"settle timeout: still {lag:.3f} rad from target"
                            )
                            failure = FollowJointTrajectory.Result()
                            failure.error_code = getattr(
                                FollowJointTrajectory.Result,
                                "GOAL_TOLERANCE_VIOLATED", -5,
                            )
                            failure.error_string = (
                                f"did not reach the goal: {lag:.3f} rad off"
                            )
                            goal_handle.abort()
                            return failure
                    if now_i > deadline:
                        self.get_logger().warn("goal deadline exceeded")
                        goal_handle.abort()
                        return FollowJointTrajectory.Result()

                    if self._measured_q is not None:
                        desired = trajectory.sample(min(elapsed, trajectory.duration))
                        wanted = [float(desired[n]) for n in desired]
                        actual = [
                            float(self._measured_q[self.commander.joint_index_for(n)])
                            for n in desired
                        ]
                        feedback = FollowJointTrajectory.Feedback()
                        feedback.joint_names = list(desired)
                        feedback.desired = self._point(wanted)
                        feedback.actual = self._point(actual)
                        feedback.error = self._point(
                            [w - a for w, a in zip(wanted, actual)]
                        )
                        goal_handle.publish_feedback(feedback)
            except Exception:  # pragma: no cover - never let a goal hang
                self.get_logger().error("goal execution failed", exc_info=True)
                goal_handle.abort()
                return FollowJointTrajectory.Result()

            goal_handle.succeed()
            return FollowJointTrajectory.Result()

        @staticmethod
        def _point(positions):
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in positions]
            return point

        def _on_timer(self) -> None:
            now = self._now()
            if self._measured_q is None:
                return
            # Auto-release so we never leave the arms held by a dead client.
            if (
                self.auto_release_after > 0.0
                and self.commander.state == CommandState.HOLDING
                and not self.commander.manual_hold
                and self._last_trajectory_time is not None
                and now - self._last_trajectory_time > self.auto_release_after
            ):
                self.get_logger().info("auto-releasing arms (no new trajectory)")
                self.commander.request_release()
                self._last_trajectory_time = None

            frame = self.commander.tick(now, self._measured_q)
            if frame is None:
                return
            if self.gravity is not None and self._measured_q is not None:
                try:
                    torques = self.gravity.torques(self._measured_q)
                    applied = apply_gravity_feedforward(
                        frame, torques, scale=self.gravity_scale,
                        allowed_joints=self.commander.joints,
                    )
                    if applied:
                        self.gravity_applied = applied
                except Exception:  # never let feed-forward break the PD loop
                    self.get_logger().error(
                        "gravity feed-forward failed; disabling it", exc_info=True
                    )
                    self.gravity = None
            self.cmd_pub.publish(self._to_msg(frame))
            self.frames_published += 1

        def _to_msg(self, frame: LowCmd):
            msg = LowCmd()
            msg.mode_pr = 0
            msg.mode_machine = int(frame.mode_machine)
            for i in range(MOTOR_ARRAY_SIZE):
                mc = msg.motor_cmd[i]
                mc.mode = int(frame.mode[i])
                mc.q = float(frame.q[i])
                mc.dq = float(frame.dq[i])
                mc.tau = float(frame.tau[i])
                mc.kp = float(frame.kp[i])
                mc.kd = float(frame.kd[i])
            return msg

        def shutdown(self) -> None:
            self.get_logger().info(
                f"publishing release ramp ({self.frames_published} frames sent so far)"
            )
            self.commander.request_release()
            steps = int(1.0 / self.commander.weight_rate * self.rate_hz) + 5
            period = 1.0 / self.rate_hz
            for _ in range(steps):
                now = self._now()
                frame = self.commander.tick(now, self._measured_q)
                if frame is None:
                    break
                self.cmd_pub.publish(self._to_msg(frame))
                time.sleep(period)
            self.get_logger().info("arms released")
            if self.action_server is not None:
                self.action_server.destroy()
                self.action_server = None

    return G1TrajectoryNode


G1TrajectoryNode = None  # populated on first use


def get_node_class():
    global G1TrajectoryNode
    if G1TrajectoryNode is None:
        G1TrajectoryNode = make_node_class()
    return G1TrajectoryNode


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--dof", type=int, choices=(23, 29), default=29)
    p.add_argument("--trajectory-topic", default=DEFAULT_TRAJECTORY_TOPIC)
    p.add_argument("--arm-sdk-topic", default=DEFAULT_ARM_SDK_TOPIC)
    p.add_argument("--rate-hz", type=float, default=500.0)
    p.add_argument("--max-velocity", type=float, default=DEFAULT_MAX_VELOCITY,
                   help="per-joint slew limit in rad/s")
    p.add_argument("--max-excursion", type=float, default=DEFAULT_MAX_EXCURSION,
                   help="max rad any joint may travel from its current pose")
    p.add_argument("--max-plan-velocity", type=float, default=DEFAULT_MAX_PLAN_VELOCITY,
                   help="max implied rad/s in an accepted trajectory")
    p.add_argument("--handover-rest-tolerance", type=float,
                   default=DEFAULT_HANDOVER_REST_TOLERANCE,
                   help="max rad any arm-sdk joint may differ from the built-in "
                        "rest pose before a fresh weight=0 handover is refused")
    p.add_argument("--gravity-ff", action="store_true",
                   help="add model gravity torque on both arms to motor_cmd[].tau; "
                        "does not change kp/kd")
    p.add_argument("--gravity-scale", type=float, default=1.0,
                   help="scale in (0, 1] on the model gravity feed-forward")
    p.add_argument("--gravity-model", default="",
                   help="G1 MJCF for gravity torques (default: Unitree's "
                        "g1_29dof_with_hand_rev_1_0.xml next to the URDF)")
    p.add_argument("--weight-rate", type=float, default=DEFAULT_WEIGHT_RATE,
                   help="arm_sdk hand-over ramp, weight per second")
    p.add_argument("--trajectory-timeout", type=float, default=DEFAULT_TRAJECTORY_TIMEOUT)
    p.add_argument("--auto-release-after", type=float, default=5.0,
                   help="release the arms after N s without a new goal (0 disables)")
    p.add_argument("--no-action", action="store_true", help="do not serve FollowJointTrajectory")
    p.add_argument("--allow-multiple-publishers", action="store_true",
                   help="skip the single-owner check on the arm_sdk topic "
                        "(default: refuse to run if another node publishes there)")
    p.add_argument("--dry-run", action="store_true", help="print one frame and exit")
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.dry_run:
        commander = ArmSdkCommander(dof=args.dof)
        commander.set_measured(np.zeros(MOTOR_ARRAY_SIZE))
        frame = build_hold_frame({i: 0.0 for i in commander.joints}, 1.0, dof=args.dof)
        for idx in commander.joints:
            print(f"{idx:2d} {URDF_JOINT_NAMES[idx]:28s} kp={frame.kp[idx]:6.1f} kd={frame.kd[idx]:4.1f}")
        print(f"weight channel: motor_cmd[{WEIGHT_INDEX}].q = {frame.q[WEIGHT_INDEX]}")
        return 0

    rclpy = _ros_imports()[0]
    node_class = get_node_class()
    rclpy.init()
    # Overrides must be present at construction time: the node reads its
    # parameters in __init__, so set_parameters() afterwards would be too late
    # (and silently ignored for anything that shapes the control loop).
    overrides = [
        _make_param("dof", args.dof),
        _make_param("trajectory_topic", args.trajectory_topic),
        _make_param("arm_sdk_topic", args.arm_sdk_topic),
        _make_param("rate_hz", args.rate_hz),
        _make_param("max_velocity", args.max_velocity),
        _make_param("weight_rate", args.weight_rate),
        _make_param("trajectory_timeout", args.trajectory_timeout),
        _make_param("auto_release_after", args.auto_release_after),
        _make_param("max_excursion", args.max_excursion),
        _make_param("max_plan_velocity", args.max_plan_velocity),
        _make_param("handover_rest_tolerance", args.handover_rest_tolerance),
        _make_param("gravity_ff", args.gravity_ff),
        _make_param("gravity_scale", args.gravity_scale),
        _make_param("gravity_model", args.gravity_model),
        _make_param("serve_action", not args.no_action),
        _make_param("single_publisher", not args.allow_multiple_publishers),
    ]
    node = node_class(parameter_overrides=overrides)
    # The action server's execute callback blocks while a goal runs, so a
    # single-threaded executor would starve the timer that publishes commands.
    from rclpy.executors import MultiThreadedExecutor

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def _make_param(name: str, value):
    from rclpy.parameter import Parameter

    return Parameter(name, value=value)


if __name__ == "__main__":
    sys.exit(main())
