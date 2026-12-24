#!/usr/bin/env python3
"""Drive the Dex3-1 hands over ``/dex3/{left,right}/cmd``.

The hands are *not* part of ``/lowstate``: ``/lowstate`` carries 35 motor slots
but only 0-28 are real body motors, the rest are zeros. Each Dex3-1 is a
separate DDS device with its own 7 motors, reached through two topics::

    /dex3/left/cmd          unitree_hg/HandCmd    -> this node publishes
    /dex3/left/state        unitree_hg/HandState  <- 7 motors + press sensor
    /lf/dex3/left/state     same data at ~9 Hz

(rmw_cyclonedds maps ROS ``/dex3/left/cmd`` onto the robot's raw DDS topic
``rt/dex3/left/cmd``, which is why the leading ``rt`` is absent here.)

Command layout, from Unitree's ``g1_dex3_example.cpp``: ``motor_cmd[7]`` in URDF
order -- ``thumb_0, thumb_1, thumb_2, middle_0, middle_1, index_0, index_1`` --
position-controlled through ``q`` with ``kp`` / ``kd``. ``mode`` is a bitfield:
low 4 bits are the motor id, bits 4-6 the status (``0x01`` = enabled), bit 7 a
timeout flag. So the enabled mode byte for motor *i* is ``i | 0x10``.

Why a bridge instead of letting the caller publish directly:

* **Slew limit.** A step command to a 7-motor hand with ``kp=1.5`` is a small
  impact, but repeated impacts are how fingers get worn out. Everything is
  ramped at ``max_velocity``.
* **Start from the measured pose.** The first command of a motion is the
  measured ``q``, not the target, so nothing jumps.
* **Stall detection.** Position control gives a free grasp signal: while
  closing, if ``q`` stops following the command the fingers are on an object.
  That is more reliable here than ``press_sensor_state``, which is present but
  uncalibrated on this unit.
* **Motor fault detection.** ``HandState.motor_state[i]`` also reports the
  motor ``mode`` and ``motorstate``.  A healthy Dex3 motor has ``mode == 1``
  and ``motorstate == 0``.  In the 2026-12-21 run the right thumb motor tripped
  its protection while closing (``mode=0, motorstate=512``): the thumb could
  not move, but the position-only stall test still reported ``grasped`` and
  the arm stack treated the close as a success.  A fault that appears during a
  motion now aborts it with a ``hand fault:`` message, and a close that ends
  with any motor not in ``mode=1 / motorstate=0`` reports ``hand fault:`` with
  ``success=False`` even if the healthy fingers reached the target.  That
  keeps a fault from being counted as a grasp while still letting a retrace
  close the healthy fingers before the reverse approach.  A close *before*
  a grasp is additionally refused by ``run_live_grasp`` when a fault is
  already present.
* **Gentle closing.** ``close_velocity`` (default 0.5 rad/s) is separate from
  ``max_velocity`` (1.0 rad/s, used for opening).  Lowering the closing speed
  reduces the impact when the fingers meet the bottle; the thumb protection
  above occurred while closing at 1.0 rad/s.
* **Contact-limited closing and gentle hold (I-58).**  Even at 0.5 rad/s the
  close ramp kept advancing after the fingers were blocked, leaving the thumb
  about 1.0 rad short of its closed target; it tripped protection ~1 s after
  the close was reported.  While closing, each joint's command may lead its
  measured angle by at most ``close_max_lead`` (default 0.35 rad), so a blocked
  finger cannot build up a full closed-target error.  When a grasp is detected
  the command is backed off to ``measured + grasp_hold_preload`` toward closed
  (default 0.25 rad) and held for a short settle instead of leaving the closed
  target on the stalled fingers.  This keeps the contact force bounded while
  the grasp is held.
* **Bounded motion.** Every service call has a timeout, and nothing is ever
  published while idle -- a dead node leaves the hand where it was, which is the
  safe failure for a hand that is holding an object.

Services (``std_srvs/SetBool``)::

    # close until the fingers stall (grasp) or the closed pose is reached
    ros2 service call /g1_hand/left/grip std_srvs/srv/SetBool "{data: true}"
    # open fully
    ros2 service call /g1_hand/left/grip std_srvs/srv/SetBool "{data: false}"

The response is sent when the motion finishes, so a caller learns whether
something was actually grabbed.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, Optional, Sequence, Tuple

from g1_core.robot_model import (
    FINGER_NAMES as FINGERS,
    LEFT_HAND_JOINTS,
    RIGHT_HAND_JOINTS,
)

SIDES: Tuple[str, ...] = ("left", "right")

JOINT_NAMES: Dict[str, Tuple[str, ...]] = {
    "left": LEFT_HAND_JOINTS,
    "right": RIGHT_HAND_JOINTS,
}

#: URDF position limits, same order as :data:`FINGERS`. The right hand is the
#: mirror image: the thumb flexes negative and the fingers flex positive.
LIMITS: Dict[str, Tuple[Tuple[float, float], ...]] = {
    "left": (
        (-1.04719755, 1.04719755),
        (-0.61086523, 1.04719755),
        (0.0, 1.74532925),
        (-1.57079632, 0.0),
        (-1.74532925, 0.0),
        (-1.57079632, 0.0),
        (-1.74532925, 0.0),
    ),
    "right": (
        (-1.04719755, 1.04719755),
        (-1.04719755, 0.61086523),
        (-1.74532925, 0.0),
        (0.0, 1.57079632),
        (0.0, 1.74532925),
        (0.0, 1.57079632),
        (0.0, 1.74532925),
    ),
}

#: Fully extended. Every joint at 0 is inside both hands' limits.
OPEN: Dict[str, Tuple[float, ...]] = {side: (0.0,) * 7 for side in SIDES}

#: The pose both hands rest in when nothing commands them, measured on this
#: robot (2026-12-12). It stops just short of the URDF limits, which is what the
#: firmware itself does, so it presses the fingers against each other only
#: lightly -- use it as the "closed" target instead of the mechanical limit.
CLOSED: Dict[str, Tuple[float, ...]] = {
    "left": (-0.029, 0.916, 1.498, -1.472, -1.666, -1.454, -1.693),
    "right": (-0.026, -0.983, -1.622, 1.536, 1.712, 1.541, 1.708),
}

#: After a close detects contact (``grasped``), the backed-off hold command is
#: sent for this long so the firmware settles on it before the service returns.
GRASP_HOLD_SETTLE_S = 0.25

#: Joint indices (``FINGERS`` order) belonging to the thumb.
THUMB_JOINTS = (0, 1, 2)
#: Longest accepted I-64 staged-close thumb delay (seconds).
MAX_CLOSE_THUMB_DELAY_S = 2.0


def close_stage_pending(elapsed_s: float, thumb_delay_s: float) -> bool:
    """True while a staged close is still holding the thumb back.

    I-64 (2026-12-23): the real hand pushed a free-standing bottle away during
    a simultaneous close.  Closing the index/middle fingers first and the
    thumb a moment later lets the fingers form the front/right stop before the
    thumb (behind the bottle) pushes it into them.  A delay of 0 keeps the
    original simultaneous close.
    """
    delay = float(thumb_delay_s)
    if (
        not math.isfinite(delay)
        or delay < 0.0
        or delay > MAX_CLOSE_THUMB_DELAY_S
    ):
        raise ValueError(
            "thumb close delay must be in [0, "
            f"{MAX_CLOSE_THUMB_DELAY_S:g}] s, got {thumb_delay_s!r}"
        )
    return delay > 0.0 and float(elapsed_s) < delay


def stage_close_command(
    commanded: Sequence[float],
    target: Sequence[float],
    max_velocity: float,
    period: float,
    *,
    elapsed_s: float,
    thumb_delay_s: float,
) -> Tuple[float, ...]:
    """Slew a closing command while optionally holding the thumb back.

    The non-thumb fingers start immediately; the thumb keeps its current
    commanded value until ``thumb_delay_s`` has elapsed, then slews normally.
    """
    next_command = list(
        slew(commanded, target, float(max_velocity) * float(period))
    )
    if close_stage_pending(elapsed_s, thumb_delay_s):
        for index in THUMB_JOINTS:
            next_command[index] = float(commanded[index])
    return tuple(next_command)


def mode_bits(motor_id: int, status: int = 1, timeout: int = 0) -> int:
    """The ``HandCmd.motor_cmd[i].mode`` byte.

    ``status=1`` enables the motor; ``timeout=1`` is what Unitree's ``stop``
    command sets alongside ``kp=kd=0`` to release a hand.
    """
    return (motor_id & 0x0F) | ((status & 0x07) << 4) | ((timeout & 0x01) << 7)


def clamp(q: Sequence[float], side: str) -> Tuple[float, ...]:
    """Project a 7-vector into the side's URDF limits."""
    return tuple(
        min(max(float(v), lo), hi) for v, (lo, hi) in zip(q, LIMITS[side])
    )


def slew(current: Sequence[float], target: Sequence[float], max_step: float) -> Tuple[float, ...]:
    """Move each joint toward ``target`` by at most ``max_step``.

    Never overshoots: a joint closer than ``max_step`` lands exactly on target,
    so a finished motion is bit-identical to the requested pose.
    """
    if max_step <= 0.0:
        raise ValueError("max_step must be positive")
    out = []
    for c, t in zip(current, target):
        d = float(t) - float(c)
        if abs(d) <= max_step:
            out.append(float(t))
        else:
            out.append(float(c) + max_step * (1.0 if d > 0 else -1.0))
    return tuple(out)


def max_error(measured: Sequence[float], commanded: Sequence[float]) -> float:
    return max(abs(float(a) - float(b)) for a, b in zip(measured, commanded))


def stalled(
    measured: Sequence[float],
    commanded: Sequence[float],
    velocities: Sequence[float],
    stall_error: float,
    stall_velocity: float,
) -> bool:
    """True when the fingers stopped following the command.

    A finger that is against an object keeps a large position error while its
    velocity goes to zero. A finger that is merely slow still has a velocity in
    the commanded direction, which is why both conditions are required.
    """
    err = max_error(measured, commanded)
    speed = max(abs(float(v)) for v in velocities) if velocities else 0.0
    return err > stall_error and speed < stall_velocity


def settled(
    at_target: bool,
    err: float,
    speed: float,
    settle_error: float,
    stall_velocity: float,
    still_for: float,
    still_time: float,
) -> bool:
    """True when a motion is over: the ramp finished and the fingers stopped.

    ``at_target`` is part of the contract on purpose. On the first control tick
    ``commanded`` equals the measured pose, so ``err`` is zero before anything
    has moved; testing ``err`` alone ends every motion instantly.
    """
    if not at_target:
        return False
    if err < settle_error:
        return True
    return speed < stall_velocity and still_for >= still_time


@dataclass
class Motion:
    """One open/close request in flight."""

    side: str
    target: Tuple[float, ...]
    closing: bool
    deadline: float
    commanded: Tuple[float, ...]
    started_at: float = 0.0
    max_velocity: float = 1.0
    faults_at_start: Tuple["MotorFault", ...] = ()
    hold_target: Optional[Tuple[float, ...]] = None
    hold_until: Optional[float] = None
    still_since: Optional[float] = None
    stall_since: Optional[float] = None
    done: threading.Event = field(default_factory=threading.Event)
    grasped: bool = False
    message: str = ""
    ever_stalled: bool = False


@dataclass(frozen=True)
class MotorFault:
    """A hand motor that is not in the healthy ``mode=1, motorstate=0`` state."""

    index: int
    name: str
    mode: int
    motorstate: int

    def describe(self) -> str:
        return (
            f"{self.name} (index {self.index}) mode={self.mode} "
            f"motorstate={self.motorstate}"
        )


def motor_faults(
    modes: Sequence[int], motorstates: Sequence[int]
) -> Tuple[MotorFault, ...]:
    """Return the hand motors that are not enabled and fault-free.

    ``HandState.motor_state`` is in :data:`FINGERS` order; a healthy motor has
    ``mode == 1`` and ``motorstate == 0`` (same convention as ``arm_health``).
    """
    modes = tuple(int(value) for value in modes)
    motorstates = tuple(int(value) for value in motorstates)
    if len(modes) != len(FINGERS) or len(motorstates) != len(FINGERS):
        raise ValueError(
            f"expected {len(FINGERS)} hand motors, got {len(modes)} modes and "
            f"{len(motorstates)} motorstates"
        )
    faults = []
    for index, name in enumerate(FINGERS):
        mode = modes[index]
        motorstate = motorstates[index]
        if mode != 1 or motorstate != 0:
            faults.append(
                MotorFault(
                    index=index, name=name, mode=mode, motorstate=motorstate
                )
            )
    return tuple(faults)


def format_motor_faults(faults: Sequence[MotorFault]) -> str:
    """Human-readable one-line summary; ``none`` when the hand is healthy."""
    if not faults:
        return "none"
    return "; ".join(fault.describe() for fault in faults)


def grip_succeeded(message: str) -> bool:
    """Whether a grip service message counts as a completed motion.

    ``hand fault:`` and ``timeout`` are failures.  ``grasped``, ``closed
    without contact`` and ``open (...)`` are completed motions; an open with a
    pre-existing fault still starts with ``open`` so ``--release-hand`` can
    free the healthy fingers, while the fault remains visible in the message.
    """
    text = str(message or "")
    return bool(text) and not text.startswith(("timeout", "hand fault"))


def limit_lead(
    command: Sequence[float],
    measured: Sequence[float],
    max_lead: float,
    side: str,
) -> Tuple[float, ...]:
    """Clamp each closing command to at most ``max_lead`` ahead of measured.

    A finger blocked by an object keeps its measured angle while the ramp keeps
    advancing the command, building a large sustained position error and motor
    load.  Capping the lead keeps the contact force bounded without stopping a
    free finger (which tracks the ramp closely).  ``max_lead`` must exceed the
    stall threshold so contact is still detectable.
    """
    max_lead = float(max_lead)
    if not math.isfinite(max_lead) or max_lead < 0.0:
        raise ValueError(f"max_lead must be finite and >= 0, got {max_lead!r}")
    command = tuple(float(v) for v in command)
    measured = tuple(float(v) for v in measured)
    if len(command) != len(FINGERS) or len(measured) != len(FINGERS):
        raise ValueError(
            f"expected {len(FINGERS)} joints, got {len(command)} commands and "
            f"{len(measured)} measured"
        )
    out = []
    for wanted, actual in zip(command, measured):
        lead = wanted - actual
        if lead > max_lead:
            lead = max_lead
        elif lead < -max_lead:
            lead = -max_lead
        out.append(actual + lead)
    return clamp(out, side)


def grasp_hold_command(
    measured: Sequence[float],
    target: Sequence[float],
    preload: float,
    side: str,
) -> Tuple[float, ...]:
    """Build the backed-off hold target after a close stalls on an object.

    Each joint is commanded at most ``preload`` beyond its measured angle
    toward the closed target (or exactly the target if it is closer than that).
    This keeps a gentle clamping preload on the object instead of leaving the
    full closed target on a stalled finger.
    """
    preload = float(preload)
    if not math.isfinite(preload) or preload < 0.0:
        raise ValueError(f"preload must be finite and >= 0, got {preload!r}")
    measured = tuple(float(v) for v in measured)
    target = tuple(float(v) for v in target)
    if len(measured) != len(FINGERS) or len(target) != len(FINGERS):
        raise ValueError(
            f"expected {len(FINGERS)} joints, got {len(measured)} measured and "
            f"{len(target)} targets"
        )
    out = []
    for actual, wanted in zip(measured, target):
        delta = wanted - actual
        if abs(delta) <= preload:
            out.append(wanted)
        else:
            out.append(actual + (preload if delta > 0.0 else -preload))
    return clamp(out, side)


# --------------------------------------------------------------------------
# ROS node
# --------------------------------------------------------------------------

def _ros_main(argv: Optional[Sequence[str]] = None) -> int:  # pragma: no cover
    import argparse

    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from std_srvs.srv import SetBool
    from unitree_hg.msg import HandCmd, HandState, MotorCmd

    class HandBridge(Node):
        def __init__(self) -> None:
            super().__init__("g1_hand")
            self.declare_parameter("left_cmd_topic", "/dex3/left/cmd")
            self.declare_parameter("right_cmd_topic", "/dex3/right/cmd")
            self.declare_parameter("left_state_topic", "/dex3/left/state")
            self.declare_parameter("right_state_topic", "/dex3/right/state")
            self.declare_parameter("rate_hz", 100.0)
            self.declare_parameter("kp", 1.5)
            self.declare_parameter("kd", 0.1)
            self.declare_parameter("max_velocity", 1.0)      # rad/s per joint
            self.declare_parameter("close_velocity", 0.5)    # rad/s per joint
            self.declare_parameter("close_max_lead", 0.35)   # rad, contact cap
            self.declare_parameter("grasp_hold_preload", 0.25)  # rad
            # I-64: dynamic typing so a manual launch with -p close_thumb_delay:=1
            # (INTEGER) is accepted instead of failing the DOUBLE type check;
            # execute passes a decimal literal and the value is float()'d below.
            self.declare_parameter("close_thumb_delay", 0.0, ParameterDescriptor(dynamic_typing=True))  # s, staged close
            self.declare_parameter("stall_error", 0.20)      # rad
            self.declare_parameter("stall_velocity", 0.15)   # rad/s
            self.declare_parameter("stall_time", 0.25)       # s
            self.declare_parameter("settle_error", 0.06)     # rad
            self.declare_parameter("still_time", 0.30)       # s
            self.declare_parameter("grasp_timeout", 8.0)     # s, hard cap
            self.declare_parameter("publish_state", True)
            self.declare_parameter("state_rate_hz", 20.0)
            self.declare_parameter("joint_states_topic", "/joint_states")

            gp = self.get_parameter
            self.kp = float(gp("kp").value)
            self.kd = float(gp("kd").value)
            self.max_velocity = float(gp("max_velocity").value)
            self.close_velocity = float(gp("close_velocity").value)
            self.close_max_lead = float(gp("close_max_lead").value)
            self.grasp_hold_preload = float(gp("grasp_hold_preload").value)
            self.close_thumb_delay = float(gp("close_thumb_delay").value)
            for name, value in (
                ("max_velocity", self.max_velocity),
                ("close_velocity", self.close_velocity),
            ):
                if not math.isfinite(value) or value <= 0.0:
                    raise ValueError(f"{name} must be positive, got {value!r}")
            self.stall_error = float(gp("stall_error").value)
            if (
                not math.isfinite(self.close_max_lead)
                or self.close_max_lead <= self.stall_error
            ):
                raise ValueError(
                    "close_max_lead must be finite and greater than "
                    f"stall_error ({self.stall_error}), got "
                    f"{self.close_max_lead!r}"
                )
            if (
                not math.isfinite(self.grasp_hold_preload)
                or self.grasp_hold_preload < 0.0
                or self.grasp_hold_preload > self.close_max_lead
            ):
                raise ValueError(
                    "grasp_hold_preload must be in [0, close_max_lead="
                    f"{self.close_max_lead}], got {self.grasp_hold_preload!r}"
                )
            if (
                not math.isfinite(self.close_thumb_delay)
                or self.close_thumb_delay < 0.0
                or self.close_thumb_delay > MAX_CLOSE_THUMB_DELAY_S
            ):
                raise ValueError(
                    "close_thumb_delay must be in [0, "
                    f"{MAX_CLOSE_THUMB_DELAY_S:g}] s, got "
                    f"{self.close_thumb_delay!r}"
                )
            self.stall_velocity = float(gp("stall_velocity").value)
            self.stall_time = float(gp("stall_time").value)
            self.settle_error = float(gp("settle_error").value)
            self.still_time = float(gp("still_time").value)
            self.grasp_timeout = float(gp("grasp_timeout").value)
            self.publish_state = bool(gp("publish_state").value)
            self.state_period = 1.0 / max(float(gp("state_rate_hz").value), 1.0)
            self._last_state = 0.0
            rate = float(gp("rate_hz").value)
            if rate <= 0.0:
                raise ValueError("rate_hz must be positive")

            self.group = ReentrantCallbackGroup()
            self.motions: Dict[str, Motion] = {}
            self.measured: Dict[str, Optional[Tuple[float, ...]]] = {s: None for s in SIDES}
            self.velocities: Dict[str, Tuple[float, ...]] = {s: (0.0,) * 7 for s in SIDES}
            self.motor_faults: Dict[str, Tuple[MotorFault, ...]] = {
                s: () for s in SIDES
            }
            self._logged_faults: Dict[str, Tuple[MotorFault, ...]] = {
                s: () for s in SIDES
            }
            self.cmd_pub = {}
            self.state_pub = {}
            self._lock = threading.Lock()

            for side in SIDES:
                self.cmd_pub[side] = self.create_publisher(
                    HandCmd, str(gp(f"{side}_cmd_topic").value), 10
                )
                self.create_subscription(
                    HandState,
                    str(gp(f"{side}_state_topic").value),
                    self._make_state_cb(side),
                    1,
                    callback_group=self.group,
                )
                if self.publish_state:
                    self.state_pub[side] = self.create_publisher(
                        JointState, f"/g1_hand/{side}/state", 10
                    )
                self.create_service(
                    SetBool,
                    f"/g1_hand/{side}/grip",
                    self._make_grip_cb(side),
                    callback_group=self.group,
                )
                # A grasp usually needs a pose that is neither open nor shut: the
                # fingers have to be half curled before they go down to an object
                # on a table, or the extended fingers reach the table top first.
                self.create_subscription(
                    Float64MultiArray,
                    f"/g1_hand/{side}/target",
                    self._make_target_cb(side),
                    10,
                    callback_group=self.group,
                )

            if self.publish_state:
                # robot_state_publisher merges joint states by name, so adding
                # the 14 finger joints here is enough to make RViz show the real
                # finger pose: without it they sit at 0 (open) no matter what
                # the hand is doing.
                self.joint_state_pub = self.create_publisher(
                    JointState, str(gp("joint_states_topic").value), 10
                )
            else:
                self.joint_state_pub = None

            self.create_timer(1.0 / rate, self._tick, callback_group=self.group)
            self.get_logger().info(
                f"Dex3 bridge ready: kp={self.kp} kd={self.kd} "
                f"vmax={self.max_velocity} rad/s, close_v={self.close_velocity} "
                f"rad/s, lead<={self.close_max_lead} rad, "
                f"hold_preload={self.grasp_hold_preload} rad, "
                f"stall>{self.stall_error} rad "
                f"@{self.stall_time}s"
            )

        # -- feedback ---------------------------------------------------
        def _make_state_cb(self, side: str):
            def cb(msg: HandState) -> None:
                q = tuple(float(m.q) for m in msg.motor_state)
                v = tuple(float(m.dq) for m in msg.motor_state)
                modes = tuple(int(m.mode) for m in msg.motor_state)
                motorstates = tuple(int(m.motorstate) for m in msg.motor_state)
                try:
                    faults = motor_faults(modes, motorstates)
                except ValueError as exc:
                    self.get_logger().warn(
                        f"{side}: ignoring malformed hand motor state: {exc}"
                    )
                    return
                self.measured[side] = q
                self.velocities[side] = v
                self.motor_faults[side] = faults
                if faults != self._logged_faults[side]:
                    if faults:
                        self.get_logger().warn(
                            f"{side}: HAND FAULT: {format_motor_faults(faults)}"
                        )
                    else:
                        self.get_logger().info(
                            f"{side}: hand motor faults cleared"
                        )
                    self._logged_faults[side] = faults

            return cb

        def _publish_state(self, side: str) -> None:
            pub = self.state_pub.get(side)
            q = self.measured[side]
            if pub is None or q is None:
                return
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(JOINT_NAMES[side])
            js.position = list(q)
            pub.publish(js)

        def _publish_joint_states(self) -> None:
            """One combined message at ``state_rate_hz``.

            The command loop runs at 100 Hz, which is far more than a joint
            state needs; publishing both hands at 100 Hz would drown
            ``/joint_states`` that the state bridge already fills at ~500 Hz.
            """
            if self.joint_state_pub is None:
                return
            now = time.monotonic()
            if now - self._last_state < self.state_period:
                return
            names, positions = [], []
            for side in SIDES:
                q = self.measured[side]
                if q is None:
                    continue
                names.extend(JOINT_NAMES[side])
                positions.extend(q)
            if not names:
                return
            self._last_state = now
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = names
            js.position = list(positions)
            self.joint_state_pub.publish(js)

        def _send(self, side: str, q: Sequence[float]) -> None:
            msg = HandCmd()
            msg.reserve = [0, 0, 0, 0]
            for i, value in enumerate(q):
                cmd = MotorCmd()
                cmd.mode = mode_bits(i)
                cmd.q = float(value)
                cmd.dq = 0.0
                cmd.tau = 0.0
                cmd.kp = self.kp
                cmd.kd = self.kd
                cmd.reserve = 0
                msg.motor_cmd.append(cmd)
            self.cmd_pub[side].publish(msg)

        # -- service ----------------------------------------------------
        def _make_grip_cb(self, side: str):
            def cb(request: SetBool.Request, response: SetBool.Response):
                with self._lock:
                    if side in self.motions:
                        response.success = False
                        response.message = f"{side} hand is busy"
                        return response
                    measured = self.measured[side]
                    if measured is None:
                        response.success = False
                        response.message = f"no {side} hand state yet"
                        return response
                    target = clamp(CLOSED[side] if request.data else OPEN[side], side)
                    existing = self.motor_faults[side]
                    if request.data and existing:
                        # Do NOT refuse outright: retrace still needs the
                        # healthy fingers closed before the reverse approach
                        # (an open hand can contact the hip near rest).  The
                        # close runs, but ends with a ``hand fault:`` message
                        # and success=False, so it can never be counted as a
                        # grasp or a verified hand home.
                        self.get_logger().warn(
                            f"{side}: closing with a pre-existing hand fault "
                            f"({format_motor_faults(existing)}); the faulted "
                            "motor will not move and the result will not be "
                            "reported as a grasp"
                        )
                    velocity = (
                        self.close_velocity if request.data else self.max_velocity
                    )
                    # Budget the time from the distance actually to travel: a
                    # fixed timeout is either too tight for a full sweep or too
                    # loose to catch a stuck finger.
                    travel = max(abs(t - m) for t, m in zip(target, measured))
                    budget = travel / velocity + self.still_time + 1.0
                    if request.data:
                        budget += self.close_thumb_delay
                    budget = min(max(budget, 2.0), self.grasp_timeout)
                    now = time.monotonic()
                    motion = Motion(
                        side=side,
                        target=target,
                        closing=bool(request.data),
                        deadline=now + budget,
                        commanded=measured,
                        started_at=now,
                        max_velocity=velocity,
                        faults_at_start=existing,
                    )
                    self.motions[side] = motion
                self.get_logger().info(
                    f"{side}: {'closing' if motion.closing else 'opening'} "
                    f"from {tuple(round(v, 3) for v in measured)} at "
                    f"{motion.max_velocity:.2f} rad/s"
                    + (
                        f" (thumb delayed {self.close_thumb_delay:.2f}s)"
                        if motion.closing and self.close_thumb_delay > 0.0
                        else ""
                    )
                )
                motion.done.wait(budget + 1.0)
                response.success = grip_succeeded(motion.message)
                response.message = motion.message or "no result (waited too long)"
                return response

            return cb

        def _make_target_cb(self, side: str):
            """Drive the fingers to an explicit pose (7 values, URDF order)."""

            def cb(msg: "Float64MultiArray") -> None:
                if len(msg.data) != len(FINGERS):
                    self.get_logger().warn(
                        f"{side}: target needs {len(FINGERS)} values, got "
                        f"{len(msg.data)} -- ignored"
                    )
                    return
                if not all(math.isfinite(float(v)) for v in msg.data):
                    self.get_logger().warn(f"{side}: non-finite target -- ignored")
                    return
                target = clamp(tuple(float(v) for v in msg.data), side)
                with self._lock:
                    if side in self.motions:
                        self.get_logger().warn(f"{side} hand is busy, target ignored")
                        return
                    measured = self.measured[side]
                    if measured is None:
                        self.get_logger().warn(f"no {side} hand state yet")
                        return
                    existing = self.motor_faults[side]
                    if existing:
                        self.get_logger().warn(
                            f"{side}: hand fault present "
                            f"({format_motor_faults(existing)}); moving only "
                            "the healthy motors to the target"
                        )
                    travel = max(abs(t - m) for t, m in zip(target, measured))
                    budget = travel / self.max_velocity + self.still_time + 1.0
                    budget = min(max(budget, 2.0), self.grasp_timeout)
                    now = time.monotonic()
                    self.motions[side] = Motion(
                        side=side,
                        target=target,
                        closing=False,
                        deadline=now + budget,
                        commanded=measured,
                        started_at=now,
                        max_velocity=self.max_velocity,
                        faults_at_start=existing,
                    )
                self.get_logger().info(
                    f"{side}: moving to {tuple(round(v, 2) for v in target)}"
                )

            return cb

        # -- control loop -----------------------------------------------
        def _tick(self) -> None:
            period = 1.0 / float(self.get_parameter("rate_hz").value)
            for side in SIDES:
                self._publish_state(side)
            self._publish_joint_states()
            with self._lock:
                motions = list(self.motions.values())
            for motion in motions:
                side = motion.side
                measured = self.measured[side]
                if measured is None:
                    continue
                now = time.monotonic()
                if motion.hold_until is not None:
                    # I-58: after contact, hold the backed-off preload target
                    # for a short settle instead of the full closed target.
                    if motion.hold_target is not None:
                        motion.commanded = motion.hold_target
                    self._send(side, motion.commanded)
                    new_faults = tuple(
                        fault
                        for fault in self.motor_faults[side]
                        if fault not in motion.faults_at_start
                    )
                    if new_faults:
                        motion.message = (
                            f"hand fault: {format_motor_faults(new_faults)}"
                        )
                        self._finish(motion)
                        continue
                    if now >= motion.hold_until:
                        self._finish(motion)
                    continue

                if motion.closing and not motion.faults_at_start:
                    # I-64: optionally close the fingers first and the thumb
                    # after a short delay, so the thumb does not push a
                    # free-standing bottle out before the fingers form a stop.
                    next_command = stage_close_command(
                        motion.commanded, motion.target,
                        motion.max_velocity, period,
                        elapsed_s=now - motion.started_at,
                        thumb_delay_s=self.close_thumb_delay,
                    )
                    # I-58: never let the command run far ahead of a blocked
                    # finger (the old full-target lead overloaded the thumb).
                    next_command = limit_lead(
                        next_command, measured, self.close_max_lead, side
                    )
                else:
                    next_command = slew(
                        motion.commanded, motion.target,
                        motion.max_velocity * period,
                    )
                motion.commanded = next_command
                self._send(side, motion.commanded)

                err = max_error(measured, motion.commanded)
                speed = max(abs(v) for v in self.velocities[side])
                at_target = motion.commanded == motion.target

                # A motor that drops out of mode=1 / motorstate=0 (protected,
                # disabled, or faulted) must never be reported as a grasp.
                # Check this before stall detection: after a protection trip
                # the faulted finger also stops moving and looks "stalled".
                # Faults already present when the motion started are ignored
                # here: release-hand must still open the healthy fingers, and
                # retrace must still close them before the reverse approach.
                # A close that ends with a pre-existing fault is reported as a
                # hand fault at settle instead of as a grasp.
                new_faults = tuple(
                    fault
                    for fault in self.motor_faults[side]
                    if fault not in motion.faults_at_start
                )
                if new_faults:
                    motion.message = (
                        f"hand fault: {format_motor_faults(new_faults)}"
                    )
                    self._finish(motion)
                    continue

                # A finger on an object keeps a large error while its velocity
                # goes to zero. Only meaningful while closing, and only when
                # the hand started fault-free: a faulted finger also looks
                # "stalled", and must be reported as a hand fault instead.
                if (
                    motion.closing
                    and not motion.faults_at_start
                    and not close_stage_pending(
                        now - motion.started_at, self.close_thumb_delay
                    )
                    and stalled(
                        measured, motion.commanded, self.velocities[side],
                        self.stall_error, self.stall_velocity,
                    )
                ):
                    # Require it to persist: a finger that briefly lags the
                    # ramp is not an object, but one that has stopped following
                    # it for stall_time is.
                    if motion.stall_since is None:
                        motion.stall_since = now
                    if now - motion.stall_since >= self.stall_time:
                        motion.grasped = True
                        hold = grasp_hold_command(
                            measured, motion.target,
                            self.grasp_hold_preload, side,
                        )
                        motion.hold_target = hold
                        motion.commanded = hold
                        motion.hold_until = now + GRASP_HOLD_SETTLE_S
                        motion.message = (
                            f"grasped: fingers stalled {err:.2f} rad short of "
                            f"the closed pose; backing off to contact + "
                            f"{self.grasp_hold_preload:.2f} rad preload"
                        )
                        # Send the backed-off command immediately; the hold
                        # phase keeps sending it until hold_until.
                        self._send(side, hold)
                        continue
                else:
                    motion.stall_since = None

                # kp=1.5 leaves a steady-state error of up to ~0.15 rad, so
                # "reached the target" has to mean "the ramp finished and the
                # fingers stopped", not "err < epsilon". Both halves are needed:
                # on the first tick commanded == measured, so an err-only test
                # would declare success before anything had moved.
                if at_target and err >= self.settle_error and speed < self.stall_velocity:
                    if motion.still_since is None:
                        motion.still_since = now
                else:
                    motion.still_since = None
                still_for = 0.0 if motion.still_since is None else now - motion.still_since
                if settled(at_target, err, speed, self.settle_error,
                           self.stall_velocity, still_for, self.still_time):
                    present = self.motor_faults[side]
                    if motion.closing and present:
                        # Healthy fingers reached the closed target, but at
                        # least one motor is disabled/faulted (either from the
                        # start or since the last tick).  Never report this as
                        # a grasp or a clean close.
                        motion.message = (
                            f"hand fault: {format_motor_faults(present)}; "
                            f"closed the remaining fingers (err {err:.2f} rad)"
                        )
                    elif motion.closing:
                        motion.message = (
                            f"closed without contact (err {err:.2f} rad)"
                        )
                    else:
                        motion.message = f"open (err {err:.2f} rad)"
                        if present:
                            # A pre-existing fault does not block opening:
                            # the working fingers still release the object.
                            motion.message += (
                                "; hand fault present: "
                                f"{format_motor_faults(present)}"
                            )
                    self._finish(motion)
                    continue

                if time.monotonic() > motion.deadline:
                    current_faults = self.motor_faults[side]
                    elapsed = max(0.0, time.monotonic() - motion.started_at)
                    budget = max(0.0, motion.deadline - motion.started_at)
                    detail = (
                        f"timeout after {elapsed:.1f}s (budget {budget:.1f}s; "
                        f"err {err:.2f} rad, commanded "
                        f"{tuple(round(v, 2) for v in motion.commanded)})"
                    )
                    if motion.closing and current_faults:
                        # Keep the hand-fault marker so a retrace close can
                        # still be identified as a protection fault rather
                        # than a generic timeout (see staged_executor).
                        motion.message = (
                            f"hand fault: {format_motor_faults(current_faults)}; "
                            + detail
                        )
                    else:
                        motion.message = detail
                    self._finish(motion)

        def _finish(self, motion: Motion) -> None:
            with self._lock:
                self.motions.pop(motion.side, None)
            if "fault" in motion.message.lower():
                self.get_logger().warn(f"{motion.side}: {motion.message}")
            else:
                self.get_logger().info(f"{motion.side}: {motion.message}")
            motion.done.set()

    parser = argparse.ArgumentParser(description=__doc__)
    rclpy.init(args=list(argv) if argv is not None else None)
    node = HandBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:  # pragma: no cover
    return _ros_main(argv)


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
