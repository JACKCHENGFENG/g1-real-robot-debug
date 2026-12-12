#!/usr/bin/env python3
"""Minimal-risk `/arm_sdk` bring-up test for a real G1.

What it does, and deliberately does **not** do:

* it only ever publishes to ``/arm_sdk`` (never ``/lowcmd``), so the
  locomotion controller keeps the legs and the balance;
* it holds the **measured** arm pose exactly -- no position change is
  commanded at all;
* it ramps the hand-over weight 0 -> 1 over ``--ramp`` seconds, waits, then
  ramps back to 0 and sends one final empty frame.

That isolates the single most failure-prone part of the protocol (the weight
channel) from any motion risk. If the robot is happy here, position commands
are the next step; if it is not, nothing has moved.

    # what would happen? (no transmission at all)
    python3 moveit2/arm_sdk_smoke_test.py --interface enp7s0f1

    # actually do it
    python3 moveit2/arm_sdk_smoke_test.py --interface enp7s0f1 --yes

Abort at any moment with Ctrl-C: the handler ramps the weight down and
publishes the release frame.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import g1_trajectory as tj  # noqa: E402

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from unitree_hg.msg import LowCmd, LowState
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "ROS 2 / unitree_hg not importable. Source /opt/ros/humble/setup.bash and "
        "~/unitree_ros2/cyclonedds_ws/install/setup.bash first."
    ) from exc


class ArmSdkSmokeTest(Node):
    def __init__(self, dof: int, state_topic: str, cmd_topic: str) -> None:
        super().__init__("arm_sdk_smoke_test")
        self.dof = dof
        self.joints = tj.arm_sdk_joints(dof)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(LowCmd, cmd_topic, qos)
        self.create_subscription(LowState, state_topic, self._on_state, qos)

        self.q: np.ndarray | None = None
        self.mode_machine = 0
        self.frames = 0
        self._last_state_time = 0.0

    # -- inputs ------------------------------------------------------------

    def _on_state(self, msg) -> None:
        self.q = np.array([float(m.q) for m in msg.motor_state])
        self.mode_machine = int(msg.mode_machine)
        self._last_state_time = time.monotonic()

    def state_age(self) -> float:
        return float("inf") if self._last_state_time == 0.0 else time.monotonic() - self._last_state_time

    # -- output ------------------------------------------------------------

    def publish(self, targets: dict[int, float], weight: float) -> None:
        frame = tj.build_hold_frame(
            targets, weight=weight, dof=self.dof, mode_machine=self.mode_machine
        )
        msg = LowCmd()
        msg.mode_pr = 0
        msg.mode_machine = int(frame.mode_machine)
        for i in range(tj.MOTOR_ARRAY_SIZE):
            mc = msg.motor_cmd[i]
            mc.mode = int(frame.mode[i])
            mc.q = float(frame.q[i])
            mc.dq = float(frame.dq[i])
            mc.tau = float(frame.tau[i])
            mc.kp = float(frame.kp[i])
            mc.kd = float(frame.kd[i])
        self.pub.publish(msg)
        self.frames += 1


def _spin_for(node, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


def _blend(a: dict[int, float], b: dict[int, float], alpha: float) -> dict[int, float]:
    """Smoothstep blend between two joint targets (no overshoot)."""
    alpha = min(max(alpha, 0.0), 1.0)
    s = alpha * alpha * (3.0 - 2.0 * alpha)
    return {k: (1.0 - s) * a[k] + s * b[k] for k in a}


def _move(node, start, end, seconds, rate_hz, dof, label, max_error):
    """Smoothly move the commanded targets from ``start`` to ``end``.

    Aborts (raises KeyboardInterrupt) if the measured joints lag the command by
    more than ``max_error`` -- that is the signature of the robot refusing the
    command, or of something else still holding the arms.
    """
    steps = max(1, int(seconds * rate_hz))
    dt = 1.0 / rate_hz
    for i in range(1, steps + 1):
        targets = _blend(start, end, i / steps)
        node.publish(targets, 1.0)
        _spin_for(node, dt)
        if i % max(1, steps // 8) == 0:
            if node.q is not None:
                commanded = np.array([targets[j] for j in node.joints])
                measured = node.q[list(node.joints)]
                lag = float(np.max(np.abs(measured - commanded)))
            else:
                lag = 0.0
            moved = float(np.max(np.abs(np.array([targets[j] for j in node.joints])
                                        - np.array([start[j] for j in node.joints]))))
            print(f"  {label} moved={moved:.3f} rad  tracking_lag={lag * 1000:.1f} mrad")
            if lag > max_error:
                print(f"  ABORT: measured lags the command by {lag:.3f} rad")
                raise KeyboardInterrupt


def _ramp(node, targets, start_weight, end_weight, seconds, rate_hz, dof, label, hold_q0, report):
    steps = max(1, int(seconds * rate_hz))
    dt = 1.0 / rate_hz
    for i in range(1, steps + 1):
        weight = start_weight + (end_weight - start_weight) * (i / steps)
        node.publish(targets, weight)
        _spin_for(node, dt)
        if report and i % max(1, steps // 6) == 0:
            deviation = float(np.max(np.abs(node.q[list(node.joints)] - hold_q0))) if node.q is not None else 0.0
            print(
                f"  {label} weight={weight:.2f}  "
                f"max|q-q0|={deviation * 1000:.1f} mrad  "
                f"frames={node.frames}"
            )


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--domain-id", type=int, default=0)
    p.add_argument("--interface", default="enp7s0f1")
    p.add_argument("--dof", type=int, choices=(23, 29), default=29)
    p.add_argument("--state-topic", default="/lowstate")
    p.add_argument("--arm-sdk-topic", default="/arm_sdk")
    p.add_argument("--ramp", type=float, default=3.0, help="seconds for 0->1 hand-over")
    p.add_argument("--hold", type=float, default=2.0, help="seconds holding at weight 1")
    p.add_argument("--rate-hz", type=float, default=200.0)
    p.add_argument(
        "--delta",
        default=None,
        metavar="JOINT=RAD",
        help="after engaging, move one joint by this many radians and return "
        "(e.g. left_elbow_joint=0.10). Omit for the weight-only test.",
    )
    p.add_argument("--move-time", type=float, default=3.0, help="seconds for each leg of the move")
    p.add_argument("--max-tracking-error", type=float, default=0.25,
                   help="abort if measured lags the command by more than this (rad)")
    p.add_argument("--yes", action="store_true", help="actually transmit")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    import os

    os.environ.setdefault("ROS_DOMAIN_ID", str(args.domain_id))
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")

    rclpy.init()
    node = ArmSdkSmokeTest(args.dof, args.state_topic, args.arm_sdk_topic)

    print(f"waiting for {args.state_topic} on {args.interface} (domain {args.domain_id}) ...")
    deadline = time.monotonic() + 10.0
    while node.q is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if node.q is None:
        print("FAIL: no low state. Check the cable, domain id and CYCLONEDDS_URI interface.")
        node.destroy_node()
        rclpy.try_shutdown()
        return 1

    hold = {i: float(node.q[i]) for i in node.joints}
    hold_q0 = np.array([node.q[i] for i in node.joints])
    print(f"mode_machine = {node.mode_machine}")
    print(f"arm/waist joints ({len(node.joints)}): "
          f"{', '.join(tj.URDF_JOINT_NAMES[i] for i in node.joints[:5])}, ...")
    print("holding pose (rad):")
    for i in node.joints:
        print(f"  {tj.URDF_JOINT_NAMES[i]:28s} {node.q[i]:+.4f}")

    span = args.ramp * 2.0 + args.hold
    print()
    move_targets = None
    if args.delta:
        if "=" not in args.delta:
            print(f"FAIL: --delta expects JOINT=RAD, got {args.delta!r}")
            return 1
        joint_name, raw = args.delta.split("=", 1)
        joint_name = joint_name.strip()
        if joint_name not in tj.URDF_JOINT_NAMES:
            print(f"FAIL: unknown joint {joint_name!r}")
            return 1
        index = tj.URDF_JOINT_NAMES.index(joint_name)
        if index not in node.joints:
            print(f"FAIL: {joint_name} is not an /arm_sdk joint")
            return 1
        target = float(hold[index]) + float(raw)
        lo, hi = tj.JOINT_LIMITS[index]
        if not (lo <= target <= hi):
            print(f"FAIL: {joint_name} {target:+.4f} outside limits [{lo:+.4f}, {hi:+.4f}]")
            return 1
        move_targets = dict(hold)
        move_targets[index] = target
        span += args.move_time * 2.0
        print(f"plan: ramp 0->1 ({args.ramp:.1f}s), move {joint_name} "
              f"{hold[index]:+.3f} -> {target:+.3f} rad ({args.move_time:.1f}s), "
              f"hold ({args.hold:.1f}s), move back ({args.move_time:.1f}s), "
              f"release ({args.ramp:.1f}s)   total ~{span:.1f}s")
        print(f"      only {joint_name} changes; every other joint holds.")
    else:
        print(f"plan: ramp 0->1 over {args.ramp:.1f}s, hold {args.hold:.1f}s, "
              f"ramp 1->0 over {args.ramp:.1f}s  (total ~{span:.1f}s)")
        print("      NO position change will be commanded; only the weight moves.")

    if not args.yes:
        print()
        print("DRY RUN -- nothing was transmitted. Re-run with --yes to execute.")
        node.destroy_node()
        rclpy.try_shutdown()
        return 0

    print()
    print(">>> transmitting. Ctrl-C aborts and releases. <<<")
    try:
        _ramp(node, hold, 0.0, 1.0, args.ramp, args.rate_hz, args.dof, "engage", hold_q0, True)
        if move_targets is not None:
            _move(node, hold, move_targets, args.move_time, args.rate_hz, args.dof,
                  "outbound", args.max_tracking_error)
        print(f"  holding at weight=1.0 for {args.hold:.1f}s ...")
        held = move_targets if move_targets is not None else hold
        end = time.monotonic() + args.hold
        while time.monotonic() < end:
            node.publish(held, 1.0)
            _spin_for(node, 1.0 / args.rate_hz)
            if node.q is not None:
                dev = float(np.max(np.abs(node.q[list(node.joints)]
                                          - np.array([held[j] for j in node.joints]))))
                if dev > args.max_tracking_error:
                    print(f"  ABORT: arms deviated {dev:.3f} rad from the command")
                    raise KeyboardInterrupt
        if move_targets is not None:
            _move(node, move_targets, hold, args.move_time, args.rate_hz, args.dof,
                  "return", args.max_tracking_error)
        _ramp(node, hold, 1.0, 0.0, args.ramp, args.rate_hz, args.dof, "release", hold_q0, True)
        node.publish(hold, 0.0)  # final empty frame
        print()
        print(f"done. {node.frames} frames published; arms handed back.")
    except KeyboardInterrupt:
        print()
        print("aborting -- ramping weight down ...")
        w = 1.0
        while w > 0.0:
            w = max(0.0, w - 1.0 / (args.rate_hz * args.ramp))
            node.publish(hold, w)
            _spin_for(node, 1.0 / args.rate_hz)
        node.publish(hold, 0.0)
        print("released.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
