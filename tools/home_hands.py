#!/usr/bin/env python3
"""Close the selected Dex3 hand(s) to their measured closed-rest pose.

This is the finger counterpart of ``return_right_arm.sh``.  It never moves an
arm.  It reads the real hand angles, closes with the existing grip service
only if needed, and verifies the measured result against the hand's closed-rest
target.  A stall (the service says ``grasped``) is reported as a failure:
for an empty hand that means the fingers are blocked by an object or a jam and
must not be forced further.

It also reads each finger motor's ``mode`` and ``motorstate`` from the same
``HandState``.  A healthy motor has ``mode=1, motorstate=0``; a motor that has
tripped its protection (``mode=0``) cannot move and must not be mistaken for a
successful close.  Such a hand is reported as a motor fault (exit 3), no close
command is sent, and the robot needs a power cycle to clear a latched
protection before it is used again.

Exit codes: 0 home, 2 not home / close failed / object stall, 3 hand motor
fault (no close command sent, or a fault appeared during the close).
"""

from __future__ import annotations

import argparse
import time

from g1_moveit.hand_bridge import (
    CLOSED,
    FINGERS,
    format_motor_faults,
    motor_faults,
)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--side", choices=("left", "right", "both"), default="right",
        help="which Dex3 hand to home (default right); left/both are opt-in",
    )
    ap.add_argument("--check-only", action="store_true",
                    help="only report the current hand angles; send no command")
    ap.add_argument("--tolerance", type=float, default=0.15,
                    help="max rad from the closed target to count as home")
    ap.add_argument("--state-timeout", type=float, default=10.0)
    ap.add_argument("--hand-timeout", type=float, default=20.0)
    args = ap.parse_args(argv)

    sides = ("left", "right") if args.side == "both" else (args.side,)

    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import SetBool
    from unitree_hg.msg import HandState

    class HomeNode(Node):
        def __init__(self):
            super().__init__("g1_home_hands")
            self.measured = {}
            self.modes = {}
            self.motorstates = {}
            self.faults = {}
            self.stamp = {}
            for side in sides:
                self.create_subscription(
                    HandState, f"/dex3/{side}/state",
                    lambda msg, s=side: self._on_state(s, msg), 10,
                )

        def _on_state(self, side, msg):
            modes = [int(m.mode) for m in msg.motor_state]
            motorstates = [int(m.motorstate) for m in msg.motor_state]
            try:
                faults = motor_faults(modes, motorstates)
            except ValueError as exc:
                print(f"{side} hand: malformed motor state ({exc})")
                return
            self.measured[side] = [float(m.q) for m in msg.motor_state]
            self.modes[side] = modes
            self.motorstates[side] = motorstates
            self.faults[side] = faults
            self.stamp[side] = time.monotonic()

        def wait_for_states(self):
            deadline = time.monotonic() + args.state_timeout
            while time.monotonic() < deadline:
                if all(side in self.measured for side in sides):
                    return True
                rclpy.spin_once(self, timeout_sec=0.1)
            return all(side in self.measured for side in sides)

        def fresh(self, side, timeout=3.0):
            before = self.stamp.get(side, 0.0)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.stamp.get(side, 0.0) > before:
                    return self.measured[side]
            return self.measured.get(side)

    rclpy.init()
    node = HomeNode()
    rc = 0
    try:
        if not node.wait_for_states():
            print(f"missing Dex3 state for {sides} within "
                  f"{args.state_timeout:.0f}s")
            return 1

        for side in sides:
            current = list(node.measured[side])
            target = list(CLOSED[side])
            error = max((abs(a - b) for a, b in zip(current, target)), default=0.0)
            faults = node.faults.get(side, ())
            print(f"{side} hand current: {[round(v, 3) for v in current]}")
            print(f"{side} hand closed target: {[round(v, 3) for v in target]}")
            print(f"{side} hand motor modes: {node.modes.get(side)}")
            print(f"{side} hand motor motorstates: {node.motorstates.get(side)}")
            print(f"{side} hand motor faults: {format_motor_faults(faults)}")
            print(f"{side} hand max error vs closed rest: {error:.3f} rad")
            if faults:
                print(f"{side} hand: MOTOR FAULT ({format_motor_faults(faults)}); "
                      "the motor is disabled/protected, so the hand cannot be "
                      "closed.  No command was sent.  A latched protection "
                      "needs a robot power cycle; re-check mode/motorstate "
                      "after reboot before using the hand.")
                rc = max(rc, 3)
                continue
            if error <= args.tolerance:
                print(f"{side} hand: already home "
                      f"(<= {args.tolerance:.3f} rad)")
                continue
            if args.check_only:
                print(f"{side} hand: NOT home; check-only, no command sent")
                rc = max(rc, 2)
                continue

            client = node.create_client(SetBool, f"/g1_hand/{side}/grip")
            if not client.wait_for_service(timeout_sec=10.0):
                print(f"{side} hand: grip service unavailable")
                rc = max(rc, 2)
                continue
            request = SetBool.Request()
            request.data = True
            future = client.call_async(request)
            rclpy.spin_until_future_complete(
                node, future, timeout_sec=args.hand_timeout
            )
            response = future.result()
            if response is None:
                print(f"{side} hand: no response from grip service")
                rc = max(rc, 2)
                continue
            print(f"{side} hand close: success={response.success} "
                  f"message={response.message!r}")
            if not response.success:
                if "hand fault" in str(response.message).lower():
                    print(f"{side} hand: MOTOR FAULT during close "
                          f"({response.message}); the hand is not home.")
                    rc = max(rc, 3)
                else:
                    rc = max(rc, 2)
                continue

            time.sleep(0.3)
            node.fresh(side)
            current = list(node.measured[side])
            faults = node.faults.get(side, ())
            error = max(
                (abs(a - b) for a, b in zip(current, target)), default=0.0
            )
            print(f"{side} hand after close: {[round(v, 3) for v in current]}")
            print(f"{side} hand motor faults after close: "
                  f"{format_motor_faults(faults)}")
            if faults:
                print(f"{side} hand: MOTOR FAULT after close "
                      f"({format_motor_faults(faults)}); this is not a "
                      "successful hand home.  Inspect/power-cycle the robot "
                      "before using the hand again.")
                rc = max(rc, 3)
            elif error > args.tolerance or "grasped" in response.message.lower():
                print(f"{side} hand: fingers did not reach the closed rest "
                      f"(max error {error:.3f} rad; service reported "
                      f"{response.message!r}).  This is an object/jam stall, "
                      "not a successful finger return.")
                rc = max(rc, 2)
            else:
                print(f"{side} hand: closed rest reached "
                      f"(error {error:.3f} rad)")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
