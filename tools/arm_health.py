#!/usr/bin/env python3
"""Read-only arm health check over ``/lowstate`` (mode/temperature/motorstate).

    python3 tools/arm_health.py                 # human-readable report
    python3 tools/arm_health.py --json          # one JSON object (used by failure_recovery)
    python3 tools/arm_health.py --stop-temp 80 --warn-temp 65 --timeout 5

This tool never publishes anything.  It subscribes to ``/lowstate`` with the
same QoS as ``tools/save_pose.py`` (KEEP_LAST, depth 10, RELIABLE), checks
both arms (motor indices 15..21 left, 22..28 right), reports per-motor
mode/temperature/motorstate/q, the right-arm deviation from
``HANDOVER_REST_Q``, warnings at ``--warn-temp`` (default 70 C) and immediate
faults for:

* any arm motor mode != 1 (for example mode=0 after the I-26 overtemp trip);
* any arm motor motorstate != 0 (for example motorstate=512);
* any arm motor max(temperature[0], temperature[1]) >= ``--stop-temp``
  (default 85 C, the official G1 casing protection limit).

Exit codes: 0 healthy, 1 unhealthy, 2 no data/timeout (or unusable data /
invalid arguments).  Warnings alone keep exit code 0.

The ROS imports live inside :func:`read_lowstate_sample`, so this module can
be imported and its parser/formatter tested without ROS.  Run it with the
robot's ROS/CycloneDDS environment (``ROS_DOMAIN_ID=0``,
``RMW_IMPLEMENTATION=rmw_cyclonedds_cpp``) when the robot is powered on; it is
strictly read-only and is safe to run before starting any stack.  It fails
closed (exit 2) when ``/lowstate`` is unavailable.

The streaming watchdog (stale data, non-rest hold timers) is
:class:`g1_moveit.arm_health.ArmHealthGuard`; this CLI is the one-shot reader
used by ``tools/failure_recovery.py``.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Optional, Tuple

WS = Path(__file__).resolve().parent.parent
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))

from g1_moveit import arm_health as ah  # noqa: E402

DEFAULT_ACQUIRE_TIMEOUT_S = 5.0
DEFAULT_TOPIC = "/lowstate"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="print one JSON object on stdout (for tools/failure_recovery.py)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=DEFAULT_ACQUIRE_TIMEOUT_S,
        help="seconds to wait for one /lowstate message (default 5)",
    )
    parser.add_argument(
        "--topic",
        default=DEFAULT_TOPIC,
        help="LowState topic (default /lowstate)",
    )
    parser.add_argument(
        "--stop-temp",
        type=float,
        default=None,
        help=(
            "legacy single-threshold mode: immediate fault when max(casing, "
            "winding) >= this value in C (with --warn-temp; <= "
            f"{ah.MAX_STOP_TEMPERATURE_C:g}). If omitted, the per-channel "
            "casing/winding defaults below are used."
        ),
    )
    parser.add_argument(
        "--warn-temp",
        type=float,
        default=None,
        help=(
            "legacy single-threshold mode warning level in C "
            f"(default {ah.DEFAULT_WARN_TEMPERATURE_C:g} when --stop-temp is set)"
        ),
    )
    parser.add_argument(
        "--casing-stop-temp", type=float,
        default=ah.DEFAULT_CASING_STOP_TEMPERATURE_C,
        help="per-channel immediate fault at casing (temperature[0]) >= this "
             f"value in C (default {ah.DEFAULT_CASING_STOP_TEMPERATURE_C:g}; "
             f"max {ah.MAX_CASING_STOP_TEMPERATURE_C:g})",
    )
    parser.add_argument(
        "--casing-warn-temp", type=float,
        default=ah.DEFAULT_CASING_WARN_TEMPERATURE_C,
        help="per-channel casing warning level in C "
             f"(default {ah.DEFAULT_CASING_WARN_TEMPERATURE_C:g})",
    )
    parser.add_argument(
        "--winding-stop-temp", type=float,
        default=ah.DEFAULT_WINDING_STOP_TEMPERATURE_C,
        help="per-channel immediate fault at winding (temperature[1]) >= this "
             f"value in C (default {ah.DEFAULT_WINDING_STOP_TEMPERATURE_C:g}; "
             f"max {ah.MAX_WINDING_STOP_TEMPERATURE_C:g})",
    )
    parser.add_argument(
        "--winding-warn-temp", type=float,
        default=ah.DEFAULT_WINDING_WARN_TEMPERATURE_C,
        help="per-channel winding warning level in C "
             f"(default {ah.DEFAULT_WINDING_WARN_TEMPERATURE_C:g})",
    )
    parser.add_argument(
        "--rest-tolerance",
        type=float,
        default=ah.DEFAULT_REST_TOLERANCE_RAD,
        help=(
            "right-arm handover-rest tolerance in rad "
            f"(default {ah.DEFAULT_REST_TOLERANCE_RAD:g}; <= "
            f"{ah.MAX_REST_TOLERANCE_RAD:g})"
        ),
    )
    return parser


def read_lowstate_sample(
    timeout_s: float = DEFAULT_ACQUIRE_TIMEOUT_S,
    *,
    topic: str = DEFAULT_TOPIC,
    node_name: str = "g1_arm_health",
) -> Tuple[Optional[ah.ArmHealthSample], Optional[str]]:
    """Subscribe to ``/lowstate`` and return ``(sample, error)``.

    Only the first message is parsed; parsing happens in the subscription
    callback so no ROS message is kept alive afterwards.  ROS is imported
    lazily here to keep the rest of the module pure.  Any failure returns
    ``(None, message)`` so the CLI can exit 2 (no usable data) rather than
    pretending the arm is healthy.
    """
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from unitree_hg.msg import LowState
    except Exception as exc:  # noqa: BLE001 - ROS env may be absent/incomplete
        return None, (
            f"could not import ROS/unitree_hg for {topic}: {exc} "
            "(source the ROS + CycloneDDS environment and set ROS_DOMAIN_ID=0, "
            "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp)"
        )

    node = None
    try:
        rclpy.init()
        node = Node(node_name)
        # Match tools/save_pose.py exactly: KEEP_LAST, depth 10, RELIABLE.
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        state = {"sample": None, "error": None}

        def on_state(msg):
            if state["sample"] is not None or state["error"] is not None:
                return
            try:
                captured = time.monotonic()
                observed = datetime.now().astimezone().isoformat(timespec="seconds")
                state["sample"] = ah.from_lowstate(
                    msg,
                    captured_at=captured,
                    observed_at=observed,
                    source=topic,
                )
            except Exception as exc:  # noqa: BLE001 - parse failures are data errors
                state["error"] = f"could not parse {topic}: {exc}"

        node.create_subscription(LowState, topic, on_state, qos)
        deadline = time.monotonic() + float(timeout_s)
        while (
            state["sample"] is None
            and state["error"] is None
            and time.monotonic() < deadline
        ):
            remaining = max(0.0, deadline - time.monotonic())
            rclpy.spin_once(node, timeout_sec=min(0.2, remaining))
        if state["sample"] is None:
            if state["error"] is not None:
                return None, state["error"]
            return None, (
                f"no {topic} within {timeout_s:g}s -- is the robot on and "
                "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp / ROS_DOMAIN_ID=0?"
            )
        return state["sample"], None
    except Exception as exc:  # noqa: BLE001 - boundary: fail closed with a message
        return None, f"reading {topic} failed: {exc}"
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        try:
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass


def format_status_text(
    status: ah.ArmHealthStatus,
    *,
    topic: str = DEFAULT_TOPIC,
    error: Optional[str] = None,
    ros_domain_id: Optional[str] = None,
) -> str:
    """Human-readable report: per-arm mode/temp/motorstate/q + rest deviation."""
    lines = []
    header = f"{topic}"
    if status.observed_at:
        header += f" observed_at={status.observed_at}"
    if ros_domain_id is not None:
        header += f" ROS_DOMAIN_ID={ros_domain_id}"
    lines.append(header)
    thresholds = status.thresholds
    if thresholds.per_channel:
        lines.append(
            "thresholds: casing warn >= "
            f"{thresholds.casing_warn_temperature_c:g} C / stop >= "
            f"{thresholds.casing_stop_temperature_c:g} C; winding warn >= "
            f"{thresholds.winding_warn_temperature_c:g} C / stop >= "
            f"{thresholds.winding_stop_temperature_c:g} C; right rest "
            f"tolerance {thresholds.rest_tolerance_rad:g} rad"
        )
    else:
        lines.append(
            "thresholds: stop >= "
            f"{thresholds.stop_temperature_c:g} C, warn >= "
            f"{thresholds.warn_temperature_c:g} C, right rest tolerance "
            f"{thresholds.rest_tolerance_rad:g} rad"
        )
    if error:
        lines.append(f"error: {error}")

    for side_name, side in (("left", status.left), ("right", status.right)):
        if side is None:
            lines.append(f"{side_name} arm: unavailable")
            continue
        lines.append(f"{side_name} arm:")
        for motor in side.motors:
            motor_faults = [
                fault.kind for fault in side.faults if fault.joint_index == motor.index
            ]
            sensors = "/".join(
                f"{value:g}" for value in motor.temperature_sensors_c
            )
            line = (
                f"  j{motor.index:02d} {motor.name}: mode={motor.mode} "
                f"temp={motor.temperature_c:g} C (sensors {sensors}) "
                f"motorstate={motor.motorstate} q={motor.q:+.4f}"
            )
            if motor_faults:
                line += f"  FAULT({','.join(motor_faults)})"
            lines.append(line)
        for index in side.missing_joints:
            lines.append(
                f"  j{index:02d} {ah.URDF_JOINT_NAMES[index]}: missing from sample"
            )
        if side.rest_deviation_joint is not None:
            lines.append(
                f"  rest deviation: {side.rest_deviation_rad:.4f} rad at "
                f"j{side.rest_deviation_index:02d} {side.rest_deviation_joint} "
                f"(tolerance {thresholds.rest_tolerance_rad:g} rad) -> "
                f"{'REST' if side.at_rest else 'NON-REST'}"
            )
        else:
            lines.append("  rest deviation: unavailable (no arm joints in sample)")
        if side.max_temperature_c is not None:
            lines.append(
                f"  max temperature: {side.max_temperature_c:g} C "
                f"(j{side.max_temperature_index:02d} {side.max_temperature_joint})"
            )

    if status.faults:
        lines.append("faults:")
        for fault in status.faults:
            lines.append(f"  - {fault.kind}: {fault.message}")
    else:
        lines.append("faults: none")
    if status.warnings:
        lines.append("warnings:")
        for warning in status.warnings:
            lines.append(f"  - {warning}")
    lines.append(f"healthy: {'true' if status.healthy else 'false'}")
    return "\n".join(lines)


def _json_payload(
    status: ah.ArmHealthStatus,
    *,
    topic: str,
    error: Optional[str],
) -> dict:
    payload = status.to_dict()
    payload["topic"] = topic
    payload["error"] = error if error is not None else status.error
    payload["ros_domain_id"] = os.environ.get("ROS_DOMAIN_ID", "0")
    payload["tool"] = "tools/arm_health.py"
    return payload


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.stop_temp is not None or args.warn_temp is not None:
            thresholds = ah.validate_thresholds(
                stop_temperature_c=(
                    ah.DEFAULT_STOP_TEMPERATURE_C
                    if args.stop_temp is None else args.stop_temp
                ),
                warn_temperature_c=(
                    ah.DEFAULT_WARN_TEMPERATURE_C
                    if args.warn_temp is None else args.warn_temp
                ),
                rest_tolerance_rad=args.rest_tolerance,
            )
        else:
            thresholds = ah.validate_thresholds(
                casing_stop_temperature_c=args.casing_stop_temp,
                casing_warn_temperature_c=args.casing_warn_temp,
                winding_stop_temperature_c=args.winding_stop_temp,
                winding_warn_temperature_c=args.winding_warn_temp,
                rest_tolerance_rad=args.rest_tolerance,
            )
    except ah.ArmHealthError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    if not math.isfinite(args.timeout) or args.timeout <= 0.0:
        print("ERROR: --timeout must be a finite number > 0", file=sys.stderr)
        return 2

    sample, error = read_lowstate_sample(args.timeout, topic=args.topic)
    if sample is None:
        status = ah.arm_health_status(None, thresholds=thresholds)
        if args.json:
            print(json.dumps(_json_payload(status, topic=args.topic, error=error),
                             sort_keys=True))
        else:
            print(
                format_status_text(
                    status,
                    topic=args.topic,
                    error=error,
                    ros_domain_id=os.environ.get("ROS_DOMAIN_ID", "0"),
                )
            )
        return 2

    status = ah.arm_health_status(sample, thresholds=thresholds)
    if args.json:
        print(json.dumps(_json_payload(status, topic=args.topic, error=None),
                         sort_keys=True))
    else:
        print(
            format_status_text(
                status,
                topic=args.topic,
                error=None,
                ros_domain_id=os.environ.get("ROS_DOMAIN_ID", "0"),
            )
        )
    return 0 if status.healthy else 1


if __name__ == "__main__":
    raise SystemExit(main())
