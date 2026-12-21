#!/usr/bin/env python3
"""Read-only probe for the Dex3-1 hand tactile arrays.

The Dex3-1 hands expose ``press_sensor_state`` inside the raw
``unitree_hg/HandState`` messages on ``/dex3/{left,right}/state`` (and the
low-rate ``/lf/dex3/{left,right}/state``).  Each entry has 12 pressure
channels, 12 temperature channels and a ``lost`` flag.  Our hand bridge only
uses ``motor_state`` (position control + stall detection); this tool adds a
read-only way to see whether the tactile array exists on this unit and what
it reports, without moving the arm or the fingers.

Run it while the robot is powered on; the arm stack does not need to be
running (the hands are independent DDS devices, like ``save_hand_state.py``)::

    set +u
    source /opt/ros/humble/setup.bash
    source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
    set -u
    export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
      <NetworkInterface name="enp7s0f1"/></Interfaces></General></Domain></CycloneDDS>'
    export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 tools/read_hand_tactile.py --side right --samples 3

It never publishes to ``/dex3/*/cmd`` or any arm topic.  To check whether the
array responds, capture a baseline with the hand at rest, gently press a
fingertip pad with a finger (or close the hand on nothing) and capture again:
the pressure channels that change are the usable ones.  The 2026-12-12 hand
integration notes reported the array had data but was uncalibrated, so raw
values should be treated as relative until a baseline/touch check confirms
them.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

WS = Path(__file__).resolve().parent.parent
DEFAULT_OUT = WS / "log" / "g1_agent" / "hand_tactile.json"

#: HandState.motor_state / press_sensor_state order (one entry per finger slot)
FINGERS = (
    "thumb_0",
    "thumb_1",
    "thumb_2",
    "middle_0",
    "middle_1",
    "index_0",
    "index_1",
)
CHANNELS = 12


def summarize_press(
    pressures,
    temperatures,
    lost_flags,
    motor_q=None,
    *,
    nonzero_eps: float = 1e-6,
):
    """Summarise one averaged sample of ``HandState.press_sensor_state``.

    ``pressures`` and ``temperatures`` are nested sequences ``[module][12]``;
    ``lost_flags`` is one integer per module.  Pure function so it can be
    unit-tested without ROS or a robot.
    """
    modules = []
    total = 0.0
    max_pressure = 0.0
    nonzero = 0
    lost_count = 0
    for index, (pressure, temperature, lost) in enumerate(
        zip(pressures, temperatures, lost_flags)
    ):
        p = [float(v) for v in pressure]
        t = [float(v) for v in temperature]
        module_nonzero = sum(1 for v in p if abs(v) > nonzero_eps)
        module_sum = sum(p)
        module_max = max(p) if p else 0.0
        total += module_sum
        max_pressure = max(max_pressure, module_max)
        nonzero += module_nonzero
        lost_count += int(lost)
        modules.append(
            {
                "index": index,
                "pressure": p,
                "pressure_sum": module_sum,
                "pressure_max": module_max,
                "nonzero": module_nonzero,
                "temperature": t,
                "temperature_max": max(t) if t else 0.0,
                "lost": int(lost),
            }
        )
    return {
        "module_count": len(modules),
        "modules": modules,
        "pressure_sum": total,
        "pressure_max": max_pressure,
        "nonzero_channels": nonzero,
        "lost_count": lost_count,
        "motor_q": [float(v) for v in motor_q] if motor_q is not None else None,
    }


def mean_samples(samples):
    """Average a list of converted samples (for baseline/contact captures)."""
    if not samples:
        return None
    pressures = []
    temperatures = []
    lost = []
    motor_q = []
    module_count = min(len(s["pressures"]) for s in samples)
    for module in range(module_count):
        count = min(len(s["pressures"][module]) for s in samples)
        p = [
            sum(float(s["pressures"][module][c]) for s in samples) / len(samples)
            for c in range(count)
        ]
        t = [
            sum(float(s["temperatures"][module][c]) for s in samples) / len(samples)
            for c in range(count)
        ]
        pressures.append(p)
        temperatures.append(t)
        lost.append(max(int(s["lost"][module]) for s in samples))
    q_len = min(len(s["motor_q"]) for s in samples)
    for index in range(q_len):
        motor_q.append(
            sum(float(s["motor_q"][index]) for s in samples) / len(samples)
        )
    return {
        "pressures": pressures,
        "temperatures": temperatures,
        "lost": lost,
        "motor_q": motor_q,
    }


def format_report(side, summary):
    """Human-readable report for one hand."""
    lines = [
        f"hand {side}: {summary['module_count']} press module(s), "
        f"{summary['nonzero_channels']} nonzero pressure channel(s), "
        f"max {summary['pressure_max']:.3f}, sum {summary['pressure_sum']:.3f}, "
        f"lost {summary['lost_count']}"
    ]
    if summary.get("motor_q"):
        lines.append(
            "  motor_q: ["
            + ", ".join(f"{v:+.3f}" for v in summary["motor_q"])
            + "]"
        )
    if not summary["modules"]:
        lines.append(
            "  no press_sensor_state modules in HandState -- this hand/firmware "
            "did not report tactile data"
        )
    for module in summary["modules"]:
        lines.append(
            f"  module {module['index']:d}: "
            f"pressure=[" + ", ".join(f"{v:.3f}" for v in module["pressure"]) + "] "
            f"sum={module['pressure_sum']:.3f} max={module['pressure_max']:.3f} "
            f"nz={module['nonzero']} | "
            f"temp_max={module['temperature_max']:.1f} lost={module['lost']}"
        )
    return "\n".join(lines)


def analyze_watch(samples, *, top=8, change_threshold=100.0):
    """Find channels that changed during a watch capture.

    ``samples`` is a list of ``{"t", "pressures", "lost", "motor_q"}`` entries
    (``t`` in seconds from the start).  Returns the channels with the largest
    absolute deviation from their first value, plus the lost-counter delta.
    Pure function so the watch analysis can be tested without ROS.
    """
    if not samples:
        return {
            "duration_s": 0.0,
            "sample_count": 0,
            "module_count": 0,
            "changed_channels": 0,
            "top_changes": [],
            "lost_delta": [],
        }
    first = samples[0]
    module_count = len(first["pressures"])
    channel_count = min(
        len(s["pressures"][m])
        for s in samples
        for m in range(module_count)
        if len(s["pressures"]) > m
    )
    changes = []
    for module in range(module_count):
        for channel in range(channel_count):
            values = [
                float(s["pressures"][module][channel])
                for s in samples
                if len(s["pressures"]) > module
                and len(s["pressures"][module]) > channel
            ]
            if not values:
                continue
            base = values[0]
            delta = values[-1] - base
            peak_index = max(
                range(len(values)), key=lambda i: abs(values[i] - base)
            )
            peak_dev = values[peak_index] - base
            changes.append(
                {
                    "module": module,
                    "channel": channel,
                    "baseline": base,
                    "min": min(values),
                    "max": max(values),
                    "delta": delta,
                    "peak_deviation": peak_dev,
                    "peak_at_s": float(samples[peak_index]["t"]),
                }
            )
    changes.sort(key=lambda item: abs(item["peak_deviation"]), reverse=True)
    changed = [
        item for item in changes if abs(item["peak_deviation"]) >= change_threshold
    ]
    lost_delta = [
        int(samples[-1]["lost"][m]) - int(first["lost"][m])
        for m in range(min(len(first["lost"]), len(samples[-1]["lost"])))
    ]
    return {
        "duration_s": float(samples[-1]["t"]),
        "sample_count": len(samples),
        "module_count": module_count,
        "channel_count": channel_count,
        "changed_channels": len(changed),
        "change_threshold": float(change_threshold),
        "top_changes": changes[: int(top)],
        "lost_delta": lost_delta,
    }


def format_watch_report(side, analysis):
    """Human-readable report for a watch capture."""
    lines = [
        f"watch {side}: {analysis['duration_s']:.1f}s, "
        f"{analysis['sample_count']} sample(s), "
        f"{analysis['module_count']} module(s) x "
        f"{analysis.get('channel_count', 0)} channel(s); "
        f"{analysis['changed_channels']} channel(s) changed >= "
        f"{analysis['change_threshold']:.0f}; "
        f"lost_delta max {max(analysis['lost_delta']) if analysis['lost_delta'] else 0}"
    ]
    for item in analysis["top_changes"]:
        lines.append(
            f"  module {item['module']} ch {item['channel']}: "
            f"base {item['baseline']:.1f}, min {item['min']:.1f}, "
            f"max {item['max']:.1f}, end {item['baseline'] + item['delta']:.1f} "
            f"(delta {item['delta']:+.1f}, peak {item['peak_deviation']:+.1f} "
            f"at {item['peak_at_s']:.2f}s)"
        )
    if not analysis["top_changes"]:
        lines.append("  no samples recorded")
    return "\n".join(lines)


def _handstate_to_sample(msg):
    return {
        "pressures": [
            [float(v) for v in state.pressure]
            for state in msg.press_sensor_state
        ],
        "temperatures": [
            [float(v) for v in state.temperature]
            for state in msg.press_sensor_state
        ],
        "lost": [int(state.lost) for state in msg.press_sensor_state],
        "motor_q": [float(m.q) for m in msg.motor_state],
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("--side", choices=("left", "right", "both"), default="both")
    ap.add_argument("--samples", type=int, default=3,
                    help="messages to average per hand (default 3)")
    ap.add_argument(
        "--watch", type=float, default=0.0,
        help="record a pressure timeline for this many seconds instead of one "
             "averaged snapshot (for press/touch tests and grasp slip "
             "diagnostics); prints the channels that changed and writes the "
             "timeline to --out",
    )
    ap.add_argument("--watch-hz", type=float, default=10.0,
                    help="timeline sample rate in watch mode (default 10 Hz)")
    ap.add_argument("--change-threshold", type=float, default=100.0,
                    help="minimum raw pressure deviation counted as a change "
                         "in watch mode (default 100)")
    ap.add_argument("--timeout", type=float, default=8.0)
    ap.add_argument("--left-topic", default="/dex3/left/state")
    ap.add_argument("--right-topic", default="/dex3/right/state")
    ap.add_argument("--out", type=Path, default=None,
                    help=f"optional JSON output path (default: print only; "
                         f"suggested {DEFAULT_OUT})")
    args = ap.parse_args(argv)
    if args.samples < 1:
        ap.error("--samples must be >= 1")
    wanted = ["left", "right"] if args.side == "both" else [args.side]
    topics = {"left": args.left_topic, "right": args.right_topic}

    import rclpy
    from rclpy.node import Node
    from unitree_hg.msg import HandState

    rclpy.init()
    node = Node("g1_read_hand_tactile")
    if args.watch > 0.0:
        return _run_watch(node, args, wanted, topics, rclpy)
    samples = {side: [] for side in wanted}

    def make_cb(side):
        def cb(msg):
            if len(samples[side]) < args.samples:
                samples[side].append(_handstate_to_sample(msg))
        return cb

    for side in wanted:
        node.create_subscription(HandState, topics[side], make_cb(side), 10)

    deadline = time.time() + args.timeout
    while time.time() < deadline and any(
        len(samples[side]) < args.samples for side in wanted
    ):
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()

    missing = [side for side in wanted if not samples[side]]
    if missing:
        print(
            f"missing hand state {missing} within {args.timeout:.0f}s -- is the "
            "robot powered on and RMW_IMPLEMENTATION=rmw_cyclonedds_cpp? "
            "(read-only probe; nothing was sent)"
        )
        return 1

    report = {
        "captured_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "source": {side: topics[side] for side in wanted},
        "samples": {side: len(samples[side]) for side in wanted},
        "hands": {},
    }
    for side in wanted:
        mean = mean_samples(samples[side])
        summary = summarize_press(
            mean["pressures"],
            mean["temperatures"],
            mean["lost"],
            mean["motor_q"],
        )
        report["hands"][side] = summary
        print(format_report(side, summary))

    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=1) + "\n")
        print(f"wrote {args.out}")
    return 0


def _run_watch(node, args, wanted, topics, rclpy):
    """Record a pressure timeline (read-only) and report changed channels."""
    from unitree_hg.msg import HandState

    timeline = {side: [] for side in wanted}
    started = time.monotonic()
    last_added = {side: -1e9 for side in wanted}
    min_interval = 1.0 / max(float(args.watch_hz), 1e-6)

    def make_cb(side):
        def cb(msg):
            now = time.monotonic()
            if now - last_added[side] < min_interval:
                return
            last_added[side] = now
            sample = _handstate_to_sample(msg)
            sample["t"] = round(now - started, 3)
            timeline[side].append(sample)
        return cb

    for side in wanted:
        node.create_subscription(HandState, topics[side], make_cb(side), 10)

    deadline = time.monotonic() + float(args.watch)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()

    missing = [side for side in wanted if not timeline[side]]
    if missing:
        print(
            f"no hand state on {missing} during the {args.watch:.1f}s watch -- "
            "is the robot powered on and RMW_IMPLEMENTATION=rmw_cyclonedds_cpp?"
        )
        return 1

    report = {
        "captured_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "source": {side: topics[side] for side in wanted},
        "watch_s": float(args.watch),
        "watch_hz": float(args.watch_hz),
        "change_threshold": float(args.change_threshold),
        "hands": {},
    }
    for side in wanted:
        analysis = analyze_watch(
            timeline[side], change_threshold=float(args.change_threshold)
        )
        analysis["timeline"] = timeline[side]
        report["hands"][side] = analysis
        print(format_watch_report(side, analysis))

    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report) + "\n")
        print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
