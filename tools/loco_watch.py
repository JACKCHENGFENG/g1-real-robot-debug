#!/usr/bin/env python3
"""Read-only leg + IMU watchdog for a live G1 during arm hand-over.

Born from the 2026-12-26 incident where ``ai_sport`` broke into an in-place
march while we were bringing up the arm stack.  This tool **never publishes
anything**: it only subscribes to ``/lowstate`` and watches the two things the
arm stack does not control:

* the 12 leg joints (motor_state[0..11]), as angle deviation from a capture
  baseline and as measured joint speed ``|dq|``;
* the pelvis IMU (``imu_state.rpy`` and ``gyroscope``), as tilt deviation from
  baseline and angular speed.

An in-place march shows up as a sustained, periodic swing of hip/knee/ankle
angles (typically >0.1 rad, |dq| ~1 rad/s) plus elevated IMU gyro/tilt.  The
guard flags any of:

* a leg joint deviating more than ``--max-angle`` from baseline;
* a leg joint speed above ``--max-speed``;
* IMU roll/pitch deviating more than ``--max-tilt`` from baseline;
* IMU gyro magnitude above ``--max-gyro``;
* ``mode_machine`` changing from the baseline, or any leg motor leaving
  ``mode=1`` / ``motorstate=0``.

Every sample is appended as JSONL to ``--log`` (default a timestamped file in
``log/g1_agent/``); a human-readable summary goes to stdout at ``--print-hz``.
The ROS imports live inside :func:`main` so the evaluation logic can be unit
tested without ROS, DDS or a real robot.  It fails closed (exit 2) if no
``/lowstate`` arrives within ``--timeout``.

    python3 tools/loco_watch.py --duration 120
    python3 tools/loco_watch.py --json --log /path/watch.jsonl
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

WS = Path(__file__).resolve().parent.parent
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))

from g1_core.robot_model import URDF_JOINT_NAMES  # noqa: E402

LEG_INDICES: Tuple[int, ...] = tuple(
    i for i, name in enumerate(URDF_JOINT_NAMES[:29])
    if any(k in name for k in ("hip", "knee", "ankle"))
)
LEG_NAMES: Tuple[str, ...] = tuple(URDF_JOINT_NAMES[i] for i in LEG_INDICES)

DEFAULT_MAX_ANGLE_RAD = 0.10
DEFAULT_MAX_SPEED_RAD_S = 0.40
DEFAULT_MAX_TILT_RAD = 0.10
DEFAULT_MAX_GYRO_RAD_S = 0.30
DEFAULT_BASELINE_FRAMES = 5
DEFAULT_PRINT_HZ = 1.0
DEFAULT_TOPIC = "/lowstate"
DEFAULT_TIMEOUT_S = 5.0


def parse_message(msg: Any) -> Dict[str, Any]:
    """Extract the leg + IMU fields from a ``unitree_hg/LowState`` message."""
    ms = msg.motor_state
    leg_q = [float(ms[i].q) for i in LEG_INDICES]
    leg_dq = [float(ms[i].dq) for i in LEG_INDICES]
    leg_mode = [int(ms[i].mode) for i in LEG_INDICES]
    leg_mstate = [int(ms[i].motorstate) for i in LEG_INDICES]
    leg_temp = [
        float(max(ms[i].temperature[0], ms[i].temperature[1]))
        if not isinstance(ms[i].temperature, (int, float))
        else float(ms[i].temperature)
        for i in LEG_INDICES
    ]
    imu = getattr(msg, "imu_state", None)
    rpy = [float(x) for x in imu.rpy] if imu is not None and hasattr(imu, "rpy") else None
    gyro = [float(x) for x in imu.gyroscope] if imu is not None and hasattr(imu, "gyroscope") else None
    acc = [float(x) for x in imu.accelerometer] if imu is not None and hasattr(imu, "accelerometer") else None
    return {
        "mode_machine": int(getattr(msg, "mode_machine", 0)),
        "leg_q": leg_q,
        "leg_dq": leg_dq,
        "leg_mode": leg_mode,
        "leg_mstate": leg_mstate,
        "leg_temp": leg_temp,
        "rpy": rpy,
        "gyro": gyro,
        "acc": acc,
    }


def median(values: Sequence[float]) -> float:
    ordered = sorted(values)
    n = len(ordered)
    if n == 0:
        raise ValueError("empty sample")
    mid = n // 2
    return float(ordered[mid]) if n % 2 else 0.5 * (ordered[mid - 1] + ordered[mid])


def make_baseline(frames: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    """Build a robust baseline from the first few /lowstate frames."""
    if not frames:
        raise ValueError("no baseline frames")
    first = frames[0]
    nleg = len(first["leg_q"])
    return {
        "mode_machine": first["mode_machine"],
        "leg_q": [median([f["leg_q"][i] for f in frames]) for i in range(nleg)],
        "rpy": median([f["rpy"][0] for f in frames]) if first["rpy"] else None,
        "rpy_pitch": median([f["rpy"][1] for f in frames]) if first["rpy"] else None,
    }


def evaluate(
    sample: Dict[str, Any],
    baseline: Dict[str, Any],
    max_angle: float = DEFAULT_MAX_ANGLE_RAD,
    max_speed: float = DEFAULT_MAX_SPEED_RAD_S,
    max_tilt: float = DEFAULT_MAX_TILT_RAD,
    max_gyro: float = DEFAULT_MAX_GYRO_RAD_S,
) -> Dict[str, Any]:
    """Return a structured verdict for one sample; pure, no ROS or I/O."""
    alerts: List[str] = []
    dev = [abs(q - q0) for q, q0 in zip(sample["leg_q"], baseline["leg_q"])]
    max_dev = max(dev) if dev else 0.0
    dev_joint = LEG_NAMES[dev.index(max_dev)] if dev else ""
    speed = [abs(dq) for dq in sample["leg_dq"]]
    max_speed_val = max(speed) if speed else 0.0
    speed_joint = LEG_NAMES[speed.index(max_speed_val)] if speed else ""

    if max_dev > max_angle:
        alerts.append(f"leg angle {dev_joint} dev={max_dev:.3f}rad > {max_angle:.3f}")
    if max_speed_val > max_speed:
        alerts.append(f"leg speed {speed_joint} |dq|={max_speed_val:.3f}rad/s > {max_speed:.3f}")
    if sample["mode_machine"] != baseline["mode_machine"]:
        alerts.append(
            f"mode_machine changed {baseline['mode_machine']} -> {sample['mode_machine']}"
        )
    for i, (mode, mstate) in enumerate(zip(sample["leg_mode"], sample["leg_mstate"])):
        if mode != 1 or mstate != 0:
            alerts.append(f"leg {LEG_NAMES[i]} mode={mode} motorstate={mstate}")

    tilt_roll = tilt_pitch = gyro_norm = None
    if sample["rpy"] is not None and baseline["rpy"] is not None:
        tilt_roll = abs(sample["rpy"][0] - baseline["rpy"])
        tilt_pitch = abs(sample["rpy"][1] - baseline["rpy_pitch"])
        tilt = max(tilt_roll, tilt_pitch)
        if tilt > max_tilt:
            axis = "roll" if tilt_roll >= tilt_pitch else "pitch"
            alerts.append(f"imu {axis} tilt={tilt:.3f}rad > {max_tilt:.3f}")
    if sample["gyro"] is not None:
        gyro_norm = math.sqrt(sum(g * g for g in sample["gyro"]))
        if gyro_norm > max_gyro:
            alerts.append(f"imu gyro={gyro_norm:.3f}rad/s > {max_gyro:.3f}")

    return {
        "ok": not alerts,
        "alerts": alerts,
        "mode_machine": sample["mode_machine"],
        "max_leg_angle_dev": round(max_dev, 5),
        "max_leg_angle_joint": dev_joint,
        "max_leg_speed": round(max_speed_val, 5),
        "max_leg_speed_joint": speed_joint,
        "imu_tilt_roll": None if tilt_roll is None else round(tilt_roll, 5),
        "imu_tilt_pitch": None if tilt_pitch is None else round(tilt_pitch, 5),
        "imu_gyro_norm": None if gyro_norm is None else round(gyro_norm, 5),
        "rpy": sample["rpy"],
        "leg_q": sample["leg_q"],
        "leg_dq": sample["leg_dq"],
        "leg_mode": sample["leg_mode"],
        "leg_mstate": sample["leg_mstate"],
        "leg_temp": sample["leg_temp"],
        "acc": sample["acc"],
    }


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument("--topic", default=DEFAULT_TOPIC)
    p.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S)
    p.add_argument("--duration", type=float, default=0.0,
                   help="stop after N seconds (0 = until Ctrl-C or --stop-file)")
    p.add_argument("--stop-file", default=None,
                   help="stop cleanly once this file appears")
    p.add_argument("--baseline-frames", type=int, default=DEFAULT_BASELINE_FRAMES)
    p.add_argument("--max-angle", type=float, default=DEFAULT_MAX_ANGLE_RAD)
    p.add_argument("--max-speed", type=float, default=DEFAULT_MAX_SPEED_RAD_S)
    p.add_argument("--max-tilt", type=float, default=DEFAULT_MAX_TILT_RAD)
    p.add_argument("--max-gyro", type=float, default=DEFAULT_MAX_GYRO_RAD_S)
    p.add_argument("--print-hz", type=float, default=DEFAULT_PRINT_HZ)
    p.add_argument("--log", default=None, help="JSONL log path")
    p.add_argument("--json", action="store_true", help="print JSONL on stdout")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.baseline_frames < 1 or args.print_hz <= 0:
        print("invalid arguments", file=sys.stderr)
        return 2
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from unitree_hg.msg import LowState
    except ImportError as exc:  # pragma: no cover
        raise SystemExit(
            "ROS 2 / unitree_hg not importable. Source /opt/ros/humble/setup.bash "
            "and ~/unitree_ros2/cyclonedds_ws/install/setup.bash first."
        ) from exc

    log_path = Path(args.log) if args.log else (
        WS / "log" / "g1_agent" / f"loco_watch_{datetime.now():%Y%m%dT%H%M%S}.jsonl"
    )
    log_path.parent.mkdir(parents=True, exist_ok=True)

    class Watcher(Node):
        def __init__(self) -> None:
            super().__init__("loco_watch")
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.frames: List[Dict[str, Any]] = []
            self.create_subscription(LowState, args.topic, self._on_state, qos)

        def _on_state(self, msg) -> None:
            self.frames.append(parse_message(msg))

    rclpy.init()
    node = Watcher()
    deadline = time.monotonic() + args.timeout
    while len(node.frames) < args.baseline_frames and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(node.frames) < args.baseline_frames:
        print(f"no /lowstate on {args.topic} within {args.timeout}s", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 2

    baseline = make_baseline(node.frames[:args.baseline_frames])
    node.frames.clear()
    start = time.monotonic()
    last_print = start - 1.0
    alerts_total = 0
    samples = 0
    header = {
        "type": "baseline",
        "ts": datetime.now().isoformat(timespec="seconds"),
        "baseline": baseline,
        "leg_names": list(LEG_NAMES),
        "limits": {
            "max_angle": args.max_angle, "max_speed": args.max_speed,
            "max_tilt": args.max_tilt, "max_gyro": args.max_gyro,
        },
    }
    with log_path.open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(header) + "\n")
        if args.json:
            print(json.dumps(header), flush=True)
        try:
            while True:
                if args.stop_file and Path(args.stop_file).exists():
                    break
                if args.duration > 0 and time.monotonic() - start >= args.duration:
                    break
                rclpy.spin_once(node, timeout_sec=0.05)
                while node.frames:
                    sample = node.frames.pop(0)
                    verdict = evaluate(
                        sample, baseline,
                        max_angle=args.max_angle, max_speed=args.max_speed,
                        max_tilt=args.max_tilt, max_gyro=args.max_gyro,
                    )
                    samples += 1
                    record = {
                        "type": "sample",
                        "t": round(time.monotonic() - start, 3),
                        "ts": datetime.now().isoformat(timespec="milliseconds"),
                        **verdict,
                    }
                    fh.write(json.dumps(record) + "\n")
                    if verdict["alerts"]:
                        alerts_total += 1
                        fh.flush()
                        print(f"[LOCO ALERT t={record['t']:.1f}s] " + "; ".join(verdict["alerts"]),
                              file=sys.stderr, flush=True)
                    now = time.monotonic()
                    if now - last_print >= 1.0 / args.print_hz:
                        last_print = now
                        if args.json:
                            print(json.dumps(record), flush=True)
                        else:
                            print(
                                f"t={record['t']:6.1f}s ok={verdict['ok']} "
                                f"leg_dev={verdict['max_leg_angle_dev']:.4f} "
                                f"leg_spd={verdict['max_leg_speed']:.4f} "
                                f"tilt=({verdict['imu_tilt_roll']}, {verdict['imu_tilt_pitch']}) "
                                f"gyro={verdict['imu_gyro_norm']} "
                                f"mode={verdict['mode_machine']} alerts={len(verdict['alerts'])}",
                                flush=True,
                            )
                    fh.flush()
        except KeyboardInterrupt:
            pass
        finally:
            summary = {
                "type": "summary",
                "ts": datetime.now().isoformat(timespec="seconds"),
                "samples": samples,
                "alert_samples": alerts_total,
                "duration_s": round(time.monotonic() - start, 2),
            }
            fh.write(json.dumps(summary) + "\n")
            if args.json:
                print(json.dumps(summary), flush=True)
            print(f"loco_watch done: {summary}", file=sys.stderr, flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
