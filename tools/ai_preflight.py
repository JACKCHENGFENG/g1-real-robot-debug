#!/usr/bin/env python3
"""Read-only preflight for the G1 workspace.

Designed for an AI agent (or a human) starting a new session.  It never sends a
robot command.  In one pass it reports:

* whether the MoveIt stack is already running and who owns /arm_sdk;
* live /lowstate and both Dex3 hand states;
* how stale current_pose.json / current_hands.json are;
* the saved staged plan's full start-state fingerprint;
* a fast, approximate hand-to-hip/legs/torso clearance check in MuJoCo.

The hand clearance is a warning, not a replacement for MoveIt's
/check_state_validity (which the planning and execution tools call).  It exists
because arm_sdk handover/release can drift the uncommanded left arm into the
left hip (docs/incidents.md I-14), and that should be caught before anyone
starts planning again.

Run it through ``./scripts/ai_preflight.sh`` so the ROS/CycloneDDS environment
is set up.  Exit code 0 = no blockers, 1 = at least one blocker.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

WS = Path(__file__).resolve().parent.parent
FIXTURES = WS / "tools" / "fixtures"
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))
HAND_NAMES = ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")
HAND_JOINT_NAMES = {
    side: tuple(f"{side}_hand_{f}_joint" for f in HAND_NAMES)
    for side in ("left", "right")
}


def _stack_status() -> tuple[bool, str]:
    script = WS / "scripts" / "run_g1_moveit.sh"
    try:
        result = subprocess.run(
            [str(script), "status"], capture_output=True, text=True, timeout=15
        )
    except Exception as exc:  # noqa: BLE001
        return False, f"could not run stack status: {exc}"
    output = (result.stdout or "").strip()
    return ("running:" in output), output


def _read_live(timeout: float):
    import rclpy
    from rclpy.node import Node
    from unitree_hg.msg import HandState, LowState

    rclpy.init()
    node = Node("g1_ai_preflight")
    data = {"body": None, "hands": {}}

    def on_lowstate(msg):
        data["body"] = [float(m.q) for m in msg.motor_state[:29]]

    def make_hand_cb(side):
        def cb(msg):
            data["hands"][side] = [float(m.q) for m in msg.motor_state]

        return cb

    node.create_subscription(LowState, "/lowstate", on_lowstate, 10)
    for side in ("left", "right"):
        node.create_subscription(
            HandState, f"/dex3/{side}/state", make_hand_cb(side), 10
        )

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if data["body"] is not None and len(data["hands"]) == 2:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.05)
    publishers = [
        info.node_name for info in node.get_publishers_info_by_topic("/arm_sdk")
    ]
    node.destroy_node()
    rclpy.try_shutdown()
    return data, publishers


def _hand_clearance(live_body, live_hands):
    try:
        import mujoco
        import ik
        import mujoco_bottle as mb
    except Exception as exc:  # noqa: BLE001
        return {"error": f"local clearance check unavailable: {exc}"}

    model, data, _scene, base, quat = mb.build_scene()
    pose = ik.load_pose()
    mb.reset(model, data, pose, base, quat)
    for name, value in zip(ik.ORDER, live_body):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = float(value)
    for side in ("left", "right"):
        hand = live_hands.get(side)
        if hand is None:
            hand = mb.load_hands()[side]
        for f, value in zip(mb.FINGERS, hand):
            data.qpos[model.jnt_qposadr[model.joint(f"{side}_hand_{f}_joint").id]] = float(value)
    mujoco.mj_forward(model, data)

    hand_geoms = {
        side: [gi for gi in range(model.ngeom)
               if model.body(model.geom_bodyid[gi]).name.startswith(f"{side}_hand_")]
        for side in ("left", "right")
    }
    body_geoms = {
        "hips": [gi for gi in range(model.ngeom)
                 if model.body(model.geom_bodyid[gi]).name.startswith(("left_hip", "right_hip"))],
        "legs": [gi for gi in range(model.ngeom)
                 if model.body(model.geom_bodyid[gi]).name.startswith(
                     ("left_hip", "right_hip", "left_knee", "right_knee",
                      "left_ankle", "right_ankle"))],
        "torso": [gi for gi in range(model.ngeom)
                  if model.body(model.geom_bodyid[gi]).name.startswith(("pelvis", "waist", "torso"))],
    }
    result = {}
    for side, hand_ids in hand_geoms.items():
        result[side] = {}
        for group, body_ids in body_geoms.items():
            worst = 1.0
            pair = ("", "")
            for a in hand_ids:
                for b in body_ids:
                    dist = float(mujoco.mj_geomDistance(model, data, a, b, 1.0, None))
                    if dist < worst:
                        worst = dist
                        pair = (model.body(model.geom_bodyid[a]).name,
                                model.body(model.geom_bodyid[b]).name)
            result[side][group] = {
                "clearance_mm": worst * 1000.0,
                "pair": pair,
            }
    return result


def _compare(saved_names, saved_positions, live_by_name, label):
    missing = [n for n in saved_names if n not in live_by_name]
    if missing:
        return None, f"{label}: missing live joints {missing}"
    worst, worst_name = 0.0, ""
    for name, value in zip(saved_names, saved_positions):
        delta = abs(float(live_by_name[name]) - float(value))
        if delta > worst:
            worst, worst_name = delta, name
    return worst, worst_name


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--timeout", type=float, default=5.0)
    parser.add_argument("--pose-tolerance", type=float, default=0.05)
    parser.add_argument("--plan", type=Path,
                        default=FIXTURES / "moveit_plan_staged.json")
    args = parser.parse_args(argv)
    domain = os.environ.get("ROS_DOMAIN_ID", "0")
    print(f"ROS_DOMAIN_ID={domain} (preflight assumes the robot domain 0)")

    blockers: list[str] = []
    warnings: list[str] = []
    stack_running, stack_output = _stack_status()
    print(f"MoveIt stack: {'RUNNING' if stack_running else 'not running'}")
    if stack_running and stack_output:
        print(stack_output)

    try:
        live, publishers = _read_live(args.timeout)
    except Exception as exc:  # noqa: BLE001
        print(f"robot state: FAIL ({exc})")
        return 1
    print(f"/arm_sdk publishers ({len(publishers)}): {publishers or 'none'}")
    if domain not in ("", "0"):
        blockers.append(
            f"preflight is reading ROS_DOMAIN_ID={domain}, not the robot's domain 0"
        )
    if not stack_running and publishers:
        blockers.append(
            "/arm_sdk is owned while run_g1_moveit.sh reports no stack; "
            "find and disable the other owner before starting"
        )
    if stack_running and (len(publishers) != 1 or publishers[0] != "g1_trajectory"):
        blockers.append(
            "stack is running but /arm_sdk does not have exactly one g1_trajectory owner"
        )
    if live["body"] is None:
        blockers.append("no /lowstate received")
        print("live body: MISSING")
    else:
        print(f"live body: {len(live['body'])} joints")
    print(f"live hands: {sorted(live['hands']) or 'missing'}")
    if len(live["hands"]) != 2:
        warnings.append("could not read both hand states")

    if live["body"] is not None:
        import ik

        live_all = {n: v for n, v in zip(ik.ORDER, live["body"])}
        for side in ("left", "right"):
            if side in live["hands"]:
                for n, v in zip(HAND_JOINT_NAMES[side], live["hands"][side]):
                    live_all[n] = v
        saved_pose = json.loads((FIXTURES / "current_pose.json").read_text())["q"]
        saved_hands = json.loads((FIXTURES / "current_hands.json").read_text())
        deviation, joint = _compare(
            list(ik.ORDER), saved_pose, live_all, "current_pose.json"
        )
        if deviation is None:
            blockers.append(joint)
        else:
            print(f"current_pose.json deviation: {deviation * 1000:.1f} mrad ({joint})")
            if deviation > 0.02:
                warnings.append(
                    "current_pose.json is stale; refresh with tools/save_pose.py before planning"
                )
        for side in ("left", "right"):
            if side not in live["hands"]:
                continue
            delta = max(abs(float(a) - float(b))
                        for a, b in zip(live["hands"][side], saved_hands[side]))
            print(f"current_hands.json {side} deviation: {delta * 1000:.1f} mrad")
            if delta > 0.02:
                warnings.append(
                    "current_hands.json is stale; refresh with tools/save_hand_state.py"
                )

        if args.plan.is_file():
            plan = json.loads(args.plan.read_text())
            start = plan.get("start_state") or {}
            names = list(start.get("joint_names", []))
            positions = list(start.get("positions", []))
            if not names:
                blockers.append(
                    f"{args.plan} has no full start_state fingerprint; regenerate before executing"
                )
            else:
                delta, joint = _compare(names, positions, live_all, "plan start_state")
                if delta is None:
                    blockers.append(joint)
                else:
                    print(f"plan start_state deviation: {delta * 1000:.1f} mrad ({joint})")
                    if delta > args.pose_tolerance:
                        blockers.append(
                            f"live pose differs from plan start by {delta:.3f} rad at {joint}; replan"
                        )
        else:
            warnings.append(f"no staged plan at {args.plan}")

        clearance = _hand_clearance(live["body"], live["hands"])
        if "error" in clearance:
            warnings.append(clearance["error"])
        else:
            for side in ("left", "right"):
                for group in ("hips", "legs", "torso"):
                    entry = clearance[side][group]
                    print(f"{side} hand vs {group}: {entry['clearance_mm']:+.1f} mm "
                          f"{entry['pair']}")
                if clearance[side]["hips"]["clearance_mm"] < 0.0:
                    blockers.append(
                        f"{side} closed hand overlaps the {side} hip in the local "
                        "geometry check; do not continue planning (I-14 pattern)"
                    )

    if blockers:
        print("\nBLOCKERS:")
        for item in blockers:
            print(f"  - {item}")
    if warnings:
        print("\nWARNINGS:")
        for item in warnings:
            print(f"  - {item}")
    if blockers:
        print("\nVERDICT: BLOCKED -- fix the blockers above before planning or motion.")
        return 1
    print("\nVERDICT: no blocking preflight failures.")
    if stack_running:
        print("A MoveIt stack is already running; do not start a second one.")
    else:
        print("No stack is running. For offline planning use g1_plan.launch.py on ROS_DOMAIN_ID=77.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
