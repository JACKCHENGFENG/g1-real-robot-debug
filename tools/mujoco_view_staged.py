#!/usr/bin/env python3
"""Interactive MuJoCo viewer for a staged grasp plan (offline, no robot access).

Plays the saved ``approach_closed -> open -> descend_open -> close -> lift``
plan in the measured bottle scene.  For the 2026-12-19 I-51 staging plan it
shows the hand rising on the robot's right side first, then moving over the
table at height, instead of sweeping low behind the table edge.

    MUJOCO_GL=glfw python3 tools/mujoco_view_staged.py \
        --plan log/g1_agent/retract_candidates/plan_C30_staged_sim.json

The window loops by default; close it to stop.  The lift at the end is the
MuJoCo validation lift, not part of the real ``execute`` close.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import mujoco
import mujoco.viewer

WS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WS / "tools"))
sys.path.insert(0, str(WS / "src"))

import ik  # noqa: E402
import mujoco_bottle as mb  # noqa: E402

ARM = list(ik.ARM_JOINTS["right"])
FINGERS = list(mb.FINGERS)
#: FINGERS order: thumb_0, thumb_1, thumb_2, middle_0, middle_1, index_0, index_1.
THUMB_JOINTS = (0, 1, 2)


def smooth(u: float) -> float:
    u = min(1.0, max(0.0, float(u)))
    return u * u * (3.0 - 2.0 * u)


def sample(points, t: float) -> np.ndarray:
    times = np.array([float(p["t"]) for p in points])
    qs = np.array([p["q"] for p in points], float)
    t = min(max(float(t), float(times[0])), float(times[-1]))
    i = int(np.searchsorted(times, t, side="right") - 1)
    i = min(max(i, 0), len(times) - 2)
    dt = times[i + 1] - times[i]
    u = 0.0 if dt <= 1e-12 else (t - times[i]) / dt
    return qs[i] + (qs[i + 1] - qs[i]) * u


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--plan", type=Path,
        default=WS / "tools/fixtures/moveit_plan_staged.json",
    )
    ap.add_argument("--speed", type=float, default=0.8,
                    help="playback speed relative to real time (default 0.8)")
    ap.add_argument("--once", action="store_true",
                    help="play one cycle and exit; default loops until closed")
    ap.add_argument("--no-lift", action="store_true",
                    help="stop after closing the hand (like the real execute)")
    ap.add_argument("--pause-staging", type=float, default=1.0,
                    help="hold the high right-side staging pose this many "
                         "seconds for inspection (default 1.0)")
    ap.add_argument("--close-thumb-delay", type=float, default=0.0,
                    help="I-64: during the close, hold the thumb back this "
                         "many seconds so the fingers close first (0-2 s; "
                         "default 0 = simultaneous, like the old hand_bridge). "
                         "The real execute uses --close-thumb-delay 1.0.")
    ap.add_argument("--long-table", action="store_true",
                    help="render the plan's long table guard instead of the "
                         "measured table extents")
    args = ap.parse_args(argv)
    if not math.isfinite(args.speed) or args.speed <= 0.0:
        raise SystemExit("--speed must be > 0")
    if (
        not math.isfinite(args.close_thumb_delay)
        or args.close_thumb_delay < 0.0
        or args.close_thumb_delay > 2.0
    ):
        raise SystemExit("--close-thumb-delay must be in [0, 2.0] s")

    plan = json.loads(args.plan.read_text(encoding="utf-8"))
    if [s["name"] for s in plan["stages"]] != ["approach_closed", "descend_open"]:
        raise SystemExit("expected approach_closed + descend_open stages")
    approach = plan["stages"][0]["points"]
    descent = plan["stages"][1]["points"]
    q_pre = np.array(approach[-1]["q"], float)
    q_g = np.array(descent[-1]["q"], float)
    q_lift = np.array(plan["target"]["q_lift"], float)
    current_arm = np.array(plan["validation"]["current_arm"], float)
    target = plan["target"]

    # Replay against the plan's own scene and start state, like the headless
    # replay, so an archived plan is never paired with newer live fixtures.
    scene_doc = (
        json.loads(json.dumps(plan["scene"]))
        if plan.get("scene") else json.loads(mb.SCENE.read_text(encoding="utf-8"))
    )
    guard = plan.get("table_guard") or {}
    if args.long_table:
        if not guard.get("enabled"):
            raise SystemExit("--long-table needs a plan with an enabled table_guard")
        for key in ("x_min", "x_max", "y_min", "y_max"):
            if key not in guard:
                raise SystemExit(f"plan table_guard lacks {key!r}")
            scene_doc["table"][key] = float(guard[key])
    model, data, _scene, base, quat = mb.build_scene(scene_doc)
    pose, hands = mb.plan_start_state(plan)
    closed_right = np.array(hands["right"], float)
    open_right = np.zeros(len(FINGERS), float)
    left_hand = np.array(hands["left"], float)
    mb.reset(model, data, pose, base, quat, hands=hands)
    arm_dofs = [int(model.jnt_dofadr[model.joint(n).id]) for n in ARM]
    grasp_body = model.body("right_grasp_link").id

    # ---- staging time in the approach trajectory
    staging_q = target.get("approach_staging_q")
    staging_idx = None
    staging_time = None
    if staging_q:
        staging_q = np.asarray(staging_q, float)
        staging_idx = min(
            range(len(approach)),
            key=lambda i: float(np.max(np.abs(
                np.asarray(approach[i]["q"], float) - staging_q
            ))),
        )
        staging_time = float(approach[staging_idx]["t"])
    t_app = float(approach[-1]["t"])
    t_desc = float(descent[-1]["t"])

    # ---- find the retract -> forward split in the open-hand descent
    retract_x = float(target.get("descent_retract_x_m", 0.0) or 0.0)
    retract_time = 0.0
    if retract_x > 0.0:
        target_x = float(target["grasp_link_position_pelvis"][0])
        retract_target_x = target_x - retract_x
        retract_time = t_desc
        for point in descent:
            mb.reset(model, data, pose, base, quat)
            for name, value in zip(ARM, point["q"]):
                data.qpos[model.jnt_qposadr[model.joint(name).id]] = float(value)
            mujoco.mj_forward(model, data)
            # The vertical retract keeps x at the retracted target; the
            # forward phase is where x starts moving back towards grasp_x.
            if float(data.xpos[grasp_body][0]) >= retract_target_x + 0.002:
                retract_time = float(point["t"])
                break

    # ---- I-52 low side approach: locate the side-low waypoint in descent
    side_low_target = None
    side_low_time = None
    if target.get("side_approach"):
        sl = target.get("side_approach_side_low_position_pelvis")
        if sl is not None:
            side_low_target = np.asarray(sl, float)
            best = (1e9, 0.0)
            for point in descent:
                mb.reset(model, data, pose, base, quat)
                for name, value in zip(ARM, point["q"]):
                    data.qpos[model.jnt_qposadr[model.joint(name).id]] = float(value)
                mujoco.mj_forward(model, data)
                dist = float(np.linalg.norm(
                    data.xpos[grasp_body] - side_low_target
                ))
                if dist < best[0]:
                    best = (dist, float(point["t"]))
            side_low_time = best[1]

    # ---- I-54 forward approach: wind-up and forward lift stages
    forward_labels = None
    forward_times = []
    if target.get("forward_approach"):
        stage_qs = target.get("forward_stage_q") or []
        stage_labels = [
            str(label) for label in (target.get("forward_stage_labels") or [])
        ]
        forward_labels = stage_labels + ["4/4 palm over bottle"]
        for q in stage_qs:
            q = np.asarray(q, float)
            idx = min(
                range(len(approach)),
                key=lambda i: float(np.max(np.abs(
                    np.asarray(approach[i]["q"], float) - q
                ))),
            )
            forward_times.append(float(approach[idx]["t"]))
        forward_times.append(t_app)

    def set_initial():
        mb.reset(model, data, pose, base, quat)
        for name in ik.ORDER:
            if model.actuator(name) is not None:
                data.ctrl[model.actuator(name).id] = pose.get(name, 0.0)
        for name, value in zip(ARM, current_arm):
            data.ctrl[model.actuator(name).id] = float(value)
        for f, value in zip(FINGERS, closed_right):
            data.ctrl[model.actuator(f"right_hand_{f}_joint").id] = float(value)
        for f, value in zip(FINGERS, left_hand):
            data.ctrl[model.actuator(f"left_hand_{f}_joint").id] = float(value)
        mujoco.mj_forward(model, data)

    def set_command(q_arm, right_hand):
        for name in ik.ORDER:
            if model.actuator(name) is not None:
                data.ctrl[model.actuator(name).id] = pose.get(name, 0.0)
        for name, value in zip(ARM, q_arm):
            data.ctrl[model.actuator(name).id] = float(value)
        for f, value in zip(FINGERS, right_hand):
            data.ctrl[model.actuator(f"right_hand_{f}_joint").id] = float(value)
        for f, value in zip(FINGERS, left_hand):
            data.ctrl[model.actuator(f"left_hand_{f}_joint").id] = float(value)

    def hold(q_arm):
        return lambda _u: (q_arm, closed_right)

    def approach_span(t0, t1, hand):
        return lambda u: (sample(approach, t0 + (t1 - t0) * u), hand)

    def hand_span(q_arm, h0, h1):
        return lambda u: (q_arm, h0 + (h1 - h0) * smooth(u))

    def descent_span(t0, t1):
        return lambda u: (sample(descent, t0 + (t1 - t0) * u), open_right)

    # ---- build the playback phases
    phases = [("START: closed hand at rest", 0.6, hold(current_arm))]
    if forward_labels:
        prev_t = 0.0
        for label, t_end in zip(forward_labels, forward_times):
            if t_end - prev_t > 0.05:
                phases.append((
                    label, t_end - prev_t,
                    approach_span(prev_t, t_end, closed_right),
                ))
            prev_t = t_end
    elif side_low_target is not None:
        phases.append((
            "1/4 RIGHT-SIDE APPROACH: closed hand goes out to the RIGHT (low)",
            t_app,
            approach_span(0.0, t_app, closed_right),
        ))
    elif staging_time is not None and staging_time > 0.05 and args.pause_staging >= 0:
        phases.append((
            "1/4 RAISE hand UP on the RIGHT side (clear of table)",
            staging_time,
            approach_span(0.0, staging_time, closed_right),
        ))
        if args.pause_staging > 0.0:
            phases.append((
                "STAGING: high right-side pose, clear of the table",
                args.pause_staging,
                lambda _u, q=np.asarray(approach[staging_idx]["q"], float): (
                    q, closed_right
                ),
            ))
        if t_app - staging_time > 0.05:
            phases.append((
                "2/4 MOVE OVER the table at height",
                t_app - staging_time,
                approach_span(staging_time, t_app, closed_right),
            ))
    else:
        phases.append((
            "APPROACH over the table (closed hand)",
            t_app,
            approach_span(0.0, t_app, closed_right),
        ))
    phases.append((
        "2/4 SIDE PRE-GRASP right of bottle; opens here (15 cm guard floor)"
        if side_low_target is not None else "PRE-GRASP above the bottle",
        0.5 if side_low_target is not None else 0.4,
        hold(q_pre),
    ))
    phases.append(("OPEN right hand", 1.4, hand_span(q_pre, closed_right, open_right)))
    phases.append(("", 0.25, lambda _u: (q_pre, open_right)))
    if (
        side_low_target is not None
        and side_low_time is not None
        and side_low_time > 0.02
        and t_desc - side_low_time > 0.02
    ):
        phases.append((
            "3/4 LOWER at the right side to ~5 cm above the table",
            side_low_time,
            descent_span(0.0, side_low_time),
        ))
        phases.append((
            "4/4 MOVE IN from the right to the bottle body",
            t_desc - side_low_time,
            descent_span(side_low_time, t_desc),
        ))
    elif retract_x > 0.0 and retract_time > 0.02:
        descend_prefix = "5/6" if forward_labels else "3/4"
        move_prefix = "6/6" if forward_labels else "4/4"
        phases.append((
            f"{descend_prefix} VERTICAL DESCENT at x-{retract_x * 1000:.0f} mm (clear cap)",
            retract_time,
            descent_span(0.0, retract_time),
        ))
        if t_desc - retract_time > 0.02:
            phases.append((
                f"{move_prefix} MOVE FORWARD {retract_x * 1000:.0f} mm to grasp target",
                t_desc - retract_time,
                descent_span(retract_time, t_desc),
            ))
    else:
        phases.append(("DESCEND open hand to grasp target", t_desc, descent_span(0.0, t_desc)))
    phases.append(("AT GRASP TARGET", 0.35, lambda _u: (q_g, open_right)))
    if args.close_thumb_delay > 0.0:
        delay = float(args.close_thumb_delay)
        close_dur = 1.4
        close_total = close_dur + delay

        def staged_close_span(q_arm, h0, h1):
            def fn(u):
                t = float(u) * close_total
                hand = []
                for j in range(len(FINGERS)):
                    start = delay if j in THUMB_JOINTS else 0.0
                    uj = min(1.0, max(0.0, (t - start) / close_dur))
                    hand.append(
                        float(h0[j] + (h1[j] - h0[j]) * smooth(uj))
                    )
                return q_arm, tuple(hand)
            return fn

        phases.append((
            f"CLOSE right hand (thumb delayed {delay:.1f} s: fingers first)",
            close_total,
            staged_close_span(q_g, open_right, closed_right),
        ))
    else:
        phases.append((
            "CLOSE right hand", 1.4,
            hand_span(q_g, open_right, closed_right),
        ))
    phases.append(("CLOSED - holding", 0.6, lambda _u: (q_g, closed_right)))
    if not args.no_lift:
        phases.append((
            "LIFT 8 cm (MuJoCo validation only; real execute stops at close)",
            1.3,
            lambda u: (q_g + (q_lift - q_g) * smooth(u), closed_right),
        ))
        phases.append(("LIFTED (simulation only)", 1.6, lambda _u: (q_lift, closed_right)))

    # ---- launch the interactive viewer
    viewer = mujoco.viewer.launch_passive(model, data)
    try:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        viewer.cam.distance = 1.35
        viewer.cam.azimuth = 100.0
        viewer.cam.elevation = -12.0
        viewer.cam.lookat[:] = [0.20, -0.02, 0.04]
        dt = float(model.opt.timestep)
        while viewer.is_running():
            set_initial()
            sync_due = 0.0
            for label, duration, state_fn in phases:
                if not viewer.is_running():
                    break
                wall_start = time.perf_counter()
                sim_elapsed = 0.0
                while sim_elapsed < duration and viewer.is_running():
                    u = min(1.0, sim_elapsed / max(duration, 1e-9))
                    q_arm, right_hand = state_fn(u)
                    set_command(q_arm, right_hand)
                    data.qfrc_applied[arm_dofs] = data.qfrc_bias[arm_dofs]
                    mujoco.mj_step(model, data)
                    sim_elapsed += dt
                    now = time.perf_counter()
                    wall_target = wall_start + sim_elapsed / args.speed
                    if now < wall_target:
                        time.sleep(min(wall_target - now, 0.004))
                    if now >= sync_due:
                        viewer.set_texts((
                            mujoco.mjtFontScale.mjFONTSCALE_150,
                            mujoco.mjtGridPos.mjGRID_TOPLEFT,
                            label,
                            f"{u * 100:3.0f}%",
                        ))
                        viewer.sync()
                        sync_due = now + 0.05
                if not viewer.is_running():
                    break
            if args.once:
                break
            # brief end-of-cycle hold before looping
            end_hold = time.perf_counter() + 1.5
            while viewer.is_running() and time.perf_counter() < end_hold:
                viewer.sync()
                time.sleep(0.05)
    finally:
        viewer.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
