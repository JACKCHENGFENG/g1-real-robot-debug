#!/usr/bin/env python3
"""Replay the staged grasp plan (closed approach -> open -> descend -> close -> lift).

This is the MuJoCo counterpart of ``tools/moveit_plan_staged.py``.  It uses the
exact planned trajectories and the measured hands, starting with the right hand
closed.  Self-collision is disabled in this model; the arm is held with gravity
feed-forward, as in the earlier replay.  It is a geometry / sequence rehearsal,
not a guarantee about the real arm's droop.

    MUJOCO_GL=glfw python3 tools/mujoco_play_staged.py
    MUJOCO_GL=glfw python3 tools/mujoco_play_staged.py \
        --render-dir tools/fixtures/staged_replay

Pass ``--close-thumb-delay 1.0`` to rehearse the I-64 staged close that
``execute --close-thumb-delay 1.0`` uses (fingers close first, thumb follows).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import mujoco
from PIL import Image

import ik
import mujoco_bottle as mb

WS = Path(__file__).resolve().parent.parent
FIXTURES = WS / "tools" / "fixtures"
DEFAULT_PLAN = FIXTURES / "moveit_plan_staged.json"
ARM = list(ik.ARM_JOINTS["right"])
WORLD = {"table", "bottle"}
FINGERS = list(mb.FINGERS)
#: FINGERS order: thumb_0, thumb_1, thumb_2, middle_0, middle_1, index_0, index_1.
THUMB_JOINTS = (0, 1, 2)
#: Nominal close duration of the non-thumb fingers (I-64 replay baseline).
CLOSE_DUR_S = 1.8


def smooth(u: float) -> float:
    u = min(1.0, max(0.0, u))
    return u * u * (3.0 - 2.0 * u)


def sample(points, t):
    times = np.array([p["t"] for p in points], float)
    qs = np.array([p["q"] for p in points], float)
    t = min(max(float(t), 0.0), float(times[-1]))
    i = int(np.searchsorted(times, t, side="right") - 1)
    i = min(max(i, 0), len(times) - 2)
    dt = times[i + 1] - times[i]
    u = 0.0 if dt <= 1e-12 else (t - times[i]) / dt
    return qs[i] + (qs[i + 1] - qs[i]) * u


def arm_at(t, current_arm, stages, times):
    approach, descent = stages
    t0 = times["hold0"]
    if t < t0:
        return np.asarray(current_arm, float)
    if t < times["approach_end"]:
        return sample(approach["points"], t - t0)
    if t < times["open_end"]:
        return np.asarray(approach["points"][-1]["q"], float)
    if t < times["descent_end"]:
        return sample(descent["points"], t - times["open_end"])
    if t < times["close_end"]:
        return np.asarray(descent["points"][-1]["q"], float)
    u = (t - times["close_end"]) / (times["lift_end"] - times["close_end"])
    q_g = np.asarray(descent["points"][-1]["q"], float)
    return q_g + (times["q_lift"] - q_g) * smooth(u)


def close_phase_label(elapsed_s: float, thumb_delay_s: float) -> str:
    """Phase label during a close (I-64): fingers-first window vs thumb window."""
    delay = float(thumb_delay_s)
    if delay <= 0.0:
        return "close"
    return "close_fingers" if float(elapsed_s) < delay else "close_thumb"


def hand_at(t, times, closed, open_pose, thumb_delay_s=0.0):
    """Right-hand pose over time, with I-64 optional staged close.

    ``thumb_delay_s == 0`` reproduces the old simultaneous close over the
    whole close phase.  With a positive delay the index/middle fingers close
    first over the nominal ``CLOSE_DUR_S`` and the thumb starts after
    ``thumb_delay_s``, matching ``hand_bridge``'s staged close.
    """
    if t < times["open_start"]:
        return closed
    if t < times["open_end"]:
        u = (t - times["open_start"]) / (times["open_end"] - times["open_start"])
        return closed + (open_pose - closed) * smooth(u)
    if t < times["close_start"]:
        return open_pose
    if t < times["close_end"]:
        delay = float(thumb_delay_s)
        close_dur = max(
            (times["close_end"] - times["close_start"]) - delay, 1e-9
        )
        elapsed = t - times["close_start"]
        hand = np.empty(len(closed))
        for j in range(len(closed)):
            start = delay if j in THUMB_JOINTS else 0.0
            u = min(1.0, max(0.0, (elapsed - start) / close_dur))
            hand[j] = open_pose[j] + (closed[j] - open_pose[j]) * smooth(u)
        return hand
    return closed


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--plan", type=Path, default=DEFAULT_PLAN)
    ap.add_argument("--render-dir", type=Path, default=None)
    ap.add_argument("--gif", type=Path, default=None,
                    help="render an animation of the whole replay to this GIF")
    ap.add_argument("--gif-fps", type=float, default=6.0)
    ap.add_argument("--gif-size", type=int, nargs=2, default=(640, 480),
                    metavar=("WIDTH", "HEIGHT"))
    ap.add_argument("--long-table", action="store_true",
                    help="render the plan's table_guard extents (long/wide table) "
                         "while keeping the measured tabletop height")
    ap.add_argument("--close-thumb-delay", type=float, default=0.0,
                    help="I-64: hold the thumb back this many seconds during "
                         "the close so the fingers close first (0-2 s; "
                         "default 0 = simultaneous close).  Use the same value "
                         "as execute --close-thumb-delay (1.0 for the current "
                         "grasp standard) so the replay validates the real "
                         "close mode.")
    args = ap.parse_args(argv)
    if (
        not math.isfinite(args.close_thumb_delay)
        or args.close_thumb_delay < 0.0
        or args.close_thumb_delay > 2.0
    ):
        raise SystemExit("--close-thumb-delay must be in [0, 2.0] s")

    plan = json.loads(args.plan.read_text())
    if list(plan["joint_names"]) != ARM:
        raise SystemExit(f"plan joint order {plan['joint_names']} != {ARM}")
    stages = plan["stages"]
    if [s["name"] for s in stages] != ["approach_closed", "descend_open"]:
        raise SystemExit("expected approach_closed + descend_open")
    if [s["hand"] for s in stages] != ["closed", "open"]:
        raise SystemExit("staged plan has the wrong hand states")
    q_lift = np.array(plan["target"]["q_lift"], float)
    q_g = np.array(plan["target"]["q_g"], float)
    current_arm = np.array(plan["validation"]["current_arm"], float)

    # Replay against the plan's own scene and start state (I-64 follow-up):
    # archived plans must not be paired with newer live fixtures.
    scene_doc = (
        json.loads(json.dumps(plan["scene"]))
        if plan.get("scene") else json.loads(mb.SCENE.read_text())
    )
    guard = plan.get("table_guard") or {}
    if args.long_table:
        if not guard.get("enabled"):
            raise SystemExit("--long-table needs a plan with an enabled table_guard")
        for key in ("x_min", "x_max", "y_min", "y_max"):
            if key not in guard:
                raise SystemExit(f"plan table_guard lacks {key!r}")
            scene_doc["table"][key] = float(guard[key])
    model, data, scene, base, quat = mb.build_scene(scene_doc)
    pose, hands = mb.plan_start_state(plan)
    mb.reset(model, data, pose, base, quat, hands=hands)
    closed = np.array(hands["right"], float)
    open_pose = np.zeros(len(FINGERS))
    left_hand = np.array(hands["left"], float)

    # Timeline: hold, closed-hand approach, open, open-hand descent, close, lift.
    approach_dur = float(stages[0]["points"][-1]["t"])
    descent_dur = float(stages[1]["points"][-1]["t"])
    times = {
        "hold0": 0.5,
        "approach_end": 0.5 + approach_dur,
        "open_start": 0.5 + approach_dur + 0.3,
        "open_end": 0.5 + approach_dur + 0.3 + 1.8,
        "descent_end": 0.5 + approach_dur + 0.3 + 1.8 + descent_dur,
        "close_start": 0.5 + approach_dur + 0.3 + 1.8 + descent_dur + 0.3,
        "close_end": (
            0.5 + approach_dur + 0.3 + 1.8 + descent_dur + 0.3
            + CLOSE_DUR_S + args.close_thumb_delay
        ),
        "lift_end": (
            0.5 + approach_dur + 0.3 + 1.8 + descent_dur + 0.3
            + CLOSE_DUR_S + args.close_thumb_delay + 1.4
        ),
        "q_lift": q_lift,
    }
    end = times["lift_end"] + 1.0

    arm_dofs = [int(model.jnt_dofadr[model.joint(n).id]) for n in ARM]
    bottle_adr = int(model.jnt_qposadr[model.joint("bottle_free").id])
    grasp_body = model.body("right_grasp_link").id

    def set_initial():
        mb.reset(model, data, pose, base, quat)
        for name in ik.ORDER:
            data.ctrl[model.actuator(name).id] = pose[name]
        for name, value in zip(ARM, current_arm):
            data.ctrl[model.actuator(name).id] = float(value)
        for f, value in zip(FINGERS, closed):
            data.ctrl[model.actuator(f"right_hand_{f}_joint").id] = float(value)
            data.ctrl[model.actuator(f"left_hand_{f}_joint").id] = float(value)
        mujoco.mj_forward(model, data)

    def set_command(q, right_hand):
        for name in ik.ORDER:
            data.ctrl[model.actuator(name).id] = pose.get(name, 0.0)
        for name, value in zip(ARM, q):
            data.ctrl[model.actuator(name).id] = float(value)
        for f, value in zip(FINGERS, right_hand):
            data.ctrl[model.actuator(f"right_hand_{f}_joint").id] = float(value)
        for f, value in zip(FINGERS, left_hand):
            data.ctrl[model.actuator(f"left_hand_{f}_joint").id] = float(value)

    def phase(t):
        if t < times["hold0"]:
            return "hold"
        if t < times["approach_end"]:
            return "approach"
        if t < times["open_end"]:
            return "open"
        if t < times["descent_end"]:
            return "descent"
        if t < times["close_end"]:
            return close_phase_label(
                t - times["close_start"], args.close_thumb_delay
            )
        if t < times["lift_end"]:
            return "lift"
        if t < end - 0.1:
            return "hold_lifted"
        return "end"

    records = {}
    snaps = {}
    bottle_base = data.qpos[bottle_adr:bottle_adr + 3].copy()

    def snapshot():
        b = data.qpos[bottle_adr:bottle_adr + 3]
        return {
            "bottle_rise_mm": round(float((b[2] - bottle_base[2]) * 1000), 1),
            "hand_z_vs_target_mm": round(
                float((data.xpos[grasp_body][2] - q_g_target[2]) * 1000), 1
            ),
            "arm_err_rad": round(
                float(np.max(np.abs(
                    np.array([data.qpos[model.jnt_qposadr[model.joint(n).id]]
                              for n in ARM]) - q_G
                ))), 3
            ),
        }

    q_g_target = np.array(plan["target"]["grasp_link_position_pelvis"], float)
    q_G = q_g

    def scan():
        for i in range(data.ncon):
            contact = data.contact[i]
            a = model.body(model.geom_bodyid[contact.geom1]).name
            b = model.body(model.geom_bodyid[contact.geom2]).name
            if a in WORLD and b in WORLD:
                continue
            if a not in WORLD and b not in WORLD:
                continue
            obj = "table" if "table" in (a, b) else "bottle"
            other = b if a == obj else a
            rec = records.setdefault((phase(t_now), obj), {"pairs": set(), "max_pen": 0.0})
            rec["pairs"].add(other)
            rec["max_pen"] = max(rec["max_pen"], max(0.0, -float(contact.dist)))

    def render(tag):
        if args.render_dir is None:
            return
        args.render_dir.mkdir(parents=True, exist_ok=True)
        mb.render(model, data, args.render_dir / f"{tag}.png", "close",
                  cam=(0.48, 105, -8), cam_lookat=(0.30, 0.01, 0.10))

    gif_renderer = None
    gif_camera = None
    gif_frames = []
    gif_period = 1.0 / max(float(args.gif_fps), 1e-6)
    next_gif_t = gif_period
    if args.gif is not None:
        width, height = args.gif_size
        gif_renderer = mujoco.Renderer(model, int(height), int(width))
        gif_camera = mujoco.MjvCamera()
        gif_camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        # Wide side view: the robot, the whole approach and the table edge.
        gif_camera.distance, gif_camera.azimuth, gif_camera.elevation = 1.35, 100, -12
        gif_camera.lookat[:] = [0.20, -0.02, 0.04]

    def capture_gif():
        if gif_renderer is None:
            return
        gif_renderer.update_scene(data, gif_camera)
        image = Image.fromarray(gif_renderer.render())
        gif_frames.append(image.convert("P", palette=Image.ADAPTIVE, colors=128))

    set_initial()
    capture_gif()
    t_now = 0.0
    dt = model.opt.timestep
    while t_now < end:
        q = arm_at(t_now, current_arm, stages, times)
        right_hand = hand_at(t_now, times, np.array(closed), open_pose,
                             args.close_thumb_delay)
        set_command(q, right_hand)
        data.qfrc_applied[arm_dofs] = data.qfrc_bias[arm_dofs]
        mujoco.mj_step(model, data)
        t_now += dt
        scan()
        for label, when in (
            ("approach_end", times["approach_end"]),
            ("open_end", times["open_end"]),
            ("grasp", times["descent_end"]),
            ("closed", times["close_end"]),
            ("lifted", times["lift_end"]),
        ):
            if label not in snaps and t_now >= when:
                snaps[label] = snapshot()
                render(label)
        if t_now >= next_gif_t:
            capture_gif()
            while next_gif_t <= t_now:
                next_gif_t += gif_period
    print("---- staged replay report ----")
    if args.close_thumb_delay > 0.0:
        print(f"  close      : thumb delayed {args.close_thumb_delay:.2f} s "
              "(I-64 staged close)")
    if records:
        for (ph, obj), rec in sorted(records.items()):
            print(f"  {ph:10s} {obj:6s}: contacts {sorted(rec['pairs'])}, "
                  f"max_penetration {rec['max_pen'] * 1000:.1f} mm")
    else:
        print("  no table/bottle contacts")
    for label, value in snaps.items():
        print(f"  {label}: {value}")
    b = data.qpos[bottle_adr:bottle_adr + 3]
    rq = data.qpos[bottle_adr + 3:bottle_adr + 7]
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, rq)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(m.reshape(3, 3)[2, 2])))))
    final_rise_mm = float((b[2] - bottle_base[2]) * 1000)
    print(f"  final: bottle rise {final_rise_mm:.1f} mm, tilt {tilt:.1f} deg")
    # I-30: the old replay returned success even when the bottle was not
    # supported by the guard table (bottle at the guard x_min): it simply
    # free-fell for the whole rehearsal and reported a rise of -4.3e6 mm.
    # Require a plausible lift so ``prepare --sim-verify`` cannot accept an
    # unsupported/fallen bottle or an unstable replay.
    if not (-20.0 <= final_rise_mm <= 200.0) or tilt > 45.0:
        print(
            "  ERROR: implausible replay result: bottle is unsupported/fallen "
            f"(rise {final_rise_mm:.1f} mm, tilt {tilt:.1f} deg); refusing to "
            "treat this replay as validation",
            file=sys.stderr,
        )
        if gif_renderer is not None:
            gif_renderer.close()
        return 2
    if args.render_dir:
        print(f"  renders: {args.render_dir}")
    if args.gif and gif_frames:
        args.gif.parent.mkdir(parents=True, exist_ok=True)
        duration_ms = max(1, int(round(1000.0 / args.gif_fps)))
        gif_frames[0].save(
            args.gif,
            save_all=True,
            append_images=gif_frames[1:],
            duration=duration_ms,
            loop=0,
            optimize=True,
        )
        print(f"  animation: {args.gif} ({len(gif_frames)} frames, "
              f"{args.gif_fps:.1f} fps)")
    if gif_renderer is not None:
        gif_renderer.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
