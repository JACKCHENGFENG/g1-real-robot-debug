#!/usr/bin/env python3
"""Replay the MoveIt plan (tools/fixtures/moveit_plan.json) in MuJoCo.

Sequence: hold at the measured current pose with the real closed hands -> open
the right hand (the MoveIt plan assumes it open) -> play the MoveIt OMPL +
Cartesian trajectory at its planned timing -> hold -> close the right hand ->
lift 8 cm -> open -> reset/loop.

    MUJOCO_GL=glfw python3 tools/mujoco_play_moveit.py --headless   # report only
    MUJOCO_GL=glfw python3 tools/mujoco_play_moveit.py              # viewer

The MuJoCo scene (table, bottle) and the robot pose are the same fixtures the
MoveIt stack used.  Self-collision is disabled in this MuJoCo model.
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

import ik
import mujoco_bottle as mb
import mujoco_view_bottle as vb

WS = Path(__file__).resolve().parent.parent
FIXTURES = WS / "tools" / "fixtures"
DEFAULT_PLAN = FIXTURES / "moveit_plan.json"
ARM = list(ik.ARM_JOINTS["right"])
WORLD = {"table", "bottle"}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan", type=Path, default=DEFAULT_PLAN)
    ap.add_argument("--headless", action="store_true", help="one cycle, print report, exit")
    args = ap.parse_args(argv)

    plan = json.loads(args.plan.read_text())
    if list(plan["joint_names"]) != ARM:
        raise SystemExit(f"plan joint order {plan['joint_names']} != {ARM}")
    plan_grasp_height = float(
        plan["target"].get("grasp_height_above_table", mb.GRASP_HEIGHT)
    )
    if not 0.10 - 1e-9 <= plan_grasp_height <= 0.13 + 1e-9:
        raise SystemExit(
            "plan was made for an unsupported grasp height "
            f"{plan_grasp_height:.3f} m; allowed range is [0.10, 0.13]"
        )
    pts = plan["points"]
    ts = np.array([p["t"] for p in pts], float)
    qs = np.array([p["q"] for p in pts], float)
    plan_duration = float(ts[-1])

    model, data, scene, base, quat = mb.build_scene()
    pose = ik.load_pose()
    target, R = mb.grasp_pose(scene, base, height=plan_grasp_height)
    mb.reset(model, data, pose, base, quat)
    current_arm = np.array([pose[n] for n in ARM])
    q_end = qs[-1]
    start_dev = float(np.max(np.abs(qs[0] - current_arm)))
    print(f"plan: {len(pts)} points, {plan_duration:.2f} s; "
          f"start_dev vs fixture {start_dev:.4f} rad")
    if start_dev > 0.05:
        raise SystemExit("plan does not start at the fixture arm pose")

    def plan_arm_at(t):
        t = min(max(t, 0.0), plan_duration)
        i = int(np.searchsorted(ts, t, side="right") - 1)
        i = min(max(i, 0), len(ts) - 2)
        dt = ts[i + 1] - ts[i]
        u = 0.0 if dt <= 1e-9 else (t - ts[i]) / dt
        return qs[i] + (qs[i + 1] - qs[i]) * u

    q_lift, pos_l, rot_l = ik.solve(
        model, data, target + np.array([0.0, 0.0, 0.08]), R, ARM, q_end,
        side="right", max_iter=300,
    )
    if pos_l > 5e-4:
        q_lift, pos_l, rot_l = ik.multi_start(
            model, data, target + np.array([0.0, 0.0, 0.08]), R, "right",
            seeds=24, seed_pose=pose,
        )
    print(f"lift IK: pos {pos_l * 1000:.2f} mm, rot {math.degrees(rot_l):.2f} deg")

    # ---- timeline (seconds)
    T_HOLD0 = 0.5
    T_OPEN_END = 1.5
    T_PLAN_END = T_OPEN_END + plan_duration
    T_CLOSE_START = T_PLAN_END + 0.5
    T_CLOSE_END = T_CLOSE_START + 1.0
    T_LIFT_END = T_CLOSE_END + 1.4
    T_REOPEN_START = T_LIFT_END + 0.8
    T_REOPEN_END = T_REOPEN_START + 0.8
    T_CYCLE = T_REOPEN_END + 0.5
    closed = np.array(mb.CLOSED_RIGHT)
    zero = np.zeros(7)
    right_rest = vb.RIGHT_REST
    left_rest = vb.LEFT_REST

    def arm_cmd(t):
        if t < T_OPEN_END:
            return current_arm
        if t < T_PLAN_END:
            return plan_arm_at(t - T_OPEN_END)
        if t < T_CLOSE_END:
            return q_end
        if t < T_LIFT_END:
            return q_end + (q_lift - q_end) * vb.smooth(
                (t - T_CLOSE_END) / (T_LIFT_END - T_CLOSE_END)
            )
        return q_lift

    def right_hand_cmd(t):
        if t < T_HOLD0:
            return right_rest
        if t < T_OPEN_END:
            return right_rest + (zero - right_rest) * vb.smooth(
                (t - T_HOLD0) / (T_OPEN_END - T_HOLD0)
            )
        if t < T_CLOSE_START:
            return zero
        if t < T_CLOSE_END:
            return zero + (closed - zero) * vb.smooth(
                (t - T_CLOSE_START) / (T_CLOSE_END - T_CLOSE_START)
            )
        if t < T_REOPEN_START:
            return closed
        if t < T_REOPEN_END:
            return closed + (zero - closed) * vb.smooth(
                (t - T_REOPEN_START) / (T_REOPEN_END - T_REOPEN_START)
            )
        return zero

    def phase(t):
        if t < T_HOLD0:
            return "real hands, current arm pose"
        if t < T_OPEN_END:
            return "opening right hand"
        if t < T_PLAN_END:
            return f"MoveIt plan {t - T_OPEN_END:5.1f}/{plan_duration:.1f} s"
        if t < T_CLOSE_START:
            return "at grasp pose (open)"
        if t < T_CLOSE_END:
            return "closing right hand"
        if t < T_LIFT_END:
            return "lifting 8 cm"
        if t < T_REOPEN_START:
            return "holding lifted"
        if t < T_REOPEN_END:
            return "opening right hand"
        return "reset"

    vb.model, vb.data = model, data
    arm_dofs = [int(model.jnt_dofadr[model.joint(n).id]) for n in ik.ORDER[15:29]]
    bottle_adr = int(model.jnt_qposadr[model.joint("bottle_free").id])
    grasp_body = model.body("right_grasp_link").id

    def set_initial():
        mb.reset(model, data, pose, base, quat)
        vb.set_arm(current_arm)
        vb.set_hand_qpos("right", right_rest)
        vb.set_hand_qpos("left", left_rest)
        mujoco.mj_forward(model, data)
        for name in ik.ORDER:
            data.ctrl[model.actuator(name).id] = pose[name]
        vb.arm_ctrl(current_arm)
        vb.hand_ctrl("right", right_rest)
        vb.hand_ctrl("left", left_rest)

    set_initial()

    records: dict = {}
    captured: dict = {}

    def scan(t):
        for i in range(data.ncon):
            c = data.contact[i]
            a = model.body(model.geom_bodyid[c.geom1]).name
            b = model.body(model.geom_bodyid[c.geom2]).name
            if a in WORLD and b in WORLD:
                continue
            if a not in WORLD and b not in WORLD:
                continue
            obj = "table" if "table" in (a, b) else "bottle"
            other = b if a == obj else a
            if t < T_OPEN_END:
                ph = "settle+open"
            elif t < T_PLAN_END:
                ph = "plan"
            elif t < T_CLOSE_START:
                ph = "at_grasp"
            elif t < T_CLOSE_END:
                ph = "close"
            elif t < T_LIFT_END:
                ph = "lift"
            else:
                ph = "after"
            rec = records.setdefault((ph, obj), {"pairs": set(), "max_pen": 0.0})
            rec["pairs"].add(other)
            rec["max_pen"] = max(rec["max_pen"], max(0.0, -float(c.dist)))

    def state_snapshot():
        b = data.qpos[bottle_adr:bottle_adr + 3].copy()
        rq = data.qpos[bottle_adr + 3:bottle_adr + 7]
        Rq = np.zeros(9)
        mujoco.mju_quat2Mat(Rq, rq)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(Rq.reshape(3, 3)[2, 2])))))
        arm_err = float(np.max(np.abs(
            np.array([data.qpos[model.jnt_qposadr[model.joint(n).id]] for n in ARM]) - q_end
        )))
        return {
            "bottle_rise_mm": round((b[2] - base[2]) * 1000, 1),
            "bottle_tilt_deg": round(tilt, 1),
            "bottle_xy": [round(float(b[0]), 4), round(float(b[1]), 4)],
            "hand_z_vs_target_mm": round((data.xpos[grasp_body][2] - target[2]) * 1000, 1),
            "arm_err_vs_q_end_rad": round(arm_err, 3),
            "waist_err_rad": [round(float(
                data.qpos[model.jnt_qposadr[model.joint(n).id]] - pose[n]), 4)
                for n in ik.ORDER[12:15]],
        }

    def capture(t):
        if "plan_end" not in captured and t >= T_PLAN_END:
            captured["plan_end"] = state_snapshot()
        if "lift_end" not in captured and t >= T_LIFT_END:
            captured["lift_end"] = state_snapshot()

    def report():
        print("---- replay report ----")
        if records:
            for (ph, obj), rec in sorted(records.items()):
                print(f"  {ph:10s} {obj:6s} contacts: {sorted(rec['pairs'])} "
                      f"max_penetration {rec['max_pen'] * 1000:.1f} mm")
        else:
            print("  no table/bottle contacts during the cycle")
        for k, v in captured.items():
            print(f"  {k}: {v}")

    def apply(t):
        vb.arm_ctrl(arm_cmd(t))
        vb.hand_ctrl("right", right_hand_cmd(t))
        vb.hand_ctrl("left", left_rest)

    if args.headless:
        t = 0.0
        while t < T_CYCLE:
            apply(t)
            data.qfrc_applied[arm_dofs] = data.qfrc_bias[arm_dofs]
            mujoco.mj_step(model, data)
            t += model.opt.timestep
            scan(t)
            capture(t)
        report()
        return 0

    paused = [False]

    def key_callback(keycode):
        if keycode == 80:  # P
            paused[0] = not paused[0]

    viewer = mujoco.viewer.launch_passive(model, data, key_callback=key_callback)
    with viewer.lock():
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        viewer.cam.distance = 1.55
        viewer.cam.azimuth = 100
        viewer.cam.elevation = -10
        viewer.cam.lookat[:] = [0.20, -0.01, 0.0]
    print("viewer open - P: pause/resume, close the window to quit")
    t = 0.0
    next_overlay = 0.0
    try:
        while viewer.is_running():
            frame_start = time.perf_counter()
            if not paused[0]:
                for _ in range(16):
                    apply(t)
                    data.qfrc_applied[arm_dofs] = data.qfrc_bias[arm_dofs]
                    mujoco.mj_step(model, data)
                    t += model.opt.timestep
                    scan(t)
                    capture(t)
                    if t >= T_CYCLE:
                        report()
                        set_initial()
                        records.clear()
                        captured.clear()
                        t = 0.0
            now = time.perf_counter()
            if now >= next_overlay:
                bz = data.qpos[bottle_adr:bottle_adr + 3]
                hand_above = (data.xpos[grasp_body][2] - target[2]) * 1000.0
                bottle_rise = (bz[2] - base[2]) * 1000.0
                state = "PAUSED" if paused[0] else phase(t)
                viewer.set_texts([
                    (mujoco.mjtFontScale.mjFONTSCALE_100,
                     mujoco.mjtGridPos.mjGRID_TOPLEFT,
                     "G1 grasp - MoveIt trajectory replay (sim only)",
                     f"{state}   t={t:.1f}s"),
                    (mujoco.mjtFontScale.mjFONTSCALE_100,
                     mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                     f"hand {hand_above:+.0f} mm | bottle {bottle_rise:+.1f} mm",
                     "P pause | close to exit"),
                ])
                next_overlay = now + 0.1
            viewer.sync()
            dt = time.perf_counter() - frame_start
            if dt < 1.0 / 60.0:
                time.sleep(1.0 / 60.0 - dt)
    finally:
        viewer.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
