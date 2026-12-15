#!/usr/bin/env python3
"""Interactive MuJoCo view of the measured bottle scene and the grasp attempt.

Runs entirely on this workstation (MuJoCo only, no robot connection, no
``/arm_sdk``).  The waist stays at the saved pose; only the 7 right-arm joints
move.

The loop is: safe height (20 cm above the measured grasp target) with the hands
at the real robot's measured rest pose -> open the right hand -> vertical
descent -> close -> lift 8 cm -> open -> retreat -> repeat.  It starts 20 cm up,
not 10 cm, because the real closed right hand already touches the bottle at
10 cm (-0.7 mm clearance) and opening it there knocks the bottle over; at 20 cm
the closed hand clears by 66 mm.

In this full sequence MuJoCo lifts the bottle ~72-77 mm (contacts at thumb_2,
index_1 and middle_1); the static "hand already at the target" test in
``mujoco_bottle.py --grasp`` is not a valid grasp check (with xdir=-Z it can
eject the bottle).  That is a simulation finding: friction (mu=0.7) is a guess,
self-collision is disabled, the arm droops under load, and at h=0.08 the right
index fingertip touches the table.  Not a validated real-robot recipe.

    MUJOCO_GL=glfw python3 tools/mujoco_view_bottle.py

Press P to pause/resume; close the window to quit.  ``--no-approach`` starts at
the grasp pose with the right hand open and only shows close/lift.  The hand
rest pose comes from ``tools/fixtures/current_hands.json``
(tools/save_hand_state.py, read live from the robot's /dex3/{left,right}/state),
so the fingers no longer start all-zero while the real hands rest closed.
"""

from __future__ import annotations

import argparse
import math
import time

import numpy as np
import mujoco
import mujoco.viewer

import ik
import mujoco_bottle as mb

# The real hands rest closed.  At just 10 cm above the grasp target the closed
# right hand already touches the bottle (-0.7 mm clearance), and opening it
# there knocks the bottle over.  Start 20 cm above: the closed hand clears by
# 66 mm, so it is safe to open before the vertical descent.
START_OFFSET = 0.20        # m above the grasp target
LIFT = 0.08                # m
N_PATH = 20                # Cartesian descent waypoints

# The hands are not in /lowstate; use the live robot snapshot saved by
# tools/save_hand_state.py.  On this robot both hands rest closed.
HANDS = mb.load_hands()
RIGHT_REST = np.array(HANDS["right"])
LEFT_REST = np.array(HANDS["left"])
RIGHT_START = RIGHT_REST
START_LABEL = "safe height (20 cm above), real hand pose"


# ------------------------------------------------------------------ helpers
def set_arm(q):
    for name, value in zip(ik.ARM_JOINTS["right"], q):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = value


def set_hand_qpos(side, values):
    for f, value in zip(mb.FINGERS, values):
        data.qpos[model.jnt_qposadr[model.joint(f"{side}_hand_{f}_joint").id]] = value


def arm_ctrl(q):
    for name, value in zip(ik.ARM_JOINTS["right"], q):
        data.ctrl[model.actuator(name).id] = value


def hand_ctrl(side, values):
    for f, value in zip(mb.FINGERS, values):
        data.ctrl[model.actuator(f"{side}_hand_{f}_joint").id] = value


def smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3.0 - 2.0 * u)


def interp(q0, q1, u):
    return q0 + (q1 - q0) * u


def arm_at(q_pre, q_g, q_lift, path, t):
    if t < T_OPEN_END:
        return q_pre
    if t < T_DESC_END:
        u = smooth((t - T_OPEN_END) / (T_DESC_END - T_OPEN_END))
        f = u * (len(path) - 1)
        i = min(int(f), len(path) - 2)
        return path[i] + (path[i + 1] - path[i]) * (f - i)
    if t < T_LIFT_START:
        return q_g
    if t < T_LIFT_END:
        return interp(q_g, q_lift, smooth((t - T_LIFT_START) / (T_LIFT_END - T_LIFT_START)))
    if t < T_RETRACT_START:
        return q_lift
    if t < T_RETRACT_END:
        return interp(q_lift, q_pre, smooth((t - T_RETRACT_START) / (T_RETRACT_END - T_RETRACT_START)))
    return q_pre


def fingers_at(t):
    """Right-hand command.  Starts from the measured real rest pose."""
    closed = np.array(mb.CLOSED_RIGHT)
    if t < T_HOLD:
        return RIGHT_START
    if t < T_OPEN_END:                    # open the real rest pose to 0
        return interp(RIGHT_START, np.zeros(7),
                      smooth((t - T_HOLD) / (T_OPEN_END - T_HOLD)))
    if t < T_CLOSE:
        return np.zeros(7)
    if t < T_LIFT_START:
        return closed * smooth((t - T_CLOSE) / (T_LIFT_START - T_CLOSE))
    if t < T_OPEN_START:
        return closed
    if t < T_RETRACT_START:
        return closed * (1.0 - smooth((t - T_OPEN_START) / (T_RETRACT_START - T_OPEN_START)))
    return np.zeros(7)


def phase_at(t):
    if t < T_HOLD:
        return START_LABEL
    if t < T_OPEN_END:
        return "opening right hand"
    if t < T_DESC_END:
        return "descending to grasp target"
    if t < T_CLOSE:
        return "at grasp target, open"
    if t < T_LIFT_START:
        return "closing fingers"
    if t < T_LIFT_END:
        return "lifting 8 cm"
    if t < T_OPEN_START:
        return "holding lifted"
    if t < T_RETRACT_START:
        return "opening fingers"
    if t < T_RETRACT_END:
        return "retreating to pre-grasp"
    return "reset"


# Timeline (seconds of simulated time)
T_HOLD = 0.5
T_OPEN_END = 1.4
T_DESC_END = 2.9
T_CLOSE = 3.5
T_LIFT_START = 4.5
T_LIFT_END = 5.9
T_OPEN_START = 6.4
T_RETRACT_START = 7.2
T_RETRACT_END = 8.4
T_CYCLE = 8.8

STEPS_PER_FRAME = 16       # 16 ms at 60 Hz -> real time


def main(argv=None) -> int:
    global model, data, T_DESC_END, RIGHT_START, START_LABEL
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-approach", action="store_true",
                    help="start at the grasp pose with the right hand open; only close/lift")
    args = ap.parse_args(argv)
    if args.no_approach:
        T_DESC_END = T_OPEN_END  # collapse the descent window
        RIGHT_START = np.zeros(7)  # the real closed hand cannot sit at the target
        START_LABEL = "at grasp target, open"

    model, data, scene, base, quat = mb.build_scene()
    pose = ik.load_pose()
    mb.reset(model, data, pose, base, quat)
    target, R = mb.grasp_pose(scene, base)
    bottle_adr = int(model.jnt_qposadr[model.joint("bottle_free").id])
    grasp_body = model.body("right_grasp_link").id

    q_g, pos, rot = ik.multi_start(model, data, target, R, "right", seeds=48,
                                   seed_pose=pose)
    print(f"grasp IK:      pos {pos * 1000:.2f} mm, rot {math.degrees(rot):.2f} deg")
    q_lift, pos, rot = ik.multi_start(model, data, target + np.array([0.0, 0.0, LIFT]),
                                      R, "right", seeds=24, seed_pose=pose)
    print(f"lift IK:       pos {pos * 1000:.2f} mm, rot {math.degrees(rot):.2f} deg")

    q_pre = q_g
    path = [q_g]
    if not args.no_approach:
        pre = target + np.array([0.0, 0.0, START_OFFSET])
        q_pre, pos, rot = ik.solve(model, data, pre, R, ik.ARM_JOINTS["right"], q_g,
                                   side="right", max_iter=300)
        if pos > 5e-4:
            q_pre, pos, rot = ik.multi_start(model, data, pre, R, "right", seeds=48,
                                             seed_pose=pose)
        print(f"safe-height IK: pos {pos * 1000:.2f} mm, rot {math.degrees(rot):.2f} deg")
        prev = q_pre
        path = [q_pre]
        for i in range(1, N_PATH + 1):
            p = pre + (target - pre) * i / N_PATH
            q, pe, re = ik.solve(model, data, p, R, ik.ARM_JOINTS["right"], prev,
                                 side="right", max_iter=120)
            if pe > 2e-3:
                raise SystemExit(f"descent IK failed at waypoint {i}: {pe * 1000:.1f} mm")
            path.append(q)
            prev = q
        print(f"descent path:  {N_PATH} points, max joint step "
              f"{max(np.abs(path[i + 1] - path[i]).max() for i in range(N_PATH)):.3f} rad")
    else:
        # no descent: collapse the descent window
        pass

    # ---- initial state: safe height, REAL hand pose, arm held by feed-forward
    mb.reset(model, data, pose, base, quat)
    set_arm(q_pre)
    set_hand_qpos("right", RIGHT_START)
    set_hand_qpos("left", LEFT_REST)
    mujoco.mj_forward(model, data)
    for name in ik.ORDER:
        data.ctrl[model.actuator(name).id] = pose[name]
    arm_ctrl(q_pre)
    hand_ctrl("right", RIGHT_START)
    hand_ctrl("left", LEFT_REST)
    arm_dofs = [int(model.jnt_dofadr[model.joint(name).id]) for name in ik.ORDER[15:29]]

    def reset_cycle():
        mb.reset(model, data, pose, base, quat)
        set_arm(q_pre)
        set_hand_qpos("right", RIGHT_START)
        set_hand_qpos("left", LEFT_REST)
        mujoco.mj_forward(model, data)
        for name in ik.ORDER:
            data.ctrl[model.actuator(name).id] = pose[name]
        arm_ctrl(q_pre)
        hand_ctrl("right", RIGHT_START)
        hand_ctrl("left", LEFT_REST)

    def apply(t):
        arm_ctrl(arm_at(q_pre, q_g, q_lift, path, t))
        hand_ctrl("right", fingers_at(t))
        hand_ctrl("left", LEFT_REST)

    paused = [False]

    def key_callback(keycode):
        if keycode == 80:  # P
            paused[0] = not paused[0]

    viewer = mujoco.viewer.launch_passive(model, data, key_callback=key_callback)
    with viewer.lock():
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        viewer.cam.distance = 0.85
        viewer.cam.azimuth = 100
        viewer.cam.elevation = -10
        viewer.cam.lookat[:] = [0.25, -0.015, 0.05]

    print("viewer open - P: pause/resume, close the window to quit")
    t = 0.0
    next_overlay = 0.0
    try:
        while viewer.is_running():
            frame_start = time.perf_counter()
            if not paused[0]:
                for _ in range(STEPS_PER_FRAME):
                    apply(t)
                    data.qfrc_applied[arm_dofs] = data.qfrc_bias[arm_dofs]
                    mujoco.mj_step(model, data)
                    t += model.opt.timestep
                    if t >= T_CYCLE:
                        reset_cycle()
                        t = 0.0
            now = time.perf_counter()
            if now >= next_overlay:
                state = "PAUSED" if paused[0] else phase_at(t)
                hand_above = (data.xpos[grasp_body][2] - target[2]) * 1000.0
                bp = data.qpos[bottle_adr:bottle_adr + 3]
                bottle_rise = (bp[2] - base[2]) * 1000.0
                viewer.set_texts([
                    (mujoco.mjtFontScale.mjFONTSCALE_100,
                     mujoco.mjtGridPos.mjGRID_TOPLEFT,
                     "G1 bottle grasp (sim only)",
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
