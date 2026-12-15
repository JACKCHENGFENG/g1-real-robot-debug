#!/usr/bin/env python3
"""MuJoCo rehearsal of the bench grasp, on the same model MoveIt plans on.

What this answers (and what it cannot) is documented in ``docs/mujoco.md``.
Short version: geometry, finger closing, table interference and the sequence
are trustworthy here; absolute gravity droop, friction and "will it actually
hold" are not.

Two modes::

    # kinematic clearance at the plan's final pose, fingers at several curls
    python3 tools/mujoco_grasp.py probe

    # replay the recorded MoveIt trajectory, close the hand, try to lift
    python3 tools/mujoco_grasp.py run --render /tmp/g1_mujoco/frames

    # same, but the whole thing with the hand fully open, for comparison
    python3 tools/mujoco_grasp.py run --finger-level 0.0

Scene numbers are measured, not invented -- see ``MEASURED`` below.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

WS = Path(__file__).resolve().parent.parent
# --------------------------------------------------------------------------
# Measured scene, expressed in the pelvis frame (x forward, y left, z up).
# Source: /tmp/grasp/measure.py, colour+depth from the head D435i after the
# table was pushed closer.  Values are what the camera actually saw.
# --------------------------------------------------------------------------
TABLE_TOP_Z = -0.0316
TABLE_X = (0.256, 0.449)
TABLE_Y_HALF = 0.25
TABLE_THICKNESS = 0.030

#: Blue object: bbox from the depth cloud, snapped to the table.
OBJ_X = (0.2952, 0.3456)
OBJ_Y = (-0.0478, 0.0350)
OBJ_TOP_Z = 0.0149

#: Dex3-1 closed pose, from ``g1_moveit.hand_bridge.CLOSED['right']``.
CLOSED_RIGHT = (-0.026, -0.983, -1.622, 1.536, 1.712, 1.541, 1.708)
FINGERS = ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1",
           "index_0", "index_1")

#: Body joint order used by the state bridge and by the recorded trajectory.
ORDER = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_roll_joint",
    "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
    "right_wrist_pitch_joint", "right_wrist_yaw_joint",
)
RIGHT_ARM = ORDER[22:29]


# --------------------------------------------------------------------------
# model
# --------------------------------------------------------------------------
def build_model(grasp_links: bool = True, object_lift: float = 0.0):
    """Transpile the URDF, append the measured table + object, compile."""
    import mujoco
    import xml.etree.ElementTree as ET

    import importlib.util
    spec = importlib.util.spec_from_file_location(
        "urdf2mjcf", WS / "tools/urdf2mjcf.py")
    u2m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(u2m)

    conv = u2m.UrdfToMjcf(u2m.DEFAULT_URDF, add_grasp_links=grasp_links)
    mj = conv.build(timestep=0.001)

    world = mj.find("worldbody")
    # Table: a slab whose top face is exactly where the depth camera put it.
    tz = TABLE_TOP_Z - TABLE_THICKNESS / 2
    tx = (TABLE_X[0] + TABLE_X[1]) / 2
    tw = (TABLE_X[1] - TABLE_X[0]) / 2
    table = ET.SubElement(world, "body", {
        "name": "table", "pos": f"{tx:.6f} 0 {tz:.6f}"})
    ET.SubElement(table, "geom", {
        "name": "table_geom", "class": "env", "type": "box",
        "size": f"{tw:.6f} {TABLE_Y_HALF:.6f} {TABLE_THICKNESS / 2:.6f}",
        "material": "m_table"})

    # Object: the blue box, resting on the table.
    ox = (OBJ_X[0] + OBJ_X[1]) / 2
    oy = (OBJ_Y[0] + OBJ_Y[1]) / 2
    hx = (OBJ_X[1] - OBJ_X[0]) / 2
    hy = (OBJ_Y[1] - OBJ_Y[0]) / 2
    hz = (OBJ_TOP_Z - TABLE_TOP_Z) / 2
    oz = TABLE_TOP_Z + hz + 0.0005 + object_lift  # settle, don't interpenetrate
    if object_lift > 0:
        # A slim riser under the object: the point of raising it is to give the
        # fingers somewhere to go, so the riser must be narrower than the object
        # in both horizontal directions or it becomes the thing being gripped.
        rz = (TABLE_TOP_Z + (oz - hz)) / 2
        rh = ((oz - hz) - TABLE_TOP_Z) / 2
        rb = ET.SubElement(world, "body", {
            "name": "riser", "pos": f"{ox:.6f} {oy:.6f} {rz:.6f}"})
        ET.SubElement(rb, "geom", {
            "name": "riser_geom", "class": "env", "type": "box",
            "size": f"{hx * 0.75:.6f} {hy * 0.80:.6f} {rh:.6f}",
            "material": "m_table"})
    obj = ET.SubElement(world, "body", {
        "name": "object", "pos": f"{ox:.6f} {oy:.6f} {oz:.6f}"})
    ET.SubElement(obj, "freejoint", {"name": "object_free"})
    ET.SubElement(obj, "geom", {
        "name": "object_geom", "class": "env", "type": "box",
        "size": f"{hx:.6f} {hy:.6f} {hz:.6f}", "material": "m_object",
        "mass": "0.120"})

    xml_text = ET.tostring(mj, encoding="unicode")
    return mujoco.MjModel.from_xml_string(xml_text), conv


# --------------------------------------------------------------------------
# small helpers
# --------------------------------------------------------------------------
def fresh_data(m: "MjModel"):
    import mujoco
    d = mujoco.MjData(m)
    d.qpos[:] = 0.0
    adr = int(m.jnt_qposadr[m.joint("object_free").id])
    d.qpos[adr:adr + 3] = m.body("object").pos  # free joint qpos is absolute
    d.qpos[adr + 3:adr + 7] = (1.0, 0.0, 0.0, 0.0)
    return d


def set_joints(m, d, targets: Dict[str, float]) -> None:
    """Write joint-space targets into qpos (kinematic mode only)."""
    for name, val in targets.items():
        adr = int(m.jnt_qposadr[m.joint(name).id])
        d.qpos[adr] = float(val)


def set_ctrl(m, d, targets: Dict[str, float]) -> None:
    for name, val in targets.items():
        d.ctrl[int(m.actuator(name).id)] = float(val)


def enable_gravity_ff(m, d, names: Sequence[str]) -> None:
    """Apply the model's bias torque on the arm joints -- the sim form of
    putting ``tau`` in the LowCmd instead of raising ``kp``."""
    dofs = [int(m.jnt_dofadr[m.joint(n).id]) for n in names]
    d.qfrc_applied[dofs] = d.qfrc_bias[dofs]


def scale_arm_gains(m, factor: float) -> None:
    """Diagnostic only: sharpen the arm PD to isolate the droop.

    ``factor=10`` makes the simulated arm track almost perfectly (kp=600,
    kv=15).  That is *not* a proposal for the robot -- kp=150 already made it
    oscillate.  It is the control experiment for "is the trajectory wrong, or
    is the sag what breaks it".
    """
    for name in ORDER[15:29]:
        i = int(m.actuator(name).id)
        m.actuator_gainprm[i, 0] *= factor
        m.actuator_biasprm[i, 1] *= factor
        m.actuator_biasprm[i, 2] *= factor


def load_plan(path: Path) -> Tuple[np.ndarray, np.ndarray]:
    """Recorded MoveIt trajectory: N x 7 right-arm targets, times in seconds."""
    blob = json.loads(Path(path).read_text())
    return np.asarray(blob["P"], float), np.asarray(blob["T"], float)


def load_start(path: Path) -> Dict[str, float]:
    q = json.loads(Path(path).read_text())["q"]
    return {n: float(v) for n, v in zip(ORDER, q)}


def contacts(m, d) -> List[Tuple[float, str, str, str, str]]:
    """(dist, body1, body2, geom1, geom2) for the current mjData."""
    out = []
    for i in range(d.ncon):
        c = d.contact[i]
        out.append((
            float(c.dist),
            m.body(int(m.geom_bodyid[c.geom1])).name,
            m.body(int(m.geom_bodyid[c.geom2])).name,
            m.geom(c.geom1).name or f"geom{c.geom1}",
            m.geom(c.geom2).name or f"geom{c.geom2}",
        ))
    return out


def hand_vs(rows, other: str) -> List[Tuple[float, str]]:
    hits = []
    for dist, b1, b2, g1, g2 in rows:
        if other not in (b1, b2):
            continue
        a, b = (b1, b2) if b2 == other else (b2, b1)
        if a.startswith(("left_hand", "right_hand")):
            hits.append((dist, a))
    return hits


def grasp_frame(m, d, side: str = "right") -> np.ndarray:
    return np.array(d.xpos[m.body(f"{side}_grasp_link").id])


def object_pose(m, d) -> Tuple[np.ndarray, np.ndarray]:
    a = int(m.jnt_qposadr[m.joint("object_free").id])
    return np.array(d.qpos[a:a + 3]), np.array(d.qpos[a + 3:a + 7])


def ik_grasp(m, d, pos: np.ndarray, quat: np.ndarray,
             seed: np.ndarray, side: str = "right") -> Tuple[np.ndarray, float]:
    """Solve the 7 arm joints so the grasp frame hits ``pos``/``quat``.

    Uses MuJoCo's own kinematics, so the answer is exactly the model's -- the
    same model that was verified against the URDF FK to 0.0000 mm.  Returns the
    joint vector and the residual (m, rad).
    """
    from scipy.optimize import least_squares
    import mujoco

    body = m.body(f"{side}_grasp_link").id
    names = RIGHT_ARM if side == "right" else ORDER[15:22]
    adr = [int(m.jnt_qposadr[m.joint(n).id]) for n in names]
    q0 = np.array([d.qpos[a] for a in adr], float)
    R_t = np.zeros((3, 3))
    mujoco.mju_quat2Mat(R_t.ravel(), np.asarray(quat, float))

    def resid(x):
        for a, v in zip(adr, x):
            d.qpos[a] = v
        mujoco.mj_kinematics(m, d)
        R = d.xmat[body].reshape(3, 3)
        e = R_t.T @ R
        ang = np.arccos(np.clip((np.trace(e) - 1) / 2, -1, 1))
        if ang > 1e-6:
            ax = np.array([e[2, 1] - e[1, 2], e[0, 2] - e[2, 0], e[1, 0] - e[0, 1]])
            ax = ax / (2 * np.sin(ang)) * ang
        else:
            ax = np.zeros(3)
        return np.concatenate([(np.array(d.xpos[body]) - pos), 0.5 * ax])

    lo, hi = [], []
    for n in names:
        jid = m.joint(n).id
        if m.jnt_limited[jid]:
            lo.append(m.jnt_range[jid, 0])
            hi.append(m.jnt_range[jid, 1])
        else:
            lo.append(-np.pi)
            hi.append(np.pi)
    r = least_squares(resid, q0, bounds=(lo, hi), xtol=1e-10, ftol=1e-10,
                      max_nfev=2000)
    return r.x, float(np.linalg.norm(resid(r.x)))


def build_staged(m, d, plan: np.ndarray, start: Dict[str, float], args,
                 arm: Sequence[str]) -> Tuple[np.ndarray, np.ndarray]:
    """Replace the recorded sweep-in with pre-grasp -> vertical descent.

    The recorded plan is joint-space motion from a low start pose, so the hand
    sweeps in below the table top and drags.  Here the arm first goes to a pose
    that is ``args.staged`` metres straight above the grasp pose (same frame
    orientation), then descends onto it.
    """
    import mujoco

    for name, val in start.items():
        set_joints(m, d, {name: val})
    set_joints(m, d, dict(zip(arm, plan[-1])))
    mujoco.mj_kinematics(m, d)
    body = m.body(f"{'right' if arm is RIGHT_ARM else 'left'}_grasp_link").id
    p_f = np.array(d.xpos[body])
    R_f = d.xmat[body].reshape(3, 3)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, R_f.ravel())
    if getattr(args, "grasp_yaw", 0.0):
        # Rotate the *hand* about its own approach axis.  The fingers spread
        # along one axis only; which axis of the object that lands on decides
        # whether the pads wrap it or slide off it.
        c = math.cos(math.radians(args.grasp_yaw) / 2)
        s_ = math.sin(math.radians(args.grasp_yaw) / 2)
        qz = np.array([c, 0.0, 0.0, s_])
        q_new = np.zeros(4)
        mujoco.mju_mulQuat(q_new, quat, qz)
        quat = q_new
    q_g, resg = ik_grasp(m, d, p_f + np.array([0, 0, args.object_lift]), quat,
                          np.asarray(plan[-1], float),
                          "right" if arm is RIGHT_ARM else "left")
    if args.object_lift:
        print(f"grasp pose raised {args.object_lift * 1000:.0f} mm: "
              f"IK residual {resg * 1000:.2f} mm  q_g {np.round(q_g, 3)}")
    q_pre, res = ik_grasp(m, d, p_f + np.array([0, 0, args.object_lift + args.staged]), quat,
                          np.asarray(plan[-1], float),
                          "right" if arm is RIGHT_ARM else "left")
    print(f"pre-grasp IK residual {res * 1000:.2f} mm"
          f"   q_pre {np.round(q_pre, 3)}")

    n_move = int(args.staged_move / 0.1)
    n_desc = int(args.staged_descend / 0.1)
    q0 = np.asarray(plan[0], float)
    if args.cartesian_move:
        # Joint-space interpolation between two poses 30 cm apart swings the
        # palm through everything in between -- in this scene, the table, by up
        # to 39 mm.  So drive the *grasp frame* along a straight line instead
        # and solve IK at every waypoint.
        from scipy.spatial.transform import Rotation, Slerp
        for name, val in start.items():
            set_joints(m, d, {name: val})
        set_joints(m, d, dict(zip(arm, plan[0])))
        mujoco.mj_kinematics(m, d)
        p_s = np.array(d.xpos[body]).copy()
        quat_s = np.zeros(4)
        mujoco.mju_mat2Quat(quat_s, d.xmat[body].ravel())
        sl = Slerp([0.0, 1.0], Rotation.from_quat(
            [np.r_[quat_s[1:], quat_s[0]], np.r_[quat[1:], quat[0]]]))
        rows, q_seed = [], q0
        for k in range(n_move + 1):
            t = k / max(1, n_move)
            p = p_s + (p_f + np.array([0, 0, args.object_lift + args.staged]) - p_s) * t
            p[2] += args.bump * math.sin(math.pi * t)
            r = sl(t)
            qq = np.r_[r.as_quat()[3], r.as_quat()[:3]]  # wxyz
            q_seed, res_i = ik_grasp(m, d, p, qq, q_seed,
                                     "right" if arm is RIGHT_ARM else "left")
            if res_i > 2e-3:
                print(f"  waypoint {k:3d}: IK residual {res_i * 1000:.1f} mm")
            rows.append(q_seed)
        q_pre = np.asarray(rows[-1], float)
        print(f"cartesian move: {n_move} waypoints, peak z bump "
              f"{args.bump * 1000:.0f} mm")
    else:
        rows = [q0 + (q_pre - q0) * (k / max(1, n_move)) for k in range(n_move + 1)]
    rows += [q_pre + (q_g - q_pre) * (k / max(1, n_desc))
             for k in range(1, n_desc + 1)]
    P = np.vstack(rows)
    T = np.arange(len(P)) * 0.1
    return P, T


# --------------------------------------------------------------------------
# probe: pure geometry, no dynamics
# --------------------------------------------------------------------------
def probe(args) -> int:
    import mujoco

    m, conv = build_model()
    d = fresh_data(m)
    plan, _ = load_plan(args.plan)
    start = load_start(args.state)

    final = dict(zip(RIGHT_ARM, plan[-1]))
    print("=== target: final planned pose, fingers at several curls")
    print(f"{'curl':>6} {'grasp x':>8} {'y':>8} {'z':>8}   "
          f"{'table in':>9} {'object in':>10}  worst hand geom")
    for curl in (0.0, 0.35, 0.55, 0.75, 1.0):
        for name, val in start.items():
            set_joints(m, d, {name: val})
        set_joints(m, d, final)
        for i, f in enumerate(FINGERS):
            set_joints(m, d, {f"right_hand_{f}_joint": curl * CLOSED_RIGHT[i]})
        mujoco.mj_forward(m, d)
        rows = contacts(m, d)
        table_hits = hand_vs(rows, "table")
        obj_hits = hand_vs(rows, "object")
        tpen = min([dist for dist, _ in table_hits], default=float("nan"))
        open_ = min([dist for dist, _ in obj_hits], default=float("nan"))
        worst = min(table_hits, key=lambda r: r[0])[1] if table_hits else "-"
        p = grasp_frame(m, d)
        print(f"{curl:6.2f} {p[0]:8.4f} {p[1]:8.4f} {p[2]:8.4f}   "
              f"{tpen * 1000:9.2f} {open_ * 1000:10.2f}  {worst}")
    print("\n(negative = penetration depth in mm; 'nan' = no contact)")
    print(f"object bbox  x {OBJ_X}  y {OBJ_Y}  top {OBJ_TOP_Z}  "
          f"table top {TABLE_TOP_Z}")
    return 0


# --------------------------------------------------------------------------
# dynamic replay
# --------------------------------------------------------------------------
@dataclass
class Timeline:
    t: float = 0.0
    grasp: List[Tuple[float, Tuple[float, float, float]]] = field(default_factory=list)
    obj: List[Tuple[float, Tuple[float, float, float]]] = field(default_factory=list)
    table_pen: List[Tuple[float, float, str]] = field(default_factory=list)
    obj_pen: List[Tuple[float, float, str]] = field(default_factory=list)
    force: List[Tuple[float, float]] = field(default_factory=list)


def run(args) -> int:
    import mujoco

    m, _ = build_model(object_lift=args.object_lift)
    if args.arm_gain_scale != 1.0:
        scale_arm_gains(m, args.arm_gain_scale)
    d = fresh_data(m)
    plan, times = load_plan(args.plan)
    start_pose = load_start(args.state)

    if args.staged > 0:
        plan, times = build_staged(m, d, plan, start_pose, args, RIGHT_ARM)
        print(f"=== staged approach: pre-grasp {args.staged * 1000:.0f} mm above "
              f"the grasp pose, then a straight descent")

    # ---- initial state -------------------------------------------------
    for name, val in start_pose.items():
        set_joints(m, d, {name: val})
    set_joints(m, d, dict(zip(RIGHT_ARM, plan[0])))
    curl0 = args.finger_level
    for i, f in enumerate(FINGERS):
        set_joints(m, d, {f"right_hand_{f}_joint": curl0 * CLOSED_RIGHT[i]})
    mujoco.mj_forward(m, d)

    # Every actuator starts at the measured pose.  Without this the legs,
    # waist and left arm are commanded to q=0 on the first step and the whole
    # body lurches -- the simulation equivalent of sending a zero LowCmd.
    base_ctrl = {n: float(v) for n, v in start_pose.items()}
    for i, f in enumerate(FINGERS):
        base_ctrl[f"left_hand_{f}_joint"] = curl0 * CLOSED_RIGHT[i]
    arm_target = np.array(plan[0], float)
    finger_target = [curl0 * c for c in CLOSED_RIGHT]

    # ---- optional cartesian lift ---------------------------------------
    q_lift = None
    if args.lift > 0:
        for name, val in start_pose.items():
            set_joints(m, d, {name: val})
        set_joints(m, d, dict(zip(RIGHT_ARM, plan[-1])))
        mujoco.mj_kinematics(m, d)
        body = m.body("right_grasp_link").id
        p_g = np.array(d.xpos[body])
        quat_g = np.zeros(4)
        mujoco.mju_mat2Quat(quat_g, d.xmat[body].ravel())
        q_lift, res = ik_grasp(m, d, p_g + np.array([0, 0, args.lift]), quat_g,
                               np.asarray(plan[-1], float))
        print(f"lift pose +{args.lift * 1000:.0f} mm: IK residual {res * 1000:.2f} mm")

    tl = Timeline()
    renderer = None
    if args.render:
        import os
        os.environ.setdefault("MUJOCO_GL", "glfw")
        renderer = mujoco.Renderer(m, args.height, args.width)
        args.render.mkdir(parents=True, exist_ok=True)

    dt = m.opt.timestep
    reach_steps = int(round((args.reach_time or times[-1]) / dt))
    close_steps = int(round(args.close_time / dt))
    hold_steps = int(round(0.6 / dt))
    lift_steps = int(round(1.2 / dt))
    lead_steps = int(round(0.8 / dt))
    servo_iter_steps = int(round(0.6 / dt))
    servo_steps = args.servo * servo_iter_steps
    tail_steps = int(round(0.6 / dt))
    b0 = lead_steps
    b1 = b0 + reach_steps
    b1s = b1 + servo_steps
    b2 = b1s + close_steps
    b3 = b2 + hold_steps
    b4 = b3 + lift_steps
    total = b4 + tail_steps

    marks: Dict[str, Tuple] = {}
    gripped_at: Optional[float] = None
    finger_hold = list(finger_target)
    still = 0.0
    lift_from = None
    lift_q = None

    def record(tag: str, t: float) -> None:
        marks[tag] = (t, np.array(object_pose(m, d)[0]),
                      np.array(grasp_frame(m, d)))

    def snap(tag: str, step: int) -> None:
        if renderer is None:
            return
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.distance = 0.62
        cam.azimuth = 150
        cam.elevation = -14
        cam.lookat[:] = [0.29, -0.02, 0.0]
        renderer.update_scene(d, cam)
        from PIL import Image
        Image.fromarray(renderer.render()).save(args.render / f"{step:06d}_{tag}.png")

    # The pose the hand is supposed to reach; the servo phase drives to it.
    # (The IK calls above leave ``d`` holding a solution, so the *initial*
    # state has to be written back after this.)
    for name, val in start_pose.items():
        set_joints(m, d, {name: val})
    set_joints(m, d, dict(zip(RIGHT_ARM, plan[-1])))
    mujoco.mj_kinematics(m, d)
    body = m.body("right_grasp_link").id
    target_pose = (np.array(d.xpos[body]).copy(),
                   d.xmat[body].reshape(3, 3).copy())

    for name, val in start_pose.items():
        set_joints(m, d, {name: val})
    set_joints(m, d, dict(zip(RIGHT_ARM, plan[0])))
    for i, f in enumerate(FINGERS):
        set_joints(m, d, {f"right_hand_{f}_joint": curl0 * CLOSED_RIGHT[i]})
    mujoco.mj_forward(m, d)

    record("start", 0.0)
    for step in range(total):
        t = step * dt
        if step < b0:
            phase = "settle"
        elif step < b1:
            phase = "reach"
        elif step < b1s:
            phase = "servo"
        elif step < b2:
            phase = "close"
        elif step < b3:
            phase = "hold"
        elif step < b4:
            phase = "lift"
        else:
            phase = "settle2"

        if phase == "reach":
            u = (step - b0) * dt / times[-1]
            arm_target = np.array([np.interp(u, times / times[-1], plan[:, j])
                                   for j in range(7)])

        if phase == "servo" and (step - b1) % servo_iter_steps == 0:
            arm_target = servo_correct(m, d, target_pose, arm_target)
            print(f"  servo {(step - b1) // servo_iter_steps + 1}/{args.servo}: "
                  f"mark to {np.round(grasp_frame(m, d), 4)}, "
                  f"target {np.round(target_pose[0], 4)}")

        # ---- fingers: mirror the real grip service ---------------------
        if phase == "close":
            moved = False
            for i in range(7):
                cmd = finger_hold[i] + math.copysign(
                    args.close_velocity * dt, CLOSED_RIGHT[i] - finger_hold[i])
                if (CLOSED_RIGHT[i] - finger_hold[i]) * (CLOSED_RIGHT[i] - cmd) > 0:
                    cmd = CLOSED_RIGHT[i]
                if abs(cmd - finger_hold[i]) > 1e-12:
                    moved = True
                finger_hold[i] = cmd
            # stall detection, same thresholds as g1_moveit.hand_bridge
            meas = [d.qpos[int(m.jnt_qposadr[m.joint(f"right_hand_{f}_joint").id])]
                    for f in FINGERS]
            vel = [d.qvel[int(m.jnt_dofadr[m.joint(f"right_hand_{f}_joint").id])]
                   for f in FINGERS]
            local_stalled = mg_stalled(meas, finger_hold, vel,
                                       args.stall_error, args.stall_velocity)
            still = still + dt if local_stalled else 0.0
            if still >= args.stall_time and gripped_at is None:
                gripped_at = t
                record("grip", t)
            if still >= args.stall_time:
                finger_hold = list(finger_hold)  # freeze where the fingers are
                frozen = True
            else:
                frozen = False
        elif phase in ("hold", "settle2"):
            frozen = True
        else:
            frozen = False

        cmd = dict(base_ctrl)
        cmd.update(dict(zip(RIGHT_ARM, arm_target.tolist())))
        if phase == "lift":
            if lift_q is None:
                lift_from = np.array(arm_target, float)
                if q_lift is not None:
                    lift_q = q_lift
                else:
                    lift_q = lift_from + np.array([-0.20, 0, 0, 0.15, 0, 0, 0])
            f = min(1.0, (step - b3) / max(1, lift_steps))
            cmd.update(dict(zip(RIGHT_ARM,
                                (lift_from + (lift_q - lift_from) * f).tolist())))
        elif phase == "settle2" and lift_q is not None:
            cmd.update(dict(zip(RIGHT_ARM, np.asarray(lift_q).tolist())))
        for i, f_ in enumerate(FINGERS):
            cmd[f"right_hand_{f_}_joint"] = float(finger_hold[i])
        set_ctrl(m, d, cmd)
        if args.ff_gravity:
            enable_gravity_ff(m, d, ORDER[15:29])
        mujoco.mj_step(m, d)

        if step == b0:
            record("pregrasp", t)
        if step == b1 - 1:
            record("at_grasp", t)
        if step == b2 - 1:
            record("closed", t)
        if step == b3 - 1:
            record("hold", t)
        if step == b4 - 1:
            record("lifted", t)
        if step == total - 1:
            record("end", t)

        if renderer is not None and step in (b0, b1 - 1, b2 - 1, b4 - 1, total - 1):
            snap(phase, step)

        if step % 10 == 0:
            tl.obj.append((t, tuple(object_pose(m, d)[0])))
            tl.grasp.append((t, tuple(grasp_frame(m, d))))
            rows = contacts(m, d)
            th = hand_vs(rows, "table")
            oh = hand_vs(rows, "object")
            if th:
                dist, who = min(th)
                tl.table_pen.append((t, dist, who))
            if oh:
                tl.obj_pen.append((t, *min(oh)))
            f_tot = 0.0
            for i in range(d.ncon):
                c = d.contact[i]
                b1_ = m.body(int(m.geom_bodyid[c.geom1])).name
                b2_ = m.body(int(m.geom_bodyid[c.geom2])).name
                if "object" not in (b1_, b2_):
                    continue
                if not (b1_.startswith("right_hand") or b2_.startswith("right_hand")):
                    continue
                res = np.zeros(6)
                mujoco.mj_contactForce(m, d, i, res)
                f_tot += abs(res[0])
            tl.force.append((t, f_tot))

    # ---- report --------------------------------------------------------
    print(f"=== run: fingers {args.finger_level:.2f} -> closed, "
          f"{total * dt:.1f} s simulated")
    print(f"{'mark':10s} {'t':>6s}  {'grasp x':>8s} {'y':>8s} {'z':>8s}   "
          f"{'object x':>8s} {'y':>8s} {'z':>8s}")
    for tag in ("start", "pregrasp", "at_grasp", "grip", "closed", "hold",
                "lifted", "end"):
        if tag not in marks:
            continue
        t, o, g = marks[tag]
        print(f"{tag:10s} {t:6.2f}  {g[0]:8.4f} {g[1]:8.4f} {g[2]:8.4f}   "
              f"{o[0]:8.4f} {o[1]:8.4f} {o[2]:8.4f}")
    obj0 = marks["start"][1]
    obj_end = marks["end"][1]
    print(f"object rise {(obj_end[2] - obj0[2]) * 1000:+7.1f} mm, "
          f"xy drift {np.linalg.norm(obj_end[:2] - obj0[:2]) * 1000:.1f} mm")
    print(f"grip detected at {'%.2f s' % gripped_at if gripped_at else 'never'}")
    errs = [abs(d.qpos[int(m.jnt_qposadr[m.joint(n).id])] - plan[-1][i])
            for i, n in enumerate(RIGHT_ARM)]
    print(f"arm tracking at the grasp pose: max |err| {max(errs):.3f} rad "
          f"(shoulder_pitch {errs[0]:+.3f})")
    if tl.table_pen:
        dmin = min(tl.table_pen, key=lambda r: r[1])
        print(f"hand vs table: worst {dmin[1] * 1000:+.2f} mm at t={dmin[0]:.2f}s "
              f"({dmin[2]}), {len(tl.table_pen) * 10} ms in contact")
    else:
        print("hand vs table: never in contact")
    if tl.obj_pen:
        print(f"hand vs object: closest {min(r[1] for r in tl.obj_pen) * 1000:+.2f} mm")
    if tl.force:
        print(f"peak hand->object normal force {max(r[1] for r in tl.force):.1f} N")

    out = {
        "marks": {k: [v[0], v[1].tolist(), v[2].tolist()] for k, v in marks.items()},
        "object_rise_mm": float((obj_end[2] - obj0[2]) * 1000),
        "object_drift_mm": float(np.linalg.norm(obj_end[:2] - obj0[:2]) * 1000),
        "gripped_at": gripped_at,
        "arm_error_rad": float(max(errs)),
        "worst_table_mm": float(min((r[1] for r in tl.table_pen), default=0.0) * 1000),
        "peak_force_N": float(max((r[1] for r in tl.force), default=0.0)),
        "series": {"t": [r[0] for r in tl.obj],
                   "obj_z": [r[1][2] for r in tl.obj],
                   "force": [list(r) for r in tl.force]},
    }
    if args.json:
        Path(args.json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.json).write_text(json.dumps(out, indent=1))
        print(f"wrote {args.json}")
    return 0


def servo_correct(m, d, target, q_cmd: np.ndarray,
                  damping: float = 1e-3) -> np.ndarray:
    """One visual-servoing step: move the command by the measured error.

    This is what the D435i is for.  The camera knows where the hand actually
    is; the difference between that and the object is a Cartesian error, which
    is mapped back through the arm Jacobian and added to the *command*.  Open
    loop cannot do this: the droop is not knowable from the command.
    """
    import mujoco

    body = m.body("right_grasp_link").id
    p_t, R_t = target
    p = np.array(d.xpos[body])
    R = d.xmat[body].reshape(3, 3)
    e = np.zeros(6)
    e[:3] = p_t - p
    E = R_t @ R.T
    ang = math.acos(max(-1.0, min(1.0, (np.trace(E) - 1) / 2)))
    if ang > 1e-9:
        ax = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
        e[3:] = ax / (2 * math.sin(ang)) * ang
    jacp = np.zeros((3, m.nv))
    jacr = np.zeros((3, m.nv))
    mujoco.mj_jac(m, d, jacp, jacr, p, body)
    dofs = [int(m.jnt_dofadr[m.joint(n).id]) for n in RIGHT_ARM]
    J = np.vstack([jacp[:, dofs], jacr[:, dofs]])
    dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), e)
    return np.asarray(q_cmd, float) + dq


def mg_stalled(measured, commanded, velocities, stall_error, stall_velocity) -> bool:
    """Same rule as ``g1_moveit.hand_bridge.stalled``."""
    err = max(abs(float(a) - float(b)) for a, b in zip(measured, commanded))
    speed = max(abs(float(v)) for v in velocities) if velocities else 0.0
    return err > stall_error and speed < stall_velocity


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("probe", help="kinematic clearance at the final pose")
    r = sub.add_parser("run", help="dynamic replay of the recorded trajectory")
    for sp in (p, r):
        # Fixtures live in the repo: /tmp is wiped, and a recorded failure that
        # cannot be replayed is just a rumour.
        sp.add_argument("--plan", type=Path,
                        default=WS / "tools/fixtures/failed_grasp_plan.json")
        sp.add_argument("--state", type=Path,
                        default=WS / "tools/fixtures/g1_start_pose.json")
    r.add_argument("--finger-level", type=float, default=0.55,
                   help="0 = fully open, 1 = fully closed (default 0.55)")
    r.add_argument("--close-time", type=float, default=4.0)
    r.add_argument("--close-velocity", type=float, default=1.0,
                   help="rad/s ramp, same as hand_bridge max_velocity")
    r.add_argument("--stall-error", type=float, default=0.20)
    r.add_argument("--stall-velocity", type=float, default=0.15)
    r.add_argument("--stall-time", type=float, default=0.25)
    r.add_argument("--servo", type=int, default=0, metavar="N",
                   help="closed-loop corrections before closing (e.g. 4)")
    r.add_argument("--grasp-yaw", type=float, default=0.0, metavar="DEG",
                   help="rotate the hand about its approach axis (try -90)")
    r.add_argument("--lift", type=float, default=0.08,
                   help="cartesian lift height after gripping, metres")
    r.add_argument("--reach-time", type=float, default=None,
                   help="override the recorded trajectory duration")
    r.add_argument("--ff-gravity", action="store_true",
                   help="add the model bias torque on the arm joints, i.e. "
                        "send tau in the LowCmd instead of raising kp")
    r.add_argument("--arm-gain-scale", type=float, default=1.0,
                   help="diagnostic: x10 makes the arm track perfectly")
    r.add_argument("--staged", type=float, default=0.0, metavar="METRES",
                   help="instead of the recorded sweep-in: pre-grasp this far "
                        "above the grasp pose, then descend (e.g. 0.10)")
    r.add_argument("--object-lift", type=float, default=0.0, metavar="METRES",
                   help="put the object on a riser this tall and re-IK the "
                        "grasp pose above it (e.g. 0.10)")
    r.add_argument("--staged-move", type=float, default=4.0)
    r.add_argument("--cartesian-move", action="store_true", default=True)
    r.add_argument("--joint-move", dest="cartesian_move", action="store_false",
                   help="old behaviour: interpolate joint angles (plows in)")
    r.add_argument("--bump", type=float, default=0.0,
                   help="extra z on the move leg, metres (e.g. 0.08)")
    r.add_argument("--staged-descend", type=float, default=2.5)
    r.add_argument("--render", type=Path, default=None)
    r.add_argument("--width", type=int, default=800)
    r.add_argument("--height", type=int, default=600)
    r.add_argument("--json", type=Path, default=None)

    args = ap.parse_args(argv)
    return probe(args) if args.cmd == "probe" else run(args)


if __name__ == "__main__":
    raise SystemExit(main())
