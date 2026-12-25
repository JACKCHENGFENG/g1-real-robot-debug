#!/usr/bin/env python3
"""Render / rehearse the *current* bottle scene in MuJoCo.

The scene comes from ``tools/fixtures/bottle_scene.json`` (measured 2026-12-14
20:30, bottle moved close to the robot) and the robot pose from
``tools/fixtures/current_pose.json``.  Same model as MoveIt: the URDF is run
through ``tools/urdf2mjcf.py`` with the two grasp links.

    # wide shot of the scene as the robot stands now
    python3 tools/mujoco_bottle.py --still out/scene.png --view wide

    # right arm to the side-grasp pose (IK only, no motion planning), then a
    # close + lift rehearsal with frames
    python3 tools/mujoco_bottle.py --grasp --frames out/frames

    # close-up of the hand at the grasp pose, fingers open
    python3 tools/mujoco_bottle.py --grasp --open-only --still out/open.png --view close

Caveats are the ones in ``docs/mujoco.md``: friction is a guess, self-collision
is disabled, and the arm droop is not the robot's droop.  This is a geometry /
sequence rehearsal, not a guarantee of a real grasp.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
import mujoco
import xml.etree.ElementTree as ET

import grasp_limits
import ik
import urdf2mjcf

WS = Path(__file__).resolve().parent.parent
SCENE = WS / "tools/fixtures/bottle_scene.json"
HANDS = WS / "tools/fixtures/current_hands.json"

FINGERS = ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")
CLOSED_RIGHT = (-0.026, -0.983, -1.622, 1.536, 1.712, 1.541, 1.708)
# I-55/I-65/I-66: the limits live in tools/grasp_limits.py so the planner,
# session and MuJoCo geometry cannot drift.  History:
# - With the old tilted palm (30 deg, xdir=-Z), h=0.08 had only 2.9 mm
#   hand-table clearance and h=0.09/0.095 knocked the bottle off the table in
#   early rehearsals; h=0.10 was the safe default (~24.6 mm open-hand table
#   clearance; ~12.8 mm bottle clearance).
# - The 2026-12-21 real forward run tracked ~13 mm low at the low target and
#   tripped the 10 mm guard, so raising the target to 0.115 was validated.
# - 2026-12-24 (I-66): an upright palm (approach down 0 deg) lets the fingers
#   point horizontally; open-hand table clearance at h=0.085 is ~41 mm and
#   the real robot succeeded twice with h=0.085 + 0 deg.  Heights below 0.10
#   are therefore accepted only with approach down <= 5 deg.
GRASP_HEIGHT = grasp_limits.GRASP_HEIGHT_DEFAULT_M   # m above the table plane
APPROACH_DOWN = grasp_limits.APPROACH_DOWN_DEFAULT_DEG  # degrees below horizontal
# Sign matters: the bottle centre ends up at -TARGET_DY along the grasp +y
# (pinch) axis.  +0.030 put the whole palm/fingers 42 mm INSIDE the bottle;
# -0.045 leaves the open hand 6 mm clear of the measured 66.4 mm body.  A
# planar open pose cannot fit around the 66 mm body (thumb-finger gap ~38 mm),
# but the full approach+close sequence lifts ~72-77 mm in MuJoCo.  This static
# tool starts with the hand already at the target, which is NOT a valid grasp
# check (with the corrected xdir=-Z it can eject the bottle); see I-9/I-10/I-12.
TARGET_DY = -0.045       # m along the pinch axis
LIFT = 0.08              # m


def _quat_z_to(n: np.ndarray) -> np.ndarray:
    """wxyz quaternion rotating +z onto ``n``."""
    n = np.asarray(n, float)
    n /= np.linalg.norm(n)
    axis = np.cross([0.0, 0.0, 1.0], n)
    s = np.linalg.norm(axis)
    if s < 1e-9:
        return np.array([1.0, 0.0, 0.0, 0.0]) if n[2] > 0 else np.array([0.0, 1.0, 0.0, 0.0])
    axis /= s
    angle = math.acos(max(-1.0, min(1.0, float(n[2]))))
    return np.r_[math.cos(angle / 2), axis * math.sin(angle / 2)]


def build_scene(scene_override=None, return_mjcf=False):
    scene = json.loads(SCENE.read_text()) if scene_override is None else scene_override
    n = np.asarray(scene["table"]["plane_normal"], float)
    n /= np.linalg.norm(n)
    d = float(scene["table"]["plane_offset"])
    q = _quat_z_to(n)

    conv = urdf2mjcf.UrdfToMjcf(urdf2mjcf.DEFAULT_URDF, add_grasp_links=True)
    mj = conv.build(timestep=0.001)
    world = mj.find("worldbody")

    def plane_z(x, y):
        return (d - n[0] * x - n[1] * y) / n[2]

    t = scene["table"]
    x0, x1 = t["x_min"], max(t["x_max"], 0.75)
    y0, y1 = t.get("y_min", -0.35), t.get("y_max", 0.35)
    table = ET.SubElement(world, "body", {"name": "table"})
    centre = np.array([(x0 + x1) / 2, (y0 + y1) / 2,
                       plane_z((x0 + x1) / 2, (y0 + y1) / 2)]) - n * 0.015
    ET.SubElement(table, "geom", {
        "name": "table_geom", "class": "env", "type": "box",
        "size": f"{(x1 - x0) / 2:.6f} {(y1 - y0) / 2:.6f} 0.015",
        "pos": " ".join(f"{v:.6f}" for v in centre),
        "quat": " ".join(f"{v:.8f}" for v in q), "material": "m_table"})

    b = scene["bottle"]
    base = np.array([b["axis_base_xy"][0], b["axis_base_xy"][1],
                     plane_z(*b["axis_base_xy"])])
    bottle = ET.SubElement(world, "body", {
        "name": "bottle", "pos": " ".join(f"{v:.6f}" for v in base),
        "quat": " ".join(f"{v:.8f}" for v in q)})
    ET.SubElement(bottle, "freejoint", {"name": "bottle_free"})

    r = b["body_radius_m"]
    h_body, h_sh, h_cap = b["body_top_h_m"], b["shoulder_top_h_m"], b["cap_top_h_m"]
    h_neck = h_cap - 0.0176  # cap is 17.6 mm tall
    geoms = (
        ("bottle_body", r, h_body, h_body / 2),
        ("bottle_shoulder", 0.026, h_sh - h_body, (h_body + h_sh) / 2),
        ("bottle_neck", 0.0145, h_neck - h_sh, (h_sh + h_neck) / 2),
        ("bottle_cap", 0.0150, h_cap - h_neck, (h_neck + h_cap) / 2),
    )
    for name, rad, height, zc in geoms:
        ET.SubElement(bottle, "geom", {
            "name": name, "class": "env", "type": "cylinder",
            "size": f"{rad:.5f} {height / 2:.5f}", "pos": f"0 0 {zc:.6f}",
            "material": "m_object"})

    model = mujoco.MjModel.from_xml_string(ET.tostring(mj, encoding="unicode"))
    data = mujoco.MjData(model)
    if return_mjcf:
        return model, data, scene, base, q, mj
    return model, data, scene, base, q


def load_hands():
    """Real 7-joint hand rest pose (tools/save_hand_state.py); zeros if absent.

    The hands are not in /lowstate, so current_pose.json has no finger values.
    On this robot both hands rest closed; without this file every render and
    viewer would show them fully open, unlike the real machine.
    """
    if HANDS.exists():
        try:
            saved = json.loads(HANDS.read_text())
            if len(saved.get("left", [])) == 7 and len(saved.get("right", [])) == 7:
                return saved
        except (OSError, ValueError):
            pass
    return {"left": [0.0] * 7, "right": [0.0] * 7, "saved_at": None}


def plan_start_state(plan):
    """Return ``(pose, hands)`` from a staged plan's embedded start state.

    Archived plans must replay against the scene and start state they were
    planned with, not against whatever lives in the current fixtures.  Missing
    fields fall back to the current pose/hand fixtures.
    """
    pose = ik.load_pose()
    hands = load_hands()
    start = plan.get("start_state") or {}
    names = list(start.get("joint_names") or [])
    positions = list(start.get("positions") or [])
    if not names or len(names) != len(positions):
        return pose, hands
    values = {n: float(v) for n, v in zip(names, positions)}
    for name in ik.ORDER:
        if name in values:
            pose[name] = values[name]
    for side in ("left", "right"):
        keys = [f"{side}_hand_{f}_joint" for f in FINGERS]
        if all(k in values for k in keys):
            hands[side] = [values[k] for k in keys]
    return pose, hands


def reset(model, data, pose, base, quat, hands=None):
    import mujoco

    mujoco.mj_resetData(model, data)
    ik.set_pose(model, data, pose)
    if hands is None:
        hands = load_hands()
    for side in ("left", "right"):
        for f, value in zip(FINGERS, hands[side]):
            data.qpos[model.jnt_qposadr[model.joint(f"{side}_hand_{f}_joint").id]] = value
    adr = int(model.jnt_qposadr[model.joint("bottle_free").id])
    data.qpos[adr:adr + 3] = base
    data.qpos[adr + 3:adr + 7] = quat
    mujoco.mj_forward(model, data)


def grasp_pose(scene, base, height=None, approach_down_deg=None):
    """Target for the open grasp frame: side grasp, palm clear of the bottle.

    ``height`` overrides :data:`GRASP_HEIGHT` (metres above the table plane)
    for sag-compensated plans; ``None`` keeps the default 0.10 m.
    ``approach_down_deg`` overrides :data:`APPROACH_DOWN` (the downward tilt
    of the palm's approach axis); ``None`` keeps the validated 30 degrees.
    Only the hand orientation changes; the grasp target position (bottle axis
    at grasp height, ``TARGET_DY`` along the pinch axis) stays the same.
    """
    n = np.asarray(scene["table"]["plane_normal"], float)
    n /= np.linalg.norm(n)
    table_z = (float(scene["table"]["plane_offset"]) - n[0] * scene["bottle"]["axis_base_xy"][0]
               - n[1] * scene["bottle"]["axis_base_xy"][1]) / n[2]
    grasp_height, down_deg = grasp_limits.resolve_grasp_pose(
        height, approach_down_deg
    )
    down = math.radians(down_deg)
    z_g = np.array([math.cos(down), 0.0, -math.sin(down)])
    # +x is the index/middle finger-spread axis and +y is the pinch axis.
    # For a right-hand side grasp with the palm facing forward, use x=-Z so +y
    # stays +Y (the same side as the hand at rest).  x=+Z flips +/-y and turns
    # the hand ~180 deg from rest; that was a planning mistake, not a
    # requirement.  The sign also moves the target to the right side of the
    # bottle (TARGET_DY is measured along the hand's +y), which is the natural
    # side for the right arm.  See docs/incidents.md I-12.
    R = ik.rotation_from_axes(z_g, [0.0, 0.0, -1.0])
    up = n  # bottle axis
    obj = np.array([scene["bottle"]["axis_base_xy"][0], scene["bottle"]["axis_base_xy"][1],
                    table_z]) + up * grasp_height
    target = obj + TARGET_DY * R[:, 1]
    return target, R


def render(model, data, out, view, cam=None, cam_lookat=None):
    import mujoco
    from PIL import Image

    out.parent.mkdir(parents=True, exist_ok=True)
    renderer = mujoco.Renderer(model, 600, 800)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    if view == "wide":
        # Side-on: the table is in front of the robot (+x) and would occlude
        # the legs from a front view, which looks like interpenetration.
        camera.distance, camera.azimuth, camera.elevation = 1.35, 100, -12
        camera.lookat[:] = [0.18, -0.02, 0.03]
    else:
        camera.distance, camera.azimuth, camera.elevation = 0.42, 115, -8
        camera.lookat[:] = [0.34, -0.017, 0.06]
    if cam:
        camera.distance, camera.azimuth, camera.elevation = cam
    if cam_lookat is not None:
        camera.lookat[:] = cam_lookat
    renderer.update_scene(data, camera)
    Image.fromarray(renderer.render()).save(out)
    renderer.close()
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--still", type=Path, default=None)
    ap.add_argument("--view", choices=("wide", "close"), default="wide")
    ap.add_argument("--grasp", action="store_true", help="IK the arm to the side-grasp pose")
    ap.add_argument("--open-only", action="store_true", help="stop with the fingers open")
    ap.add_argument("--frames", type=Path, default=None)
    ap.add_argument("--gif", type=Path, default=None)
    args = ap.parse_args(argv)

    import mujoco
    from PIL import Image

    model, data, scene, base, quat = build_scene()
    pose = ik.load_pose()
    reset(model, data, pose, base, quat)
    target, R = grasp_pose(scene, base)

    if args.grasp:
        q_g, pos, rot = ik.multi_start(model, data, target, R, "right", seeds=48,
                                       seed_pose=pose)
        print(f"grasp IK: pos {pos * 1000:.2f} mm, rot {math.degrees(rot):.2f} deg")
        reset(model, data, pose, base, quat)
        for name, value in zip(ik.ARM_JOINTS["right"], q_g):
            data.qpos[model.jnt_qposadr[model.joint(name).id]] = value
        for f in FINGERS:
            data.qpos[model.jnt_qposadr[model.joint(f"right_hand_{f}_joint").id]] = 0.0
        mujoco.mj_forward(model, data)
        bottle_geoms = [model.geom(n).id for n in
                        ("bottle_body", "bottle_shoulder", "bottle_neck", "bottle_cap")]
        hand_geoms = [gi for gi in range(model.ngeom)
                      if model.body(model.geom_bodyid[gi]).name.startswith("right_")]
        clearance = min(mujoco.mj_geomDistance(model, data, gi, bg, 1.0, None)
                        for gi in hand_geoms for bg in bottle_geoms)
        print(f"open hand-bottle clearance: {clearance * 1000:.2f} mm")
    if args.still:
        print("wrote", render(model, data, args.still, args.view))
    if not args.grasp or args.open_only:
        return 0

    # --- close, then lift (gravity feed-forward holds the arm, as in F5) ----
    arm = ik.ARM_JOINTS["right"]
    q_g = np.array([data.qpos[model.jnt_qposadr[model.joint(n).id]] for n in arm])
    reset(model, data, pose, base, quat)
    for name, value in zip(arm, q_g):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = value
    # the rehearsal starts with the right hand open; the left stays as measured
    for f in FINGERS:
        data.qpos[model.jnt_qposadr[model.joint(f"right_hand_{f}_joint").id]] = 0.0
    mujoco.mj_forward(model, data)

    for n in ik.ORDER:
        data.ctrl[model.actuator(n).id] = pose[n]
    for i, n in enumerate(arm):
        data.ctrl[model.actuator(n).id] = q_g[i]
    for f in FINGERS:
        data.ctrl[model.actuator(f"right_hand_{f}_joint").id] = 0.0
    for f, value in zip(FINGERS, load_hands()["left"]):
        data.ctrl[model.actuator(f"left_hand_{f}_joint").id] = value
    dofs = [int(model.jnt_dofadr[model.joint(n).id]) for n in ik.ORDER[15:29]]

    frames = []
    frames_dir = args.frames
    if frames_dir:
        frames_dir.mkdir(parents=True, exist_ok=True)

    def snap(tag):
        if frames_dir:
            p = frames_dir / f"{len(frames):04d}_{tag}.png"
            render(model, data, p, "wide", cam=(0.85, 100, -10), cam_lookat=(0.25, -0.015, 0.05))
            frames.append(Image.open(p).convert("P", palette=Image.ADAPTIVE))

    # close slowly, holding the arm with gravity feed-forward
    for step in range(1400):
        data.qfrc_applied[dofs] = data.qfrc_bias[dofs]
        t = step * 0.001
        if t > 0.3:
            cs = min(1.0, (t - 0.3) * 1.0)
            for i, f in enumerate(FINGERS):
                data.ctrl[model.actuator(f"right_hand_{f}_joint").id] = cs * CLOSED_RIGHT[i]
        mujoco.mj_step(model, data)
        if step == 400:
            snap("open")
        if step == 1200:
            snap("closed")
    # lift: IK the arm 8 cm up and interpolate in joint space
    q_lift, pos_l, rot_l = ik.multi_start(model, data, target + np.array([0.0, 0.0, LIFT]),
                                          R, "right", seeds=24, seed_pose=pose)
    print(f"lift IK: pos {pos_l * 1000:.2f} mm; bottle before lift "
          f"{np.round(data.qpos[model.jnt_qposadr[model.joint('bottle_free').id]:][:3], 4)}")
    q0 = q_g.copy()
    for step in range(1200):
        data.qfrc_applied[dofs] = data.qfrc_bias[dofs]
        u = min(1.0, step / 1200.0)
        for i, n in enumerate(arm):
            data.ctrl[model.actuator(n).id] = q0[i] + (q_lift[i] - q0[i]) * u
        mujoco.mj_step(model, data)
        if step == 1100:
            snap("lifted")
    adr = int(model.jnt_qposadr[model.joint("bottle_free").id])
    print("bottle after lift", np.round(data.qpos[adr:adr + 3], 4),
          "rise %.1f mm" % ((data.qpos[adr + 2] - base[2]) * 1000))
    if args.gif and frames:
        frames[0].save(args.gif, save_all=True, append_images=frames[1:], duration=250, loop=0)
        print("wrote", args.gif)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
