#!/usr/bin/env python3
"""Fast arm IK on the same model the planner and the simulator use.

Why this exists: ``tools/mujoco_grasp.py`` used ``scipy.optimize.least_squares``
for IK.  One 7-DoF solve costs 5-20 ms, so a 200-seed multi-start search takes
minutes -- this session spent several minutes in exactly that loop while only
needing the answer to "can the right arm reach this pose?"  A damped
least-squares (Jacobian) iteration converges in ~10 steps and does 200 seeds in
well under a second.

The model is built from ``g1_29dof_with_hand_rev_1_0.urdf`` with the same
``g1_moveit.model.add_grasp_links`` frames, so a result here means the same
thing as a MoveIt goal on ``right_grasp_link``.

    # can the arm reach the bottle's mid-body, palm forward, fingers vertical?
    python3 tools/ik.py --pos 0.459 -0.031 0.06 --zdir 1 0 0 --xdir 0 0 1

    # show the joint values and how far the pose is from the target
    python3 tools/ik.py ... --print-q

    # more starts, in case the current pose is a bad seed
    python3 tools/ik.py ... --seeds 64
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

WS = Path(__file__).resolve().parent.parent

#: Same 29-joint order as the state bridge / recorded trajectories.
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
ARM_JOINTS = {"right": ORDER[22:29], "left": ORDER[15:22]}
DEFAULT_STATE = WS / "tools/fixtures/current_pose.json"


def _load_u2m():
    spec = importlib.util.spec_from_file_location("u2m", WS / "tools/urdf2mjcf.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build_model(grasp_links: bool = True):
    """``(MjModel, MjData)`` for the G1, same translation as the simulator."""
    import mujoco
    import xml.etree.ElementTree as ET

    u2m = _load_u2m()
    conv = u2m.UrdfToMjcf(u2m.DEFAULT_URDF, add_grasp_links=grasp_links)
    tree = conv.build(timestep=0.001)
    model = mujoco.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))
    return model, mujoco.MjData(model)


def load_pose(path: Path = DEFAULT_STATE) -> Dict[str, float]:
    blob = json.loads(Path(path).read_text())
    return {n: float(v) for n, v in zip(ORDER, blob["q"])}


def set_pose(m, d, pose: Dict[str, float]) -> None:
    for name, value in pose.items():
        jid = m.joint(name).id
        d.qpos[m.jnt_qposadr[jid]] = float(value)


def pose_from_q(q: Sequence[float]) -> Dict[str, float]:
    return {n: float(v) for n, v in zip(ORDER, q)}


def rotation_from_axes(zdir: Sequence[float], xdir: Sequence[float]) -> np.ndarray:
    """Grasp frame with +z along ``zdir`` (approach) and +x near ``xdir``.

    +x is the axis the two non-thumb fingers are spread along, +z comes out of
    the palm.  For a top-down grasp zdir=(0,0,-1); for a side grasp
    zdir=(1,0,0) puts the fingers above/below.

    The sign of ``xdir`` is NOT cosmetic: flipping it flips +y (the pinch
    axis), which turns the hand ~180 deg from its rest orientation.  For the
    right-hand forward side grasp use xdir=(0,0,-1) (keep +y near the rest
    +Y); xdir=(0,0,1) was the 180-deg mistake, see docs/incidents.md I-12.
    """
    z = np.asarray(zdir, float)
    z /= np.linalg.norm(z)
    x = np.asarray(xdir, float)
    x -= z * (x @ z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def _axis_angle(R: np.ndarray) -> np.ndarray:
    """Rotation vector for R (world frame), numerically safe near identity."""
    ang = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))
    if ang < 1e-9:
        return np.zeros(3)
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return axis / (2.0 * math.sin(ang)) * ang


def solve(m, d, position: Sequence[float], rotation: np.ndarray,
          joints: Sequence[str], seed: np.ndarray, side: str = "right",
          max_iter: int = 60, damping: float = 1e-3,
          pos_tol: float = 1e-4, rot_tol: float = 1e-3) -> Tuple[np.ndarray, float, float]:
    """Damped-least-squares IK from one seed.  Returns (q, pos_err_m, rot_err_rad)."""
    import mujoco

    adr = np.array([m.jnt_qposadr[m.joint(n).id] for n in joints])
    lo = m.jnt_range[[m.joint(n).id for n in joints], 0]
    hi = m.jnt_range[[m.joint(n).id for n in joints], 1]
    dofs = np.array([m.jnt_dofadr[m.joint(n).id] for n in joints])
    body = m.body(f"{side}_grasp_link").id
    p = np.asarray(position, float)
    q = np.clip(np.asarray(seed, float), lo, hi)
    jacp = np.zeros((3, m.nv))
    jacr = np.zeros((3, m.nv))

    for _ in range(max_iter):
        d.qpos[adr] = q
        # mj_jac's translational part needs the composite body data (xipos),
        # which mj_kinematics alone does not refresh.  mj_comPos is what
        # mj_forward would do after kinematics, without running collision.
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        cur = np.array(d.xpos[body])
        R = d.xmat[body].reshape(3, 3)
        e = np.r_[p - cur, _axis_angle(rotation @ R.T)]
        if np.linalg.norm(e[:3]) < pos_tol and np.linalg.norm(e[3:]) < rot_tol:
            break
        mujoco.mj_jac(m, d, jacp, jacr, cur, body)
        J = np.vstack([jacp[:, dofs], jacr[:, dofs]])
        dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), e)
        step = np.linalg.norm(dq)
        if step > 0.3:  # don't jump across a singularity in one iteration
            dq *= 0.3 / step
        q = np.clip(q + dq, lo, hi)
    return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]))


def multi_start(m, d, position, rotation, side: str = "right",
                seeds: int = 24, seed_pose: Optional[Dict[str, float]] = None,
                rng_seed: int = 0, **ik_kwargs) -> Tuple[np.ndarray, float, float]:
    """Try the current pose first, then random ones; best (pos + 0.05*rot) wins."""
    joints = ARM_JOINTS[side]
    pose = dict(load_pose() if seed_pose is None else seed_pose)
    set_pose(m, d, pose)
    rng = np.random.default_rng(rng_seed)
    lo = m.jnt_range[[m.joint(n).id for n in joints], 0]
    hi = m.jnt_range[[m.joint(n).id for n in joints], 1]
    initial = np.array([pose[n] for n in joints])
    best = None
    for i in range(1 + seeds):
        start = initial if i == 0 else rng.uniform(lo, hi)
        q, pos, rot = solve(m, d, position, rotation, joints, start, side=side, **ik_kwargs)
        score = pos + 0.05 * rot
        if best is None or score < best[1] + 0.05 * best[2]:
            best = (q.copy(), pos, rot)
    return best


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pos", nargs=3, type=float, required=True, metavar=("X", "Y", "Z"))
    group = ap.add_mutually_exclusive_group(required=True)
    group.add_argument("--quat", nargs=4, type=float, metavar=("W", "X", "Y", "Z"))
    group.add_argument("--rpy", nargs=3, type=float, metavar=("R", "P", "Y"))
    group.add_argument("--zdir", nargs=3, type=float,
                       help="approach axis (+z of the grasp frame)")
    ap.add_argument("--xdir", nargs=3, type=float,
                    help="finger-spread axis (+x of the grasp frame); default any")
    ap.add_argument("--side", choices=("right", "left"), default="right")
    ap.add_argument("--seeds", type=int, default=24)
    ap.add_argument("--state", type=Path, default=DEFAULT_STATE)
    ap.add_argument("--print-q", action="store_true")
    args = ap.parse_args(argv)

    if args.quat is not None:
        w, x, y, z = args.quat
        R = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
    elif args.rpy is not None:
        r, p_, y = args.rpy
        cr, sr, cp, sp_, cy, sy = math.cos(r), math.sin(r), math.cos(p_), math.sin(p_), math.cos(y), math.sin(y)
        R = np.array([
            [cy * cp, cy * sp_ * sr - sy * cr, cy * sp_ * cr + sy * sr],
            [sy * cp, sy * sp_ * sr + cy * cr, sy * sp_ * cr - cy * sr],
            [-sp_, cp * sr, cp * cr],
        ])
    else:
        if args.xdir is None:
            # A sensible default perpendicular to the approach: as close to
            # "fingers up" as that approach allows.
            up = np.array([0.0, 0.0, 1.0])
            z = np.asarray(args.zdir, float)
            z /= np.linalg.norm(z)
            x = up - z * (up @ z)
            if np.linalg.norm(x) < 1e-9:  # straight up/down: any horizontal axis
                x = np.array([1.0, 0.0, 0.0]) - z * z[0]
            x /= np.linalg.norm(x)
        else:
            x = np.asarray(args.xdir, float)
        R = rotation_from_axes(args.zdir, x)

    m, d = build_model()
    pose = load_pose(args.state)
    q, pos, rot = multi_start(m, d, args.pos, R, args.side, args.seeds,
                              seed_pose=pose, rng_seed=0)
    print(f"position error {pos * 1000:.1f} mm, rotation error {math.degrees(rot):.1f} deg")
    print("reachable" if pos < 1e-3 and rot < 2e-3 else "NOT reachable at this pose")
    if args.print_q:
        print("q =", " ".join(f"{v:.4f}" for v in q))
        for n, v in zip(ARM_JOINTS[args.side], q):
            print(f"  {n:32s} {v:+.4f}")
    return 0 if pos < 1e-3 and rot < 2e-3 else 1


if __name__ == "__main__":
    raise SystemExit(main())
