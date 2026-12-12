#!/usr/bin/env python3
"""Forward kinematics for the G1 URDF, without ROS, KDL or pybullet.

Why a separate tool: when a teleop target "looks wrong", the fastest way to
find out whether the *pose* or the *transport* is at fault is to stop the robot
and compute where the hand would be. This does that from the URDF alone.

    # where is the left hand with the elbow bent 0.8 rad?
    python3 fk_test.py --link left_rubber_hand --joint left_elbow_joint=0.8

    # where does the stand pose put both wrists?
    python3 fk_test.py --pose stand

    # sanity checks of the model and of this implementation
    python3 fk_test.py --self-test

Only `revolute`, `continuous`, `prismatic` and `fixed` joints are handled; the
G1's single `floating` joint is treated as identity, which is exactly right
when the robot is standing at the origin.
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[1]
DEFAULT_URDF = WORKSPACE / "third_party/unitree_ros/robots/g1_description/g1_29dof_rev_1_0.urdf"

# Kept in sync with g1_teleop/core.py:stand_pose(); duplicated rather than
# imported so this script stays runnable with nothing but numpy.
STAND_POSE: Dict[str, float] = {
    "left_hip_pitch_joint": -0.08, "left_hip_roll_joint": 0.0, "left_hip_yaw_joint": 0.0,
    "left_knee_joint": 0.18, "left_ankle_pitch_joint": -0.10, "left_ankle_roll_joint": 0.0,
    "right_hip_pitch_joint": -0.08, "right_hip_roll_joint": 0.0, "right_hip_yaw_joint": 0.0,
    "right_knee_joint": 0.18, "right_ankle_pitch_joint": -0.10, "right_ankle_roll_joint": 0.0,
    "waist_yaw_joint": 0.0, "waist_roll_joint": 0.0, "waist_pitch_joint": 0.0,
    "left_shoulder_pitch_joint": 0.10, "left_shoulder_roll_joint": 0.10,
    "left_shoulder_yaw_joint": 0.0, "left_elbow_joint": 0.35,
    "left_wrist_roll_joint": 0.0, "left_wrist_pitch_joint": 0.0, "left_wrist_yaw_joint": 0.0,
    "right_shoulder_pitch_joint": 0.10, "right_shoulder_roll_joint": -0.10,
    "right_shoulder_yaw_joint": 0.0, "right_elbow_joint": 0.35,
    "right_wrist_roll_joint": 0.0, "right_wrist_pitch_joint": 0.0, "right_wrist_yaw_joint": 0.0,
}


# --------------------------------------------------------------------------
# Minimal 4x4 transform helpers
# --------------------------------------------------------------------------

def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis roll/pitch/yaw -> rotation matrix (Rz * Ry * Rx)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def axis_angle_matrix(axis: Sequence[float], angle: float) -> np.ndarray:
    """Rodrigues rotation about a (not necessarily unit) axis."""
    a = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(a)
    if norm == 0.0:
        return np.eye(3)
    a = a / norm
    x, y, z = a
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ]
    )


def make_transform(rotation: np.ndarray, translation: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = np.asarray(translation, dtype=float)
    return T


# --------------------------------------------------------------------------
# URDF model
# --------------------------------------------------------------------------

@dataclass
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    xyz: Tuple[float, float, float]
    rpy: Tuple[float, float, float]
    axis: Tuple[float, float, float]

    @property
    def movable(self) -> bool:
        return self.kind in ("revolute", "continuous", "prismatic")


@dataclass
class Model:
    joints: Dict[str, Joint] = field(default_factory=dict)
    child_to_joint: Dict[str, str] = field(default_factory=dict)
    root: str = ""

    def chain(self, target_link: str) -> List[Joint]:
        """Joints from the root link down to ``target_link``."""
        out: List[Joint] = []
        link = target_link
        seen = set()
        while link in self.child_to_joint:
            if link in seen:
                raise ValueError(f"cycle in URDF at link {link!r}")
            seen.add(link)
            joint = self.joints[self.child_to_joint[link]]
            out.append(joint)
            link = joint.parent
        if link != self.root:
            raise ValueError(f"link {target_link!r} is not connected to root {self.root!r}")
        return list(reversed(out))


def _floats(text: Optional[str], default: Sequence[float]) -> Tuple[float, ...]:
    if not text:
        return tuple(default)
    return tuple(float(v) for v in text.split())


def load_model(urdf_path: str | Path = DEFAULT_URDF) -> Model:
    path = Path(urdf_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"URDF not found: {path}")
    root = ET.parse(path).getroot()

    model = Model()
    for element in root.findall("joint"):
        kind = element.get("type", "fixed")
        origin = element.find("origin")
        axis_el = element.find("axis")
        joint = Joint(
            name=element.get("name", ""),
            kind=kind,
            parent=element.find("parent").get("link"),  # type: ignore[union-attr]
            child=element.find("child").get("link"),  # type: ignore[union-attr]
            xyz=_floats(origin.get("xyz") if origin is not None else None, (0, 0, 0)),
            rpy=_floats(origin.get("rpy") if origin is not None else None, (0, 0, 0)),
            axis=_floats(axis_el.get("xyz") if axis_el is not None else None, (1, 0, 0)),
        )
        model.joints[joint.name] = joint
        model.child_to_joint[joint.child] = joint.name

    links = {element.get("name") for element in root.findall("link")}
    roots = links - set(model.child_to_joint)
    if len(roots) != 1:
        raise ValueError(f"expected exactly one root link, found {sorted(roots)}")
    model.root = roots.pop()
    return model


def forward_kinematics(
    model: Model,
    target_link: str,
    joint_values: Optional[Dict[str, float]] = None,
) -> np.ndarray:
    """4x4 pose of ``target_link`` in the root frame."""
    joint_values = joint_values or {}
    T = np.eye(4)
    for joint in model.chain(target_link):
        T = T @ make_transform(rpy_to_matrix(*joint.rpy), joint.xyz)
        if not joint.movable:
            continue
        q = float(joint_values.get(joint.name, 0.0))
        if joint.kind == "prismatic":
            T = T @ make_transform(np.eye(3), np.asarray(joint.axis) * q)
        else:
            T = T @ make_transform(axis_angle_matrix(joint.axis, q), (0.0, 0.0, 0.0))
    return T


def link_names(model: Model) -> List[str]:
    return sorted(set(model.child_to_joint) | {model.root})


# --------------------------------------------------------------------------
# Reporting
# --------------------------------------------------------------------------

def describe(model: Model, link: str, joint_values: Optional[Dict[str, float]]) -> str:
    T = forward_kinematics(model, link, joint_values)
    x, y, z = T[:3, 3]
    yaw = math.atan2(T[1, 0], T[0, 0])
    pitch = math.asin(max(-1.0, min(1.0, -T[2, 0])))
    roll = math.atan2(T[2, 1], T[2, 2])
    chain = " -> ".join(j.name for j in model.chain(link) if j.movable) or "(fixed to root)"
    return (
        f"{link}\n"
        f"  position : x={x:+.4f}  y={y:+.4f}  z={z:+.4f}  (m, root frame)\n"
        f"  rpy      : roll={roll:+.4f}  pitch={pitch:+.4f}  yaw={yaw:+.4f}  (rad)\n"
        f"  chain    : {chain}"
    )


# --------------------------------------------------------------------------
# Self test
# --------------------------------------------------------------------------

def self_test(urdf: str | Path = DEFAULT_URDF) -> int:
    failures: List[str] = []

    def check(name: str, condition: bool, detail: str = "") -> None:
        status = "ok  " if condition else "FAIL"
        print(f"  [{status}] {name}{(' -- ' + detail) if detail and not condition else ''}")
        if not condition:
            failures.append(name)

    print(f"self-test on {urdf}")
    model = load_model(urdf)
    print(f"  root link: {model.root}, {len(model.joints)} joints, {len(link_names(model))} links")

    zero = {name: 0.0 for name in model.joints}

    # 1. the root is the identity
    check("root pose is identity", np.allclose(forward_kinematics(model, model.root, zero), np.eye(4)))

    # 2. all-zero pose is finite and roughly upright
    pelvis = forward_kinematics(model, "pelvis", zero)
    check("pelvis at origin for zero pose", np.allclose(pelvis[:3, 3], 0.0, atol=1e-9))

    # 3. negative z is down: feet below the pelvis
    foot_z = forward_kinematics(model, "left_ankle_roll_link", zero)[2, 3]
    check("feet below pelvis", foot_z < -0.5, f"left_ankle_roll z={foot_z:.3f}")

    # 4. left/right mirror symmetry in y at the zero pose
    left = forward_kinematics(model, "left_ankle_roll_link", zero)[:3, 3]
    right = forward_kinematics(model, "right_ankle_roll_link", zero)[:3, 3]
    check("legs mirrored in y", abs(left[1] + right[1]) < 1e-9 and abs(left[0] - right[0]) < 1e-9)
    check("legs at the same height", abs(left[2] - right[2]) < 1e-9)

    # 5. a joint actually moves things
    bent = dict(zero)
    bent["left_elbow_joint"] = 0.8
    straight_hand = forward_kinematics(model, "left_rubber_hand", zero)[:3, 3]
    bent_hand = forward_kinematics(model, "left_rubber_hand", bent)[:3, 3]
    check("elbow bend moves the hand", np.linalg.norm(bent_hand - straight_hand) > 0.05,
          f"delta={np.linalg.norm(bent_hand - straight_hand):.4f}")

    # 6. rotating one leg does not move the other
    one_leg = dict(zero)
    one_leg["left_hip_pitch_joint"] = 0.5
    right_before = forward_kinematics(model, "right_ankle_roll_link", zero)[:3, 3]
    right_after = forward_kinematics(model, "right_ankle_roll_link", one_leg)[:3, 3]
    check("left leg does not move the right leg", np.allclose(right_before, right_after))

    # 7. composition: FK to the elbow then a manual extra rotation agrees with
    #    FK straight to the hand
    chain = model.chain("left_rubber_hand")
    manual = np.eye(4)
    values = dict(bent)
    for joint in chain:
        manual = manual @ make_transform(rpy_to_matrix(*joint.rpy), joint.xyz)
        if joint.movable:
            manual = manual @ make_transform(
                axis_angle_matrix(joint.axis, values.get(joint.name, 0.0)), (0, 0, 0)
            )
    check("incremental composition matches FK", np.allclose(manual, forward_kinematics(model, "left_rubber_hand", values)))

    # 8. the stand pose is inside the URDF limits
    root_el = ET.parse(Path(urdf).expanduser().resolve()).getroot()
    limits = {}
    for element in root_el.findall("joint"):
        lim = element.find("limit")
        if lim is not None:
            limits[element.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
    violations = [
        f"{n}={q:+.3f} not in [{limits[n][0]:+.3f}, {limits[n][1]:+.3f}]"
        for n, q in STAND_POSE.items()
        if n in limits and not (limits[n][0] <= q <= limits[n][1])
    ]
    check("stand pose within URDF limits", not violations, "; ".join(violations))

    # 9. the stand pose keeps the hands below the shoulders (a neutral pose)
    stand_hand = forward_kinematics(model, "left_rubber_hand", STAND_POSE)[2, 3]
    stand_shoulder = forward_kinematics(model, "left_shoulder_pitch_link", STAND_POSE)[2, 3]
    check("stand pose has hands below shoulders", stand_hand < stand_shoulder,
          f"hand z={stand_hand:.3f} shoulder z={stand_shoulder:.3f}")

    print()
    if failures:
        print(f"{len(failures)} check(s) FAILED: {', '.join(failures)}")
        return 1
    print("all checks passed")
    return 0


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--urdf", default=str(DEFAULT_URDF))
    p.add_argument("--link", default="left_rubber_hand", help="link to solve for")
    p.add_argument("--joint", action="append", default=[], metavar="NAME=VALUE",
                   help="joint value in radians (repeatable)")
    p.add_argument("--pose", choices=("zero", "stand"), default="zero",
                   help="named starting pose before --joint overrides")
    p.add_argument("--list-links", action="store_true")
    p.add_argument("--self-test", action="store_true")
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.self_test:
        return self_test(args.urdf)

    model = load_model(args.urdf)
    if args.list_links:
        for name in link_names(model):
            print(name)
        return 0

    values: Dict[str, float] = {} if args.pose == "zero" else dict(STAND_POSE)
    for spec in args.joint:
        if "=" not in spec:
            raise SystemExit(f"--joint expects NAME=VALUE, got {spec!r}")
        name, raw = spec.split("=", 1)
        name = name.strip()
        if name not in model.joints:
            raise SystemExit(f"unknown joint {name!r}")
        values[name] = float(raw)

    print(describe(model, args.link, values))
    return 0


if __name__ == "__main__":
    sys.exit(main())
