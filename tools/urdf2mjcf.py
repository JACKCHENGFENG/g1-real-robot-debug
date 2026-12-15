#!/usr/bin/env python3
"""Translate the G1 URDF (the one MoveIt plans on) into MuJoCo MJCF.

Why a translator and not a hand-written MJCF: the whole point of simulating
before touching the robot is that the simulator must agree with the planner.
The file loaded here is the *same* ``g1_29dof_with_hand_rev_1_0.urdf`` that
``g1_moveit.model`` hands to ``robot_state_publisher`` and ``move_group``, so
link frames, joint axes, limits and collision geometry cannot drift apart --
they are the same numbers, parsed once.

Scope: exactly what the G1 URDF uses -- revolute + fixed joints, mesh/box/
cylinder/sphere geometry, one inertial per link.  Not a general URDF importer.

Collision filtering
-------------------
MuJoCo only auto-excludes collisions between bodies *directly* joined by a
joint, so torso-vs-shoulder and friends would collide and swamp the constraint
solver -- the same class of false contact that made OMPL refuse to plan and
that ``g1.srdf`` patches.  Instead of importing an SRDF, geoms go in three
groups whose bitmasks only allow the pairs we care about::

    body  (contype 2, conaffinity 1)   trunk, legs, upper arm
    hand  (contype 4, conaffinity 5)   palm + fingers
    env   (contype 1, conaffinity 1)   table, object, floor

    body x env   yes     body x body  no      body x hand  no
    hand x env   yes     hand x hand  yes     env  x env   yes

So "do the fingers hit the table before they reach the object" is answered,
while the robot does not fight itself.  The cost is explicit: arm-through-belly
is *not* modelled here.

Usage::

    python3 tools/urdf2mjcf.py -o /tmp/g1_mujoco/g1.xml
"""

from __future__ import annotations

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Tuple

WS = Path(__file__).resolve().parent.parent
DEFAULT_URDF = (
    WS / "third_party/unitree_ros/robots/g1_description/g1_29dof_with_hand_rev_1_0.urdf"
)

#: Links whose geoms get the ``hand`` collision class and the weak Dex3 gains.
HAND_PREFIXES = ("left_hand_", "right_hand_")

#: Gains copied from ``g1_moveit.trajectory.GAIN_TABLE`` and ``hand_bridge``.
#: Same numbers as the real stack on purpose: the arm has to droop by the same
#: amount here as it does on the bench, otherwise the simulation is answering a
#: different question.
ARM_GAINS = (60.0, 1.5)
WAIST_GAINS = (240.0, 6.0)
LEG_GAINS = (300.0, 10.0)
HAND_GAINS = (1.5, 0.1)

#: Rough peak torque per motor family, N*m -- a sanity ceiling only.  The arm
#: value is ~6x the static gravity torque at full reach (kp*err = 60*0.17 =
#: 10 N*m), so it never binds.
FORCE_RANGE = {"leg": 140.0, "waist": 80.0, "arm": 60.0, "hand": 2.5}


def _xyz(el: Optional[ET.Element], attr: str = "xyz",
         default: str = "0 0 0") -> List[float]:
    if el is None:
        return [float(v) for v in default.split()]
    return [float(v) for v in (el.get(attr) or default).split()]


def _origin(el: Optional[ET.Element]) -> Tuple[List[float], List[float]]:
    """(xyz, rpy) of an ``<origin>`` child, defaulting to identity."""
    o = el.find("origin") if el is not None else None
    return _xyz(o), _xyz(o, "rpy")


def _rpy_to_quat(rpy: List[float]) -> List[float]:
    """URDF fixed-axis rpy -> MuJoCo wxyz quaternion."""
    r, p, y = rpy
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


def _num(vals: List[float]) -> str:
    return " ".join(f"{v:.9g}" for v in vals)


def _geom_class(link_name: str) -> str:
    return "hand" if link_name.startswith(HAND_PREFIXES) else "body"


def _gain_family(joint_name: str, child_link: str) -> str:
    if child_link.startswith(HAND_PREFIXES):
        return "hand"
    if joint_name.startswith("waist"):
        return "waist"
    if any(k in joint_name for k in ("hip", "knee", "ankle")):
        return "leg"
    return "arm"


class UrdfToMjcf:
    def __init__(self, urdf_path: Path, root: Optional[ET.Element] = None,
                 add_grasp_links: bool = False) -> None:
        self.urdf_path = Path(urdf_path)
        self.root = root if root is not None else ET.parse(self.urdf_path).getroot()
        if add_grasp_links:
            # Reuse the *same* grasp-frame injection MoveIt uses, so the frame
            # the simulation measures against is the frame the planner targets.
            import importlib.util
            spec = importlib.util.spec_from_file_location(
                "g1_model", WS / "src/g1_moveit/model.py")
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            mod.add_grasp_links(self.root)
        self.mesh_dir = self.urdf_path.parent / "meshes"
        self.links: Dict[str, ET.Element] = {
            l.get("name"): l for l in self.root.findall("link")
        }
        self.joints: Dict[str, ET.Element] = {
            j.get("name"): j for j in self.root.findall("joint")
        }
        self.by_child: Dict[str, Tuple[str, ET.Element]] = {}
        self.children: Dict[str, List[str]] = {n: [] for n in self.links}
        for name, j in self.joints.items():
            child = j.find("child").get("link")
            self.by_child[child] = (name, j)
            self.children[j.find("parent").get("link")].append(child)
        roots = [n for n in self.links if n not in self.by_child]
        if len(roots) != 1:
            raise ValueError(f"expected exactly one root link, got {roots}")
        self.root_link = roots[0]
        self.meshes: Dict[str, str] = {}
        self.actuators: List[Tuple[str, str, float, float, List[float]]] = []

    def _mesh_name(self, filename: str) -> str:
        rel = filename.split("meshes/")[-1]
        name = Path(rel).stem
        self.meshes.setdefault(name, rel)
        return name

    # -- geometry -------------------------------------------------------
    def _emit_geom(self, parent: ET.Element, link_name: str, el: ET.Element,
                   kind: str) -> None:
        geo = el.find("geometry")
        if geo is None or len(geo) == 0:
            return
        shape = geo[0]
        xyz, rpy = _origin(el)
        attrs: Dict[str, str] = {}
        if kind == "visual":
            attrs["class"] = "visual"
        else:
            attrs = {"class": _geom_class(link_name), "group": "3"}
        if shape.tag == "mesh":
            attrs["type"] = "mesh"
            attrs["mesh"] = self._mesh_name(shape.get("filename"))
        elif shape.tag == "box":
            attrs.update(type="box", size=_num([v / 2 for v in _xyz(shape, "size", "0.1 0.1 0.1")]))
        elif shape.tag == "sphere":
            attrs.update(type="sphere", size=_num(_xyz(shape, "radius", "0.05")))
        elif shape.tag == "cylinder":
            r = _xyz(shape, "radius", "0.05")[0]
            h = _xyz(shape, "length", "0.1")[0]
            attrs.update(type="cylinder", size=_num([r, h / 2]))  # both along +z
        else:
            raise ValueError(f"unsupported geometry <{shape.tag}> in {link_name}")
        if any(abs(v) > 0 for v in xyz):
            attrs["pos"] = _num(xyz)
        if any(abs(v) > 0 for v in rpy):
            attrs["quat"] = _num(_rpy_to_quat(rpy))
        ET.SubElement(parent, "geom", attrs)

    def _emit_inertial(self, parent: ET.Element, link: ET.Element) -> None:
        inertial = link.find("inertial")
        if inertial is None:
            return
        xyz, rpy = _origin(inertial)
        i = inertial.find("inertia")
        full = [float(i.get(k) or 0.0) for k in
                ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
        attrs = {
            "pos": _num(xyz),
            "mass": f"{float(inertial.find('mass').get('value')):.9g}",
            "fullinertia": _num(full),
        }
        if any(abs(v) > 0 for v in rpy):
            attrs["quat"] = _num(_rpy_to_quat(rpy))
        ET.SubElement(parent, "inertial", attrs)

    # -- kinematics -----------------------------------------------------
    def _emit_joint(self, body: ET.Element, jname: str, joint: ET.Element,
                    child_link: str) -> None:
        jtype = joint.get("type")
        if jtype == "fixed":
            return  # welded: the body carries no joint element
        axis = _xyz(joint.find("axis"), "xyz", "0 0 1")
        attrs = {
            "name": jname,
            "type": "hinge" if jtype in ("revolute", "continuous") else "slide",
            "axis": _num(axis),
            "pos": "0 0 0",
            # Small armature/damping stop the very light finger links from
            # being numerically stiff at 1 kHz.  Ballpark reflected inertia,
            # not a measurement.
            "armature": "0.005" if child_link.startswith(HAND_PREFIXES) else "0.01",
            "damping": "0.02",
        }
        lim = joint.find("limit")
        rng = (-3.14, 3.14)
        if lim is not None and jtype != "continuous":
            rng = (float(lim.get("lower")), float(lim.get("upper")))
            attrs["range"] = _num(list(rng))
            attrs["limited"] = "true"
        ET.SubElement(body, "joint", attrs)
        family = _gain_family(jname, child_link)
        kp, kv = {"hand": HAND_GAINS, "arm": ARM_GAINS,
                  "waist": WAIST_GAINS, "leg": LEG_GAINS}[family]
        self.actuators.append((jname, family, kp, kv, list(rng)))

    def _emit_body(self, parent: ET.Element, link_name: str) -> None:
        link = self.links[link_name]
        if link_name in self.by_child:
            jname, joint = self.by_child[link_name]
            xyz, rpy = _origin(joint)
            attrs = {"name": link_name, "pos": _num(xyz)}
            if any(abs(v) > 0 for v in rpy):
                attrs["quat"] = _num(_rpy_to_quat(rpy))
            body = ET.SubElement(parent, "body", attrs)
            self._emit_joint(body, jname, joint, link_name)
        else:
            body = ET.SubElement(parent, "body", {"name": link_name})
        self._emit_inertial(body, link)
        for v in link.findall("visual"):
            self._emit_geom(body, link_name, v, "visual")
        for c in link.findall("collision"):
            self._emit_geom(body, link_name, c, "collision")
        for child in self.children.get(link_name, []):
            self._emit_body(body, child)

    # -- document -------------------------------------------------------
    def _collect_meshes(self) -> None:
        """Asset names must exist before <worldbody> is emitted, so scan first."""
        for link in self.links.values():
            for tag in ("visual", "collision"):
                for el in link.findall(tag):
                    shape = el.find("geometry/mesh")
                    if shape is not None:
                        self._mesh_name(shape.get("filename"))

    def build(self, timestep: float = 0.001) -> ET.Element:
        self._collect_meshes()
        mj = ET.Element("mujoco", {"model": self.root.get("name") + "_mj"})
        ET.SubElement(mj, "compiler", {
            "angle": "radian",
            "meshdir": str(self.mesh_dir),  # URDF STLs are already in metres
            "autolimits": "false",
        })
        ET.SubElement(mj, "option", {
            "timestep": f"{timestep:g}",
            "integrator": "implicitfast",
            "cone": "elliptic",
            "impratio": "10",
            "gravity": "0 0 -9.81",
        })
        vis = ET.SubElement(mj, "visual")
        ET.SubElement(vis, "headlight", {"ambient": "0.35 0.35 0.35",
                                         "diffuse": "0.45 0.45 0.45",
                                         "specular": "0.2 0.2 0.2"})
        ET.SubElement(vis, "global", {"fovy": "45", "offwidth": "1280",
                                      "offheight": "720"})

        default = ET.SubElement(mj, "default")
        ET.SubElement(ET.SubElement(default, "default", {"class": "visual"}),
                      "geom", {"contype": "0", "conaffinity": "0", "group": "1",
                               "density": "0", "rgba": "0.72 0.72 0.74 1"})
        ET.SubElement(ET.SubElement(default, "default", {"class": "body"}),
                      "geom", {"contype": "2", "conaffinity": "1", "group": "3",
                               "friction": "0.7 0.005 0.0001"})
        ET.SubElement(ET.SubElement(default, "default", {"class": "hand"}),
                      "geom", {"contype": "4", "conaffinity": "5", "group": "3",
                               # Rubber pad on the fingertips.  mu is a guess:
                               # rubber on a hard plastic box is usually 0.6-0.9.
                               # Left mid-range on purpose -- tuning it up to
                               # make the grasp succeed would be fitting the
                               # simulation to the answer.
                               "friction": "0.7 0.01 0.0005", "condim": "4",
                               "solimp": "0.95 0.99 0.001",
                               "solref": "0.008 1"})
        # group 0: MuJoCo's viewer/renderer draws groups 0-2 by default, and
        # these are the geoms a human needs to see.
        ET.SubElement(ET.SubElement(default, "default", {"class": "env"}),
                      "geom", {"contype": "1", "conaffinity": "1", "group": "0",
                               "friction": "0.8 0.01 0.0005", "condim": "4"})

        asset = ET.SubElement(mj, "asset")
        for name, rel in self.meshes.items():
            ET.SubElement(asset, "mesh", {"name": name, "file": rel})
        for n, rgba in (("m_robot", "0.75 0.75 0.78 1"),
                        ("m_table", "0.55 0.42 0.30 1"),
                        ("m_object", "0.15 0.45 0.85 1")):
            ET.SubElement(asset, "material", {"name": n, "rgba": rgba})

        world = ET.SubElement(mj, "worldbody")
        ET.SubElement(world, "light", {"pos": "0 0 2", "dir": "0 0 -1",
                                       "directional": "true"})
        self._emit_body(world, self.root_link)

        act = ET.SubElement(mj, "actuator")
        for jname, family, kp, kv, rng in self.actuators:
            r = FORCE_RANGE[family]
            ET.SubElement(act, "position", {
                "name": jname, "joint": jname,
                "kp": f"{kp:g}", "kv": f"{kv:g}",
                "ctrlrange": _num(rng), "ctrllimited": "true",
                "forcerange": f"{-r:g} {r:g}", "forcelimited": "true",
            })
        return mj


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-u", "--urdf", type=Path, default=DEFAULT_URDF)
    ap.add_argument("-o", "--output", type=Path, required=True)
    ap.add_argument("--timestep", type=float, default=0.001)
    ap.add_argument("--grasp-links", action="store_true",
                    help="inject left/right_grasp_link via g1_moveit.model")
    args = ap.parse_args(argv)

    conv = UrdfToMjcf(args.urdf, add_grasp_links=args.grasp_links)
    mj = conv.build(timestep=args.timestep)
    print(f"links {len(conv.links)}  joints {len(conv.joints)}  "
          f"actuators {len(conv.actuators)}  meshes {len(conv.meshes)}")
    print(f"root link: {conv.root_link}")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(mj).write(args.output, encoding="utf-8", xml_declaration=True)
    print(f"wrote {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
