"""Robot description for the G1 that is actually on the bench.

Every launch file used to point at ``g1_29dof_rev_1_0.urdf``, which is the
*rubber hand* variant: a single fixed ``left_rubber_hand`` link and no finger
joints anywhere. The robot here has Dex3-1 hands (7 DoF per hand), described by
``g1_29dof_with_hand_rev_1_0.urdf``. The 29 motor joints are identical in both
files -- only the hand was missing -- so the state bridge, the ``/arm_sdk``
index mapping and every body joint limit are unaffected by the switch.

Loading therefore goes through this module instead of ``ET.parse`` at each call
site, for two reasons:

1. **Mesh paths.** RViz cannot resolve the URDF's relative ``meshes/*.STL``
   paths, because the file lives in ``third_party/`` rather than inside a ROS
   package. They are rewritten to absolute ``file://`` URIs.

2. **Grasp links.** MoveIt2 pose goals target the tip of the planning chain, and
   the palm is ~9 cm behind where an object is actually held. Two virtual links
   are appended at the fingertip centroid of the open hand::

       left_hand_palm_link  --(fixed, xyz 0.090 -0.021 0)-->  left_grasp_link
       right_hand_palm_link --(fixed, xyz 0.090  0.021 0)-->  right_grasp_link

   The offsets were computed from the URDF by forward kinematics with the
   fingers open (``thumb_2`` / ``index_1`` / ``middle_1`` centroid, projected
   into the palm frame); ``tools/fk_test.py`` reproduces the same chain. They
   are a *model* of the pinch point, not a measurement: closing the fingers
   moves the true grasp point by a few millimetres, and a hand-eye calibration
   is still needed for absolute accuracy.

   Each grasp frame is rotated so that **z points out of the palm**, i.e. along
   the approach direction of a top-down grasp. That is the convention every
   gripper tool frame uses, so a pose goal such as "approach from +z" means the
   same thing here as it would on a parallel gripper.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, Tuple

PKG = Path(__file__).resolve().parent  # src/g1_moveit, or share/g1_moveit when installed

#: The robot actually fitted with Dex3-1 hands.
HAND_URDF = "g1_29dof_with_hand_rev_1_0.urdf"
#: Kept for callers that want to model the handless variant.
RUBBER_URDF = "g1_29dof_rev_1_0.urdf"

#: side -> (grasp link name, parent link, xyz offset in the parent frame)
GRASP: Dict[str, Tuple[str, str, Tuple[float, float, float]]] = {
    "left": ("left_grasp_link", "left_hand_palm_link", (0.090, -0.021, 0.0)),
    "right": ("right_grasp_link", "right_hand_palm_link", (0.090, 0.021, 0.0)),
}

#: Rotate the grasp link so +z leaves the palm. ``Ry(+90 deg)`` maps the palm's
#: +x (the fingertip direction) onto the grasp frame's +z.
GRASP_RPY = (0.0, math.pi / 2.0, 0.0)


def workspace_root() -> Path:
    """Directory holding ``third_party/``, overridable with ``G1_WS``."""
    override = os.environ.get("G1_WS")
    if override:
        return Path(override).expanduser().resolve()
    for candidate in (PKG, *PKG.parents):
        if (candidate / "third_party" / "unitree_ros").is_dir():
            return candidate
    raise RuntimeError(
        "cannot find the workspace root (the directory containing "
        "third_party/unitree_ros). Run from a checkout, or export G1_WS."
    )


def default_urdf(name: str = HAND_URDF) -> Path:
    return workspace_root() / "third_party/unitree_ros/robots/g1_description" / name


def add_grasp_links(root: ET.Element) -> None:
    """Append the two virtual grasp links to a parsed URDF tree (idempotent).

    A side is skipped when its palm link is absent, so the same loader also
    accepts the handless ``g1_29dof_rev_1_0.urdf`` without producing a joint
    whose parent does not exist.
    """
    existing = {link.get("name") for link in root.findall("link")}
    for name, parent, xyz in GRASP.values():
        if name in existing or parent not in existing:
            continue
        ET.SubElement(root, "link", {"name": name})
        joint = ET.SubElement(root, "joint", {"name": f"{name}_joint", "type": "fixed"})
        ET.SubElement(
            joint,
            "origin",
            {"xyz": " ".join(f"{v:.6g}" for v in xyz),
             "rpy": " ".join(f"{v:.6g}" for v in GRASP_RPY)},
        )
        ET.SubElement(joint, "parent", {"link": parent})
        ET.SubElement(joint, "child", {"link": name})


def load_robot_description(urdf_path: str | Path | None = None) -> str:
    """URDF text ready for ``robot_description``: absolute meshes + grasp links."""
    path = Path(urdf_path).expanduser().resolve() if urdf_path else default_urdf()
    if not path.is_file():
        raise FileNotFoundError(f"URDF not found: {path}")
    root = ET.parse(path).getroot()
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename")
        if filename and not filename.startswith(("package://", "file://", "/")):
            mesh.set("filename", (path.parent / filename).as_uri())
    add_grasp_links(root)
    return ET.tostring(root, encoding="unicode")


def grasp_link(side: str) -> str:
    """``"left"`` -> ``"left_grasp_link"``."""
    return GRASP[side][0]
