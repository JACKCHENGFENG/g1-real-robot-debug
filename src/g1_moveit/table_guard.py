"""Continuous measured-arm vs table clearance guard.

The MoveIt planning pass checks the *planned* trajectory against the table.
The real arm follows that trajectory imperfectly (kp=60 gravity droop and
tracking error), so the actual links can be centimetres lower than the planned
ones.  This guard re-checks the actual measured joint angles against the
current table while a segment executes.  It uses the same G1 MJCF as the
gravity feed-forward model, adds a raised-table collision box, and reports any
robot/table contact with the guard margin instead of relying on the next
checkpoint or on the table moving enough to be noticed by the camera.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Mapping, Optional

import numpy as np

from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE as _SAFETY

TABLE_GEOM_NAME = "table_clearance_guard"
TABLE_BODY_NAME = "table_clearance_body"
TABLE_JOINT_NAME = "table_clearance_joint"
DEFAULT_TABLE_CLEARANCE_MARGIN_M = _SAFETY.table_clearance_margin_m
MIN_TABLE_CLEARANCE_MARGIN_M = _SAFETY.minimum_table_clearance_margin_m
TABLE_THICKNESS_M = 0.030


class TableClearanceError(RuntimeError):
    """The clearance guard could not be configured or evaluated."""


def _quat_z_to_wxyz(normal: np.ndarray) -> list:
    """Quaternion (w, x, y, z) rotating +z onto ``normal``."""
    n = np.asarray(normal, float)
    n = n / np.linalg.norm(n)
    axis = np.cross([0.0, 0.0, 1.0], n)
    s = float(np.linalg.norm(axis))
    if s < 1e-9:
        return [1.0, 0.0, 0.0, 0.0] if n[2] > 0 else [0.0, 1.0, 0.0, 0.0]
    axis = axis / s
    angle = math.acos(max(-1.0, min(1.0, float(n[2]))))
    return [
        float(math.cos(angle / 2.0)),
        float(axis[0] * math.sin(angle / 2.0)),
        float(axis[1] * math.sin(angle / 2.0)),
        float(axis[2] * math.sin(angle / 2.0)),
    ]


class TableClearanceGuard:
    """Check the actual robot pose against a table box with a clearance margin.

    The table is represented in the pelvis frame, the same frame as the
    measured scene.  The robot's free base is forced to the identity so the
    model's link positions are also in the pelvis frame.  A contact with the
    raised table means the real arm is closer to the table than the configured
    clearance margin.
    """

    def __init__(self, *, xml_path: Optional[str | Path] = None,
                 margin_m: float = DEFAULT_TABLE_CLEARANCE_MARGIN_M) -> None:
        import mujoco

        from .gravity import default_gravity_xml

        if margin_m <= 0.0:
            raise ValueError("table clearance margin must be positive")
        path = Path(xml_path) if xml_path is not None else default_gravity_xml()
        if not path.is_file():
            raise FileNotFoundError(f"G1 gravity MJCF not found: {path}")
        self._mujoco = mujoco
        self._margin_m = float(margin_m)
        spec = mujoco.MjSpec.from_file(str(path))
        table_body = spec.worldbody.add_body()
        table_body.name = TABLE_BODY_NAME
        table_joint = table_body.add_joint()
        table_joint.name = TABLE_JOINT_NAME
        table_joint.type = mujoco.mjtJoint.mjJNT_FREE
        geom = table_body.add_geom()
        geom.name = TABLE_GEOM_NAME
        geom.type = mujoco.mjtGeom.mjGEOM_BOX
        geom.size = [1.0, 1.0, TABLE_THICKNESS_M / 2.0]
        geom.pos = [0.0, 0.0, 0.0]
        geom.quat = [1.0, 0.0, 0.0, 0.0]
        geom.contype = 1
        geom.conaffinity = 1
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self._table_geom_id = int(self.model.geom(TABLE_GEOM_NAME).id)
        self._table_joint_id = int(self.model.joint(TABLE_JOINT_NAME).id)
        self._table_qpos_adr = int(self.model.jnt_qposadr[self._table_joint_id])

        self._joint_adr: dict[str, int] = {}
        self._free_adr: list[int] = []
        for i in range(self.model.njnt):
            name = str(self.model.joint(i).name)
            adr = int(self.model.jnt_qposadr[i])
            if int(self.model.jnt_type[i]) == int(mujoco.mjtJoint.mjJNT_FREE):
                if name != TABLE_JOINT_NAME:
                    self._free_adr.append(adr)
            else:
                self._joint_adr[name] = adr
        if not self._free_adr:
            raise TableClearanceError("G1 MJCF has no free base joint")
        self._joint_names = tuple(self._joint_adr)
        self._configured = False
        self._table_guard = None
        self._table_pose = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._joint_names

    @property
    def margin_m(self) -> float:
        return self._margin_m

    def configure(self, scene: Mapping, table_guard: Optional[Mapping] = None,
                  *, margin_m: Optional[float] = None) -> None:
        """Place the guarded table from the current measured scene.

        The x/y footprint comes from the plan's long-table guard when present;
        the table height and normal come from the latest live measurement.
        Only the vertical clearance margin is changed here.
        """
        margin = self._margin_m if margin_m is None else float(margin_m)
        if margin <= 0.0:
            raise ValueError("table clearance margin must be positive")
        table = scene["table"]
        n = np.asarray(table["plane_normal"], float)
        n = n / np.linalg.norm(n)
        if n[2] <= 0.0:
            raise TableClearanceError("table normal does not point up")
        offset = float(table["plane_offset"])
        guard = table_guard if isinstance(table_guard, Mapping) else {}
        if guard.get("enabled"):
            try:
                x0, x1 = float(guard["x_min"]), float(guard["x_max"])
                y0, y1 = float(guard["y_min"]), float(guard["y_max"])
            except (KeyError, TypeError, ValueError) as exc:
                raise TableClearanceError(f"bad table guard footprint: {exc}") from exc
        else:
            x0, x1 = float(table["x_min"]), float(table["x_max"])
            y0, y1 = float(table["y_min"]), float(table["y_max"])
        if x1 <= x0 or y1 <= y0:
            raise TableClearanceError("table guard footprint is empty")

        top_offset = offset + margin
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        top_z = (top_offset - n[0] * cx - n[1] * cy) / n[2]
        centre = np.array([cx, cy, top_z]) - n * (TABLE_THICKNESS_M / 2.0)
        self._table_pose = [
            float(centre[0]), float(centre[1]), float(centre[2]),
            *_quat_z_to_wxyz(n),
        ]
        self.model.geom_size[self._table_geom_id] = [
            (x1 - x0) / 2.0, (y1 - y0) / 2.0, TABLE_THICKNESS_M / 2.0,
        ]
        self._margin_m = margin
        self._table_guard = dict(guard) if guard else None
        self._configured = True

    def check(self, measured: Mapping[str, float]) -> Optional[str]:
        """Return a fault string if any robot link is inside the guarded table.

        The free base is fixed at the pelvis origin.  Every non-free joint is
        required: a missing joint would make the geometric check unsound, so
        it is an error rather than a silent pass.
        """
        if not self._configured:
            raise TableClearanceError("table clearance guard is not configured")
        data, mujoco = self.data, self._mujoco
        data.qpos[:] = 0.0
        for adr in self._free_adr:
            data.qpos[adr:adr + 7] = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        data.qpos[self._table_qpos_adr:self._table_qpos_adr + 7] = self._table_pose
        missing = []
        for name, adr in self._joint_adr.items():
            value = measured.get(name)
            if value is None:
                missing.append(name)
            else:
                data.qpos[adr] = float(value)
        if missing:
            raise TableClearanceError(
                f"missing measured joints for table clearance: {missing[:6]}"
            )
        mujoco.mj_forward(self.model, data)

        worst = None
        for i in range(int(data.ncon)):
            contact = data.contact[i]
            if self._table_geom_id not in (int(contact.geom1), int(contact.geom2)):
                continue
            other = int(contact.geom2) if int(contact.geom1) == self._table_geom_id else int(contact.geom1)
            body = int(self.model.geom_bodyid[other])
            if body == 0:
                continue  # floor/other world geometry
            depth_mm = max(0.0, -float(contact.dist)) * 1000.0
            body_name = str(self.model.body(body).name)
            if worst is None or depth_mm > worst[0]:
                worst = (depth_mm, body_name)
        if worst is None:
            return None
        return (
            f"arm/table clearance below {self._margin_m * 1000:.1f} mm "
            f"(guard contact with {worst[1]}, {worst[0]:.1f} mm into margin)"
        )
