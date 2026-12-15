"""Model-based gravity feed-forward for the G1 arms.

The arm PD loop (``kp=60``) has a steady-state gravity droop.  Raising the
gains is forbidden here -- ``kp=150`` made the arm oscillate violently on
2026-12-14.  The safe alternative recorded in ``docs/mujoco.md`` F5 is to put
the model's gravity torque into ``LowCmd.motor_cmd[i].tau`` while leaving the
PD gains alone.

This module uses Unitree's G1 MJCF (same masses/joints as the URDF the planner
uses) to compute the gravity generalized force for the right arm at the
**measured** posture.  The computation is deliberately small:

    mj_kinematics -> mj_comPos -> mj_rne(qacc=0, qvel=0)

which is ~9 us on the workstation, versus ~1.1 ms for ``mj_forward`` (the
trajectory node runs at 500 Hz).

Only gravity is fed forward.  Coriolis/centrifugal terms are omitted on
purpose: the planned trajectories are slow (0.15 rad/s), and using the noisy
measured velocities in a feed-forward path is not worth the risk.  The hand
joints are not in ``/lowstate``; they are left at zero for this calculation
(the finger masses change the wrist torque by much less than 0.1 Nm).

The returned torques are clamped to a fraction of the URDF/MJCF actuator
torque range.  The caller scales them by the ``/arm_sdk`` hand-over weight.
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Mapping, Sequence

import numpy as np

from . import model

RIGHT_ARM = tuple(range(22, 29))
LEFT_ARM = tuple(range(15, 22))
BOTH_ARMS = LEFT_ARM + RIGHT_ARM

DEFAULT_TORQUE_FRACTION = 0.5


def default_gravity_xml() -> Path:
    """Unitree's pre-generated MJCF next to the URDF used by the planner."""
    return model.default_urdf("g1_29dof_with_hand_rev_1_0.xml")


def gravity_torques(
    measured_q: Sequence[float],
    joint_indices: Sequence[int] = RIGHT_ARM,
    model_path: str | Path | None = None,
    torque_fraction: float = DEFAULT_TORQUE_FRACTION,
) -> Dict[int, float]:
    """Gravity torque (N*m) for ``joint_indices`` at a measured 29/35-joint pose.

    This convenience function builds the model each call; the node uses the
    :class:`GravityFeedforward` class instead so the model is loaded once.
    """
    return GravityFeedforward(
        model_path=model_path,
        joints=joint_indices,
        torque_fraction=torque_fraction,
    ).torques(measured_q)


class GravityFeedforward:
    def __init__(
        self,
        model_path: str | Path | None = None,
        joints: Sequence[int] = RIGHT_ARM,
        torque_fraction: float = DEFAULT_TORQUE_FRACTION,
    ) -> None:
        import mujoco

        if torque_fraction <= 0.0:
            raise ValueError("torque_fraction must be positive")
        self.mujoco = mujoco
        path = Path(model_path) if model_path else default_gravity_xml()
        if not path.is_file():
            raise FileNotFoundError(f"G1 gravity MJCF not found: {path}")
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        self.joints = tuple(int(i) for i in joints)
        self.torque_fraction = float(torque_fraction)
        if any(i < 0 or i >= len(_BODY_JOINT_NAMES) for i in self.joints):
            raise ValueError(f"bad arm joint index in {self.joints}")

        # Resolve joint ids/dofs once.  A missing joint is a model mismatch and
        # must stop the node before it starts publishing /arm_sdk.
        self._name_to_joint = {
            self.model.joint(i).name: i for i in range(self.model.njnt)
        }
        self._joint_ids = []
        for index in self.joints:
            name = _BODY_JOINT_NAMES[index]
            if name not in self._name_to_joint:
                raise ValueError(f"gravity model has no joint {name!r}")
            self._joint_ids.append(self._name_to_joint[name])

        # The free base lets us support the same XML the simulator uses.  Its
        # orientation is set upright (identity); the robot is standing.
        self._free_joints = [
            i for i in range(self.model.njnt)
            if int(self.model.jnt_type[i]) == int(mujoco.mjtJoint.mjJNT_FREE)
        ]
        self._limits = self._read_limits()

    def _read_limits(self) -> Dict[int, tuple[float, float]]:
        limits: Dict[int, tuple[float, float]] = {}
        for motor_index, joint_id in zip(self.joints, self._joint_ids):
            limited = bool(self.model.jnt_actfrclimited[joint_id])
            if limited:
                lo, hi = self.model.jnt_actfrcrange[joint_id]
                limits[motor_index] = (
                    float(lo) * self.torque_fraction,
                    float(hi) * self.torque_fraction,
                )
            else:
                limits[motor_index] = (-np.inf, np.inf)
        return limits

    def torques(self, measured_q: Sequence[float]) -> Dict[int, float]:
        """Return ``{motor_index: torque}`` for the configured arm joints."""
        q = np.asarray(measured_q, dtype=float).reshape(-1)
        if q.size < len(_BODY_JOINT_NAMES):
            raise ValueError(
                f"expected at least {len(_BODY_JOINT_NAMES)} joint values, got {q.size}"
            )
        m, d = self.model, self.data
        d.qpos[:] = 0.0
        # A free joint has qpos = (pos, quat wxyz).  Leave translation at zero,
        # orientation upright.
        for joint_id in self._free_joints:
            adr = int(m.jnt_qposadr[joint_id])
            d.qpos[adr:adr + 7] = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        for name, value in zip(_BODY_JOINT_NAMES, q[:len(_BODY_JOINT_NAMES)]):
            joint_id = self._name_to_joint.get(name)
            if joint_id is not None:
                d.qpos[int(m.jnt_qposadr[joint_id])] = float(value)
        d.qvel[:] = 0.0
        d.qacc[:] = 0.0
        # Fast inverse dynamics: no contacts, no actuators, no forward step.
        self.mujoco.mj_kinematics(m, d)
        self.mujoco.mj_comPos(m, d)
        self.mujoco.mj_rne(m, d, 1, d.qfrc_bias)
        result: Dict[int, float] = {}
        for motor_index, joint_id in zip(self.joints, self._joint_ids):
            dof = int(m.jnt_dofadr[joint_id])
            value = float(d.qfrc_bias[dof])
            lo, hi = self._limits[motor_index]
            result[motor_index] = float(min(max(value, lo), hi))
        return result


_BODY_JOINT_NAMES = (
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
