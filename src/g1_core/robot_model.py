"""Single source of truth for Unitree G1 motor, joint and hand metadata.

Before this module existed, the 29-joint motor order appeared in at least
five files (trajectory, state bridge, gravity, teleop, agent).  A mismatch
between those tables is a real-robot hazard: it silently maps a command to a
different joint.  Everything here is pure data and importable without ROS.

The ``URDF_JOINT_NAMES`` order is also the order of ``LowCmd``/``LowState``
``motor_cmd`` slots (29 DoF variant) and of the 29 body entries in the saved
pose fixture.
"""

from __future__ import annotations

from typing import Dict, Tuple

NUM_G1_MOTORS = 29
MOTOR_ARRAY_SIZE = 35
WEIGHT_INDEX = 29  # motor_cmd[29].q carries the arm_sdk hand-over weight

# The 29-DoF G1 motor order, as used by unitree_hg/LowCmd and /LowState.
URDF_JOINT_NAMES: Tuple[str, ...] = (
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
)
assert len(URDF_JOINT_NAMES) == NUM_G1_MOTORS

# Motor slots in each planning/control group.
WAIST_JOINTS: Tuple[int, ...] = tuple(range(12, 15))
LEFT_ARM_JOINTS: Tuple[int, ...] = tuple(range(15, 22))
RIGHT_ARM_JOINTS: Tuple[int, ...] = tuple(range(22, 29))
BOTH_ARMS: Tuple[int, ...] = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS

# Arm joints driven through /arm_sdk, per DoF variant.  Waist is included:
# the arm SDK owns 12-14 as well, and MoveIt plans the waist as part of the
# chain.  A 23-DoF G1 has no waist roll/pitch and no wrist pitch/yaw.
ARM_SDK_JOINTS_29: Tuple[int, ...] = WAIST_JOINTS + BOTH_ARMS
ARM_SDK_JOINTS_23: Tuple[int, ...] = (
    (12,) + tuple(range(15, 20)) + tuple(range(22, 27))
)

# Body indices present on the 23 and 29 DoF variants (used by the state bridge).
DOF_23_INDICES: Tuple[int, ...] = (
    tuple(range(0, 13)) + tuple(range(15, 20))
    + tuple(range(22, 27))
)
DOF_29_INDICES: Tuple[int, ...] = tuple(range(0, NUM_G1_MOTORS))


def arm_sdk_joints(dof: int = NUM_G1_MOTORS) -> Tuple[int, ...]:
    if dof == 23:
        return ARM_SDK_JOINTS_23
    if dof == 29:
        return ARM_SDK_JOINTS_29
    raise ValueError(f"dof must be 23 or 29, got {dof!r}")


# Arm gains from the reference arm_sdk example.  Do NOT raise these to stiffen
# tracking: kp=150/kd=3 was tried on 2026-12-14 to kill the ~0.17 rad gravity
# droop at full reach; the arm oscillated violently.  Gravity droop is handled
# by feed-forward torque, never by gain.
GAIN_TABLE: Dict[int, Tuple[float, float]] = {
    15: (60.0, 1.5), 16: (60.0, 1.5), 17: (60.0, 1.5), 18: (60.0, 1.5),
    19: (60.0, 1.5), 20: (60.0, 1.5), 21: (60.0, 1.5),
    22: (60.0, 1.5), 23: (60.0, 1.5), 24: (60.0, 1.5), 25: (60.0, 1.5),
    26: (60.0, 1.5), 27: (60.0, 1.5), 28: (60.0, 1.5),
    # Waist holds more of the body up, so it gets 4x the gains.
    12: (240.0, 6.0), 13: (240.0, 6.0), 14: (240.0, 6.0),
}

# Joint limits in motor order.  The arm-sdk subset is exposed separately as
# ``JOINT_LIMITS`` for the code paths that only address arm/waist joints.
# These values match the 29-DoF URDF; test_integration/model tests guard them.
BODY_JOINT_LIMITS: Dict[int, Tuple[float, float]] = {
    0: (-2.5307, 2.8798),
    1: (-0.5236, 2.9671),
    2: (-2.7576, 2.7576),
    3: (-0.087267, 2.8798),
    4: (-0.87267, 0.5236),
    5: (-0.2618, 0.2618),
    6: (-2.5307, 2.8798),
    7: (-2.9671, 0.5236),
    8: (-2.7576, 2.7576),
    9: (-0.087267, 2.8798),
    10: (-0.87267, 0.5236),
    11: (-0.2618, 0.2618),
    12: (-2.618, 2.618),
    13: (-0.52, 0.52),
    14: (-0.52, 0.52),
    15: (-3.0892, 2.6704),
    16: (-1.5882, 2.2515),
    17: (-2.618, 2.618),
    18: (-1.0472, 2.0944),
    19: (-1.972222054, 1.972222054),
    20: (-1.614429558, 1.614429558),
    21: (-1.614429558, 1.614429558),
    22: (-3.0892, 2.6704),
    23: (-2.2515, 1.5882),
    24: (-2.618, 2.618),
    25: (-1.0472, 2.0944),
    26: (-1.972222054, 1.972222054),
    27: (-1.614429558, 1.614429558),
    28: (-1.614429558, 1.614429558),
}

# Compatibility view used by trajectory/execute_plan: only the /arm_sdk joints.
JOINT_LIMITS: Dict[int, Tuple[float, float]] = {
    index: BODY_JOINT_LIMITS[index] for index in ARM_SDK_JOINTS_29
}

# Effort limits from config/joint_limits.yaml for the 14 arm joints.  The
# runtime motion guard applies a configurable fraction of these values.
ARM_EFFORT_LIMIT_NM: Dict[str, float] = {
    "left_shoulder_pitch_joint": 25.0,
    "left_shoulder_roll_joint": 25.0,
    "left_shoulder_yaw_joint": 25.0,
    "left_elbow_joint": 25.0,
    "left_wrist_roll_joint": 25.0,
    "left_wrist_pitch_joint": 5.0,
    "left_wrist_yaw_joint": 5.0,
    "right_shoulder_pitch_joint": 25.0,
    "right_shoulder_roll_joint": 25.0,
    "right_shoulder_yaw_joint": 25.0,
    "right_elbow_joint": 25.0,
    "right_wrist_roll_joint": 25.0,
    "right_wrist_pitch_joint": 5.0,
    "right_wrist_yaw_joint": 5.0,
}

# Dex3-1 finger order used by hand_bridge and the 43-joint start_state.
FINGER_NAMES: Tuple[str, ...] = (
    "thumb_0",
    "thumb_1",
    "thumb_2",
    "middle_0",
    "middle_1",
    "index_0",
    "index_1",
)
LEFT_HAND_JOINTS: Tuple[str, ...] = tuple(
    f"left_hand_{name}_joint" for name in FINGER_NAMES
)
RIGHT_HAND_JOINTS: Tuple[str, ...] = tuple(
    f"right_hand_{name}_joint" for name in FINGER_NAMES
)
HAND_JOINT_NAMES: Tuple[str, ...] = LEFT_HAND_JOINTS + RIGHT_HAND_JOINTS

#: The 43-joint state carried in a staged plan's ``start_state``.
FULL_STATE_JOINT_NAMES: Tuple[str, ...] = URDF_JOINT_NAMES + HAND_JOINT_NAMES

# Rest pose of the built-in standing controller for the arm-sdk joints,
# measured on 2026-12-17 after a reboot.  A fresh /arm_sdk stack must start
# from this pose: with weight 0 the built-in controller owns the arms and its
# target is this rest pose (docs/incidents.md I-23).  This is a hardware fact,
# not a tunable safety threshold.
HANDOVER_REST_Q: Dict[int, float] = {
    12: 0.00039, 13: -0.0005, 14: -0.0339,
    15: 0.29086, 16: 0.20498, 17: -0.02574, 18: 0.98599,
    19: 0.06331, 20: 0.05152, 21: 0.00682,
    22: 0.29013, 23: -0.20965, 24: 0.03082, 25: 0.98375,
    26: -0.10617, 27: 0.04828, 28: -0.00131,
}

# Gravity feed-forward applies to both arms by default.
DEFAULT_GRAVITY_JOINTS: Tuple[int, ...] = BOTH_ARMS
# Optional extension for the torso: the waist position controller (kp=240)
# still sags under the arm's reaction torque.  Feeding the model gravity
# torque into the waist joints (indices 12-14) reduces that deflection without
# raising any gain.  Enabled explicitly with gravity_waist:=true / --gravity-waist.
GRAVITY_JOINTS_WITH_WAIST: Tuple[int, ...] = WAIST_JOINTS + BOTH_ARMS
