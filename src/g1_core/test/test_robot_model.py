"""Single-source model tables and compatibility with existing consumers."""

from __future__ import annotations

from g1_core import robot_model as rm


def test_motor_order_is_complete_and_unique():
    assert len(rm.URDF_JOINT_NAMES) == rm.NUM_G1_MOTORS == 29
    assert len(set(rm.URDF_JOINT_NAMES)) == 29
    assert rm.URDF_JOINT_NAMES[0] == "left_hip_pitch_joint"
    assert rm.URDF_JOINT_NAMES[12] == "waist_yaw_joint"
    assert rm.URDF_JOINT_NAMES[-1] == "right_wrist_yaw_joint"


def test_arm_sdk_sets_match_the_29_and_23_dof_variants():
    assert rm.arm_sdk_joints(29) == rm.ARM_SDK_JOINTS_29
    assert rm.arm_sdk_joints(23) == rm.ARM_SDK_JOINTS_23
    assert rm.ARM_SDK_JOINTS_29 == tuple(range(12, 29))
    assert len(rm.ARM_SDK_JOINTS_23) == 11
    assert set(rm.ARM_SDK_JOINTS_23) < set(rm.ARM_SDK_JOINTS_29)


def test_gains_limits_and_hand_tables_cover_the_declared_joints():
    assert set(rm.GAIN_TABLE) == set(rm.ARM_SDK_JOINTS_29)
    assert set(rm.JOINT_LIMITS) == set(rm.ARM_SDK_JOINTS_29)
    assert set(rm.BODY_JOINT_LIMITS) == set(range(rm.NUM_G1_MOTORS))
    for low, high in rm.BODY_JOINT_LIMITS.values():
        assert low < high
    assert len(rm.HAND_JOINT_NAMES) == 14
    assert rm.LEFT_HAND_JOINTS[0] == "left_hand_thumb_0_joint"
    assert rm.RIGHT_HAND_JOINTS[-1] == "right_hand_index_1_joint"
    assert len(rm.FULL_STATE_JOINT_NAMES) == 43
    assert len(set(rm.FULL_STATE_JOINT_NAMES)) == 43


def test_existing_consumers_reuse_the_same_tables():
    from g1_moveit import hand_bridge, live_plan, state_bridge, trajectory
    from g1_teleop import core as teleop

    assert trajectory.URDF_JOINT_NAMES is rm.URDF_JOINT_NAMES
    assert trajectory.JOINT_LIMITS == rm.JOINT_LIMITS
    assert state_bridge.URDF_JOINT_NAMES is rm.URDF_JOINT_NAMES
    assert live_plan.FINGER_NAMES is rm.FINGER_NAMES
    assert hand_bridge.JOINT_NAMES["left"] == rm.LEFT_HAND_JOINTS
    assert tuple(j.urdf_name for j in teleop.JOINTS) == rm.URDF_JOINT_NAMES
    assert all(
        (joint.lower, joint.upper) == rm.BODY_JOINT_LIMITS[joint.index]
        for joint in teleop.JOINTS
    )


def test_agent_joint_order_comes_from_the_same_source():
    from g1_agent.world.joints import BODY_JOINT_NAMES

    assert BODY_JOINT_NAMES is rm.URDF_JOINT_NAMES
