"""Pure tests for the live per-segment grasp recipe."""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from g1_moveit import live_plan as lp
from g1_moveit.hand_bridge import CLOSED
from g1_moveit.plan_validation import SegmentLimits, validate_arm_segment

ARM = list(lp.RIGHT_ARM_JOINTS)


def _q(offset: float):
    return [offset + 0.01 * i for i in range(len(ARM))]


def _segment(start, end, duration=1.0):
    return [
        {"t": 0.0, "q": list(start)},
        {"t": duration, "q": list(end)},
    ]


def _plan():
    q0, q1, q2, qg = _q(0.0), _q(0.1), _q(0.2), _q(0.3)
    hand = list(CLOSED["right"])
    start_names = (
        list(lp.URDF_JOINT_NAMES)
        + list(lp.LEFT_HAND_JOINTS)
        + list(lp.RIGHT_HAND_JOINTS)
    )
    body_positions = [0.0] * len(lp.URDF_JOINT_NAMES)
    for name, value in zip(ARM, q0):
        body_positions[lp.URDF_JOINT_NAMES.index(name)] = value
    left_hand_positions = [0.0] * len(lp.LEFT_HAND_JOINTS)
    return {
        "target": {
            "q_pre": q2,
            "q_g": qg,
            "grasp_link_position_pelvis": [0.4, -0.05, 0.07],
            "grasp_link_orientation_xyzw": [0.0, 0.866, 0.0, 0.5],
        },
        "hand": {"approach": "right closed", "descent": "right open"},
        "hand_actions": [
            {"after": "approach_closed", "side": "right", "action": "open"},
            {"after": "descend_open", "side": "right", "action": "close"},
        ],
        "stages": [
            {
                "name": "approach_closed",
                "segments": [
                    {"name": "a1", "points": _segment(q0, q1)},
                    {"name": "a2", "points": _segment(q1, q2)},
                ],
            },
            {
                "name": "descend_open",
                "segments": [
                    {"name": "d1", "points": _segment(q2, qg)},
                ],
            },
        ],
        "start_state": {
            "joint_names": start_names,
            "positions": body_positions + left_hand_positions + hand,
        },
    }


def test_extract_uses_ik_pre_grasp_as_final_checkpoint():
    recipe = lp.extract_recipe(_plan())
    assert len(recipe["approach_checkpoints"]) == 2
    assert recipe["approach_checkpoints"][0] == _q(0.1)
    assert recipe["approach_checkpoints"][-1] == _q(0.2)
    assert recipe["forward_stage_checkpoints"] == []
    assert recipe["forward_stage_labels"] == []
    assert recipe["q_pre"] == _q(0.2)
    assert recipe["q_g"] == _q(0.3)
    assert recipe["approach_hand_q"] == pytest.approx(list(CLOSED["right"]))
    assert recipe["closed_hand_q"] == pytest.approx(list(CLOSED["right"]))
    assert recipe["grasp_position"] == [0.4, -0.05, 0.07]


def test_extract_keeps_forward_stage_poses_on_the_saved_path():
    plan = _plan()
    q_stage = _q(0.1)
    plan["target"]["forward_stage_q"] = [q_stage]
    plan["target"]["forward_stage_labels"] = ["1/4 wind-up: elbow up, hand at hip"]
    recipe = lp.extract_recipe(plan)
    # The full saved checkpoint list is unchanged; the staging pose is also
    # exposed as an optional coarse checkpoint with its operator label.
    assert recipe["approach_checkpoints"] == [_q(0.1), _q(0.2)]
    assert recipe["forward_stage_checkpoints"] == [q_stage]
    assert recipe["forward_stage_labels"] == [
        "1/4 wind-up: elbow up, hand at hip"
    ]


def test_extract_rejects_a_forward_stage_pose_off_the_saved_path():
    plan = _plan()
    plan["target"]["forward_stage_q"] = [_q(0.5)]
    plan["target"]["forward_stage_labels"] = ["off-path stage"]
    with pytest.raises(lp.RecipeError, match="off the saved approach path"):
        lp.extract_recipe(plan)


def test_extract_rejects_mismatched_forward_stage_labels_and_shapes():
    plan = _plan()
    plan["target"]["forward_stage_q"] = [_q(0.1)]
    plan["target"]["forward_stage_labels"] = ["one", "two"]
    with pytest.raises(lp.RecipeError, match="forward_stage_labels"):
        lp.extract_recipe(plan)
    plan = _plan()
    plan["target"]["forward_stage_q"] = [[0.1, 0.2]]
    plan["target"]["forward_stage_labels"] = ["bad shape"]
    with pytest.raises(lp.RecipeError, match="forward_stage_q\\[0\\]"):
        lp.extract_recipe(plan)


def test_extract_returns_retract_then_forward_descent_offset():
    plan = _plan()
    plan["target"]["descent_retract_x_m"] = 0.04
    recipe = lp.extract_recipe(plan)
    assert recipe["descent_retract_x_m"] == pytest.approx(0.04)
    # Old plans without the field keep the previous single-phase descent.
    assert lp.extract_recipe(_plan())["descent_retract_x_m"] == 0.0
    plan["target"]["descent_retract_x_m"] = 0.2
    with pytest.raises(lp.RecipeError, match="descent_retract_x_m"):
        lp.extract_recipe(plan)


def test_extract_returns_low_side_approach_recipe():
    plan = _plan()
    target = plan["target"]
    target["side_approach"] = True
    target["side_approach_right_m"] = 0.14
    target["side_approach_up_m"] = 0.14
    target["side_approach_low_up_m"] = 0.03
    target["side_approach_side_low_position_pelvis"] = [
        0.4, -0.05 - 0.14, 0.07 + 0.03,
    ]
    recipe = lp.extract_recipe(plan)
    assert recipe["side_approach"] is True
    assert recipe["side_approach_right_m"] == pytest.approx(0.14)
    assert recipe["side_approach_low_up_m"] == pytest.approx(0.03)
    assert recipe["side_approach_side_low_position_pelvis"] == pytest.approx(
        [0.4, -0.19, 0.10]
    )
    # Old plans keep the side mode off.
    assert lp.extract_recipe(_plan())["side_approach"] is False


def test_extract_rejects_invalid_low_side_approach():
    plan = _plan()
    target = plan["target"]
    target["side_approach"] = True
    target["side_approach_right_m"] = 0.14
    target["side_approach_up_m"] = 0.14
    target["side_approach_low_up_m"] = 0.03
    target["side_approach_side_low_position_pelvis"] = [0.4, -0.19, 0.10]
    target["descent_retract_x_m"] = 0.04
    with pytest.raises(lp.RecipeError, match="mutually exclusive"):
        lp.extract_recipe(plan)

    plan = _plan()
    target = plan["target"]
    target["side_approach"] = True
    target["side_approach_right_m"] = 0.14
    target["side_approach_up_m"] = 0.14
    target["side_approach_low_up_m"] = 0.03
    target["side_approach_side_low_position_pelvis"] = [0.4, -0.15, 0.10]
    with pytest.raises(lp.RecipeError, match="does not match"):
        lp.extract_recipe(plan)


def test_extract_rejects_unexpected_stage():
    plan = _plan()
    plan["stages"].append({"name": "lift", "segments": []})
    with pytest.raises(lp.RecipeError, match="exactly two stages"):
        lp.extract_recipe(plan)


def test_extract_rejects_missing_or_wrong_hand_action():
    plan = _plan()
    plan["hand_actions"] = [plan["hand_actions"][0]]
    with pytest.raises(lp.RecipeError, match="exactly the open and close"):
        lp.extract_recipe(plan)

    plan = _plan()
    plan["hand_actions"][1]["action"] = "open"
    with pytest.raises(lp.RecipeError, match="close"):
        lp.extract_recipe(plan)


def test_extract_rejects_mismatched_checkpoints():
    plan = _plan()
    plan["target"]["q_pre"] = _q(0.25)
    with pytest.raises(lp.RecipeError, match="does not match target.q_pre"):
        lp.extract_recipe(plan)


def test_extract_rejects_non_contiguous_stage():
    plan = _plan()
    plan["stages"][0]["segments"][1]["points"][0]["q"] = _q(0.16)
    with pytest.raises(lp.RecipeError, match="previous segment's endpoint"):
        lp.extract_recipe(plan)


def test_split_stage_limits_every_waypoint_and_rebases_time():
    points = [
        {"t": 0.0, "q": [0.0, 0.0]},
        {"t": 1.0, "q": [0.2, 0.0]},
        {"t": 2.0, "q": [0.4, 0.0]},
        {"t": 3.0, "q": [0.5, 0.1]},
    ]
    pieces = lp.split_stage(
        "test", points, ["a", "b"], max_excursion=0.25, max_duration=10.0
    )
    assert [piece["duration_s"] for piece in pieces] == [1.0, 1.0, 1.0]
    assert [piece["start_q"] for piece in pieces] == [
        [0.0, 0.0], [0.2, 0.0], [0.4, 0.0]
    ]
    assert pieces[0]["points"][0]["t"] == 0.0
    assert max(p["validation"]["max_excursion_rad"] for p in pieces) <= 0.25


def test_split_stage_rejects_one_big_step():
    points = [
        {"t": 0.0, "q": [0.0]},
        {"t": 1.0, "q": [0.5]},
    ]
    with pytest.raises(lp.RecipeError, match="one waypoint step"):
        lp.split_stage("test", points, ["a"], max_excursion=0.45,
                       max_duration=8.0)


def _trajectory_message(points, joint_names):
    return SimpleNamespace(
        joint_names=list(joint_names),
        points=[
            SimpleNamespace(
                positions=[float(v) for v in point["q"]],
                time_from_start=SimpleNamespace(
                    sec=int(point["t"]),
                    nanosec=int(round((point["t"] - int(point["t"])) * 1e9)),
                ),
            )
            for point in points
        ],
    )


def test_split_stage_pieces_pass_the_strict_executor_limit():
    """A near-limit waypoint must not slip through the splitter and fail later."""
    limit = 0.45
    joint = ARM[0]
    # 0.4500000004 rad is inside the old +1e-9 splitter slack, but
    # validate_arm_segment rejects anything strictly over 0.45 rad.
    points = [
        {"t": 0.0, "q": [0.0]},
        {"t": 1.0, "q": [0.2]},
        {"t": 2.0, "q": [limit + 4e-10]},
        {"t": 3.0, "q": [0.4]},
    ]
    pieces = lp.split_stage(
        "test", points, [joint], max_excursion=limit, max_duration=8.0
    )
    assert max(piece["validation"]["max_excursion_rad"] for piece in pieces) <= limit
    limits = SegmentLimits(
        max_velocity_rad_s=0.6,
        max_duration_s=8.0,
        start_tolerance_rad=0.05,
        max_excursion_rad=limit,
    )
    for piece in pieces:
        msg = _trajectory_message(piece["points"], [joint])
        # In the live runner the segment starts from the measured pose it was
        # planned from; the piece's first waypoint is that measured pose.
        measured = {joint: float(piece["points"][0]["q"][0])}
        validate_arm_segment(
            msg, measured, limits, label="piece",
            excursion_reference="start",
        )


def test_split_stage_keeps_an_exact_limit_waypoint():
    limit = 0.45
    joint = ARM[0]
    points = [
        {"t": 0.0, "q": [0.0]},
        {"t": 1.0, "q": [limit]},
        {"t": 2.0, "q": [limit + 0.1]},
    ]
    pieces = lp.split_stage(
        "test", points, [joint], max_excursion=limit, max_duration=8.0
    )
    assert [len(piece["points"]) for piece in pieces] == [2, 2]
    assert pieces[0]["validation"]["max_excursion_rad"] == pytest.approx(limit)


def test_real_staged_fixture_extracts():
    path = Path(__file__).resolve().parents[3] / "tools" / "fixtures" / \
        "moveit_plan_staged.json"
    plan = json.loads(path.read_text())
    recipe = lp.extract_recipe(plan)
    assert len(recipe["approach_checkpoints"]) == len(
        plan["stages"][0]["segments"]
    )
    assert len(recipe["approach_hand_q"]) == 7
    assert len(recipe["q_pre"]) == 7
    assert len(recipe["q_g"]) == 7
    assert len(recipe["forward_stage_checkpoints"]) == 3
    assert len(recipe["forward_stage_labels"]) == 3
    saved = recipe["approach_checkpoints"]
    for stage_q in recipe["forward_stage_checkpoints"]:
        assert min(
            lp.max_abs_difference(stage_q, checkpoint)
            for checkpoint in saved
        ) <= 0.05 + 1e-9
    # The current fixture uses the closed-hand approach and open-hand descent.
    assert "closed" in plan["hand"]["approach"]
    assert "open" in plan["hand"]["descent"]


def test_message_points_reorders_joints_and_reads_times():
    trajectory = SimpleNamespace(
        joint_names=["b", "a"],
        points=[
            SimpleNamespace(
                positions=[2.0, 1.0],
                time_from_start=SimpleNamespace(sec=0, nanosec=0),
            ),
            SimpleNamespace(
                positions=[3.0, 1.5],
                time_from_start=SimpleNamespace(sec=1, nanosec=500_000_000),
            ),
        ],
    )
    points = lp.message_points(trajectory, ["a", "b"])
    assert [p["t"] for p in points] == [0.0, 1.5]
    assert [p["q"] for p in points] == [[1.0, 2.0], [1.5, 3.0]]
    with pytest.raises(lp.RecipeError, match="planned joints"):
        lp.message_points(trajectory, ["a"])


def test_merged_scene_uses_live_table_and_bottle_xy():
    scene = {
        "table": {
            "plane_normal": [0.0, 0.0, 1.0],
            "plane_offset": -0.05,
            "x_min": 0.2, "x_max": 1.2, "y_min": -1.0, "y_max": 1.0,
        },
        "bottle": {
            "axis_base_xy": [0.4, 0.0],
            "body_radius_m": 0.033,
            "body_top_h_m": 0.115,
            "neck_radius_m": 0.0145,
            "shoulder_top_h_m": 0.135,
            "cap_top_h_m": 0.18,
        },
    }
    live = {
        "ok": True,
        "table": {
            "plane_normal": [0.01, 0.0, 0.99995],
            "plane_offset": -0.048,
        },
        "bottle": {"axis_base_xy": [0.405, 0.002]},
    }
    merged = lp.merged_scene(scene, live)
    assert merged["table"]["plane_normal"] == [0.01, 0.0, 0.99995]
    assert merged["table"]["plane_offset"] == -0.048
    assert merged["table"]["x_max"] == 1.2
    assert merged["bottle"]["axis_base_xy"] == [0.405, 0.002]
    assert merged["bottle"]["cap_top_h_m"] == 0.18
    # the source plan scene must not be mutated
    assert scene["table"]["plane_offset"] == -0.05


def _correction_scenes():
    plan_scene = {
        "table": {
            "plane_normal": [0.0, 0.0, 1.0],
            "plane_offset": -0.05,
            "x_min": 0.2, "x_max": 1.2, "y_min": -1.0, "y_max": 1.0,
        },
        "bottle": {"axis_base_xy": [0.4, 0.0]},
    }
    return plan_scene


def test_corrected_descent_target_follows_live_bottle_and_table_height():
    plan_scene = _correction_scenes()
    theta = math.radians(1.0)
    live_scene = {
        "table": {
            "plane_normal": [math.sin(theta), 0.0, math.cos(theta)],
            "plane_offset": -0.05,
        },
        "bottle": {"axis_base_xy": [0.412, 0.0]},
    }
    target = [0.36, -0.045, 0.05]
    out = lp.corrected_descent_target(plan_scene, live_scene, target)
    live_table_z = (-0.05 - math.sin(theta) * 0.412) / math.cos(theta)
    assert out["position"][0] == pytest.approx(0.372)
    assert out["position"][1] == pytest.approx(-0.045)
    assert out["position"][2] == pytest.approx(live_table_z + 0.1)
    assert out["xy_correction_m"] == pytest.approx(0.012)
    assert out["table_angle_deg"] == pytest.approx(1.0)
    assert out["target_height_above_table_m"] == pytest.approx(0.1)


def test_corrected_descent_target_fails_closed_beyond_bounds():
    plan_scene = _correction_scenes()
    with pytest.raises(lp.RecipeError, match="live bottle offset"):
        lp.corrected_descent_target(
            plan_scene,
            {
                "table": {"plane_normal": [0, 0, 1], "plane_offset": -0.05},
                "bottle": {"axis_base_xy": [0.421, 0.0]},
            },
            [0.36, -0.045, 0.05],
        )
    theta = math.radians(2.5)
    with pytest.raises(lp.RecipeError, match="live table tilt"):
        lp.corrected_descent_target(
            plan_scene,
            {
                "table": {
                    "plane_normal": [math.sin(theta), 0.0, math.cos(theta)],
                    "plane_offset": -0.05,
                },
                "bottle": {"axis_base_xy": [0.4, 0.0]},
            },
            [0.36, -0.045, 0.05],
        )
    with pytest.raises(lp.RecipeError, match="live table height"):
        lp.corrected_descent_target(
            plan_scene,
            {
                "table": {"plane_normal": [0, 0, 1], "plane_offset": -0.015},
                "bottle": {"axis_base_xy": [0.4, 0.0]},
            },
            [0.36, -0.045, 0.05],
        )
