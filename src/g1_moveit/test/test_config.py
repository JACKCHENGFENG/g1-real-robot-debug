"""Consistency tests for the non-code artefacts in this directory.

Launch files, ``controllers.yaml``, ``g1.rviz`` and the URDF all describe the
same robot. These tests keep the five descriptions from drifting apart -- the
classic failure mode where MoveIt2 plans for a joint the bridge never publishes.
"""

from __future__ import annotations

import ast
import importlib.util
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from g1_moveit import model
from g1_moveit import state_bridge as bridge
from g1_moveit import trajectory as tj

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / "config"
LAUNCH = PKG / "launch"
RVIZ = PKG / "rviz"
WORKSPACE = PKG.parents[1]
#: The robot has Dex3-1 hands, so tests must read the same URDF the launch
#: files load. ``g1_29dof_rev_1_0.urdf`` is the handless variant and no longer
#: describes this machine.
URDF = WORKSPACE / "third_party/unitree_ros/robots/g1_description" / model.HAND_URDF

FINGER_JOINTS = {
    f"{side}_hand_{n}_joint"
    for side in ("left", "right")
    for n in ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")
}

_DESCRIPTION: ET.Element | None = None


def description_root() -> ET.Element:
    """The URDF as MoveIt2 sees it: meshes resolved, grasp links added."""
    global _DESCRIPTION
    if _DESCRIPTION is None:
        _DESCRIPTION = ET.fromstring(model.load_robot_description(URDF))
    return _DESCRIPTION


def _load_module(filename: str):
    """Import a launch file, whose name contains dots, from its path."""
    path = LAUNCH / filename
    spec = importlib.util.spec_from_file_location(filename.replace(".py", "").replace(".", "_"), path)
    assert spec and spec.loader
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# --------------------------------------------------------------------------
# controllers.yaml
# --------------------------------------------------------------------------

@pytest.fixture(scope="module")
def controllers():
    return yaml.safe_load((CONFIG / "controllers.yaml").read_text(encoding="utf-8"))


def test_controllers_yaml_has_the_expected_structure(controllers):
    assert "controller_manager" in controllers
    ros_params = controllers["controller_manager"]["ros__parameters"]
    assert ros_params["update_rate"] == 500
    assert ros_params["joint_state_broadcaster"]["type"].endswith("JointStateBroadcaster")
    assert ros_params["g1_arm_controller"]["type"].endswith("JointTrajectoryController")


def test_broadcaster_lists_all_29_joints(controllers):
    joints = controllers["joint_state_broadcaster"]["ros__parameters"]["joints"]
    assert joints == list(bridge.URDF_JOINT_NAMES)


def test_arm_controller_lists_exactly_the_arm_sdk_joints(controllers):
    joints = controllers["g1_arm_controller"]["ros__parameters"]["joints"]
    expected = [tj.URDF_JOINT_NAMES[i] for i in tj.arm_sdk_joints(29)]
    assert joints == expected


def test_arm_controller_uses_position_command_interface(controllers):
    params = controllers["g1_arm_controller"]["ros__parameters"]
    assert params["command_interfaces"] == ["position"]
    assert "position" in params["state_interfaces"]


# --------------------------------------------------------------------------
# Launch files
# --------------------------------------------------------------------------

@pytest.mark.parametrize("filename", ["g1.launch.py", "g1_real.launch.py"])
def test_launch_file_is_valid_python(filename):
    source = (LAUNCH / filename).read_text(encoding="utf-8")
    ast.parse(source)  # raises on a syntax error
    assert "def generate_launch_description" in source


@pytest.mark.parametrize("filename", ["g1.launch.py", "g1_real.launch.py"])
def test_launch_file_declares_the_core_arguments(filename):
    tree = ast.parse((LAUNCH / filename).read_text(encoding="utf-8"))
    source = (LAUNCH / filename).read_text(encoding="utf-8")
    for name in ("dof", "domain_id", "interface", "urdf", "rviz"):
        assert f'"{name}"' in source, f"{filename} does not declare {name}"
    assert isinstance(tree, ast.Module)


def test_all_launches_expose_the_staged_close_argument():
    """I-64: every launch declares hand_close_thumb_delay and forwards it."""
    for name in ("g1.launch.py", "g1_moveit.launch.py", "g1_real.launch.py"):
        module = _load_module(name)
        declared = {entry[0]: entry for entry in module.LAUNCH_ARGS}
        assert "hand_close_thumb_delay" in declared, name
        assert declared["hand_close_thumb_delay"][1] == "0.0"
        text = (LAUNCH / name).read_text(encoding="utf-8")
        assert "hand_close_thumb_delay" in text
        if name != "g1_moveit.launch.py":
            assert "close_thumb_delay:=" in text, f"{name} drops the hand param"


def test_launch_files_start_the_same_scripts():
    for filename in ("g1.launch.py", "g1_real.launch.py"):
        source = (LAUNCH / filename).read_text(encoding="utf-8")
        assert "state_bridge" in source
        assert "trajectory" in source


def test_sim_launch_uses_loopback_and_real_launch_uses_ethernet():
    sim = (LAUNCH / "g1.launch.py").read_text(encoding="utf-8")
    real = (LAUNCH / "g1_real.launch.py").read_text(encoding="utf-8")
    assert '"interface", "lo"' in sim
    assert '"interface", "eth0"' in real
    assert '"domain_id", "1"' in sim
    assert '"domain_id", "0"' in real


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_sim_launch_rewrites_mesh_paths():
    module = _load_module("g1.launch.py")
    xml = module.load_robot_description(URDF)
    root = ET.fromstring(xml)
    meshes = list(root.iter("mesh"))
    assert meshes, "no meshes in the URDF"
    assert all(m.get("filename", "").startswith("file://") for m in meshes)


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_real_launch_rewrites_mesh_paths():
    module = _load_module("g1_real.launch.py")
    root = ET.fromstring(module.load_robot_description(URDF))
    assert all(m.get("filename", "").startswith("file://") for m in root.iter("mesh"))


@pytest.mark.parametrize("filename", ["g1.launch.py", "g1_real.launch.py"])
def test_launch_missing_urdf_is_reported(filename):
    module = _load_module(filename)
    with pytest.raises(FileNotFoundError):
        module.load_robot_description(CONFIG / "does_not_exist.urdf")


# --------------------------------------------------------------------------
# RViz
# --------------------------------------------------------------------------

@pytest.fixture(scope="module")
def rviz_config():
    return yaml.safe_load((RVIZ / "g1.rviz").read_text(encoding="utf-8"))


def test_rviz_fixed_frame_is_the_g1_root_link(rviz_config):
    assert rviz_config["Visualization Manager"]["Global Options"]["Fixed Frame"] == "pelvis"


def test_rviz_shows_the_robot_model_from_robot_description(rviz_config):
    displays = rviz_config["Visualization Manager"]["Displays"]
    robot_models = [d for d in displays if d["Class"].endswith("RobotModel")]
    assert len(robot_models) == 1
    topic = robot_models[0]["Description Topic"]
    assert topic["Value"] == "/robot_description"
    assert topic["Durability Policy"] == "Transient Local"


def test_rviz_display_classes_are_unique(rviz_config):
    names = [d["Name"] for d in rviz_config["Visualization Manager"]["Displays"]]
    assert len(names) == len(set(names))


# --------------------------------------------------------------------------
# URDF vs code
# --------------------------------------------------------------------------

@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_every_bridged_joint_exists_in_the_urdf():
    root = ET.parse(URDF).getroot()
    urdf_joints = {j.get("name") for j in root.findall("joint")}
    missing = [n for n in bridge.active_joint_names(29) if n not in urdf_joints]
    assert not missing, f"bridged joints missing from the URDF: {missing}"


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_arm_sdk_joint_limits_match_the_urdf():
    root = ET.parse(URDF).getroot()
    by_name = {j.get("name"): j for j in root.findall("joint")}
    for idx in tj.arm_sdk_joints(29):
        name = tj.URDF_JOINT_NAMES[idx]
        limit = by_name[name].find("limit")
        assert limit is not None, f"{name} has no limit"
        lower, upper = tj.JOINT_LIMITS[idx]
        assert lower == pytest.approx(float(limit.get("lower")), abs=1e-6)
        assert upper == pytest.approx(float(limit.get("upper")), abs=1e-6)


def test_arm_sdk_never_touches_legs():
    for dof in (23, 29):
        assert all(i >= 12 for i in tj.arm_sdk_joints(dof))


# --------------------------------------------------------------------------
# MoveIt 2 configuration (config/)
# --------------------------------------------------------------------------



@pytest.fixture(scope="module")
def srdf_root():
    return ET.parse(CONFIG / "g1.srdf").getroot()


def test_srdf_defines_the_expected_planning_groups(srdf_root):
    groups = {g.get("name") for g in srdf_root.findall("group")}
    assert {"left_arm", "right_arm", "waist", "upper_body"} <= groups


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_srdf_robot_name_matches_the_urdf(srdf_root):
    """MoveIt needs both names to be equal.

    When they differ it logs "Semantic description is not specified for the
    same robot as the URDF" and keeps going, which makes the failure easy to
    miss -- so it is asserted here instead.
    """
    assert srdf_root.get("name") == description_root().get("name")


def test_srdf_upper_body_is_exactly_the_arm_sdk_joint_set(srdf_root):
    """The combined group must match what /arm_sdk is allowed to drive."""
    by_name = {g.get("name"): g for g in srdf_root.findall("group")}

    def expand(name, seen=None):
        seen = seen or set()
        if name in seen:
            return set()
        seen.add(name)
        group = by_name[name]
        joints = {j.get("name") for j in group.findall("joint")}
        for sub in group.findall("group"):
            joints |= expand(sub.get("name"), seen)
        for chain in group.findall("chain"):
            base, tip = chain.get("base_link"), chain.get("tip_link")
            joints |= _chain_joints(base, tip)
        return joints

    expected = {tj.URDF_JOINT_NAMES[i] for i in tj.arm_sdk_joints(29)}
    assert expand("upper_body") == expected


def _chain_joints(base: str, tip: str) -> set:
    """Revolute joints on the URDF path from ``base`` to ``tip``."""
    root = description_root()
    parent_of = {}
    joint_of = {}
    for j in root.findall("joint"):
        child = j.find("child").get("link")
        parent_of[child] = j.find("parent").get("link")
        joint_of[child] = j
    joints, link = set(), tip
    while link != base:
        joint = joint_of[link]
        if joint.get("type") in ("revolute", "continuous", "prismatic"):
            joints.add(joint.get("name"))
        link = parent_of[link]
    return joints


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_srdf_references_only_real_links(srdf_root):
    urdf_links = {link.get("name") for link in description_root().findall("link")}
    referenced = set()
    for chain in srdf_root.findall(".//chain"):
        referenced |= {chain.get("base_link"), chain.get("tip_link")}
    for ee in srdf_root.findall("end_effector"):
        referenced.add(ee.get("parent_link"))
    for pair in srdf_root.findall("disable_collisions"):
        referenced |= {pair.get("link1"), pair.get("link2")}
    missing = referenced - urdf_links
    assert not missing, f"SRDF references unknown links: {sorted(missing)}"


def test_srdf_has_end_effectors_and_a_home_state(srdf_root):
    ees = {e.get("name") for e in srdf_root.findall("end_effector")}
    assert ees == {"left_hand", "right_hand"}
    states = {(s.get("name"), s.get("group")) for s in srdf_root.findall("group_state")}
    assert ("home", "upper_body") in states


def test_srdf_disables_adjacent_collisions(srdf_root):
    pairs = srdf_root.findall("disable_collisions")
    assert len(pairs) > 20  # one per movable joint plus fixed attachments


def test_kinematics_covers_both_arms():
    kin = yaml.safe_load((CONFIG / "kinematics.yaml").read_text(encoding="utf-8"))
    for group in ("left_arm", "right_arm"):
        assert kin[group]["kinematics_solver"].endswith("KDLKinematicsPlugin")


def test_joint_limits_cover_every_motor():
    limits = yaml.safe_load((CONFIG / "joint_limits.yaml").read_text(encoding="utf-8"))
    assert set(limits["joint_limits"]) == set(tj.URDF_JOINT_NAMES) | FINGER_JOINTS
    for name, entry in limits["joint_limits"].items():
        assert entry["has_position_limits"] is True
        assert entry["min_position"] < entry["max_position"]
        assert entry["max_velocity"] > 0.0


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_joint_limits_match_the_urdf():
    """Positions must match the URDF exactly; velocities must be capped BELOW it.

    The URDF velocity is the motor's no-load ceiling (32 rad/s at the elbow).
    Using it directly makes every plan absurdly fast, so joint_limits.yaml
    deliberately lowers it; it must never be raised above the URDF value.
    """
    root = ET.parse(URDF).getroot()
    by_name = {j.get("name"): j for j in root.findall("joint")}
    limits = yaml.safe_load((CONFIG / "joint_limits.yaml").read_text(encoding="utf-8"))
    for name, entry in limits["joint_limits"].items():
        limit = by_name[name].find("limit")
        assert entry["min_position"] == pytest.approx(float(limit.get("lower")), abs=1e-6)
        assert entry["max_position"] == pytest.approx(float(limit.get("upper")), abs=1e-6)
        urdf_velocity = float(limit.get("velocity"))
        assert 0.0 < entry["max_velocity"] <= urdf_velocity, (
            f"{name}: planning velocity {entry['max_velocity']} exceeds the URDF "
            f"ceiling {urdf_velocity}"
        )


# --------------------------------------------------------------------------
# Dex3-1 hands and the grasp frame
# --------------------------------------------------------------------------

@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_the_urdf_models_the_dex3_hands():
    """The robot has Dex3-1 hands; the handless URDF must not come back."""
    root = description_root()
    joints = {j.get("name") for j in root.findall("joint")}
    links = {link.get("name") for link in root.findall("link")}
    assert FINGER_JOINTS <= joints
    assert "left_rubber_hand" not in links


def test_launch_files_load_the_hand_urdf():
    for name in ("g1.launch.py", "g1_moveit.launch.py", "g1_real.launch.py"):
        text = (LAUNCH / name).read_text(encoding="utf-8")
        assert "model.HAND_URDF" in text, f"{name} does not use the hand URDF"
        assert "g1_29dof_rev_1_0.urdf" not in text, f"{name} still hardcodes the rubber-hand URDF"


def test_srdf_has_one_group_per_hand(srdf_root):
    by_name = {g.get("name"): g for g in srdf_root.findall("group")}
    for side in ("left", "right"):
        group = by_name[f"{side}_hand"]
        joints = {j.get("name") for j in group.findall("joint")}
        assert joints == {n for n in FINGER_JOINTS if n.startswith(f"{side}_hand_")}


def test_arm_chains_end_at_the_grasp_link(srdf_root):
    """Pose goals must target the pinch point, not the wrist."""
    tips = {c.get("tip_link") for c in srdf_root.findall(".//chain")}
    assert {model.grasp_link("left"), model.grasp_link("right")} <= tips


@pytest.mark.skipif(not URDF.exists(), reason="g1 URDF not present")
def test_grasp_link_hangs_off_the_palm_at_the_fingertip_centroid():
    joint_of = {j.find("child").get("link"): j for j in description_root().findall("joint")}
    for side in ("left", "right"):
        link = model.grasp_link(side)
        assert link in joint_of, f"{link} missing from the description"
        joint = joint_of[link]
        assert joint.get("type") == "fixed"
        assert joint.find("parent").get("link") == f"{side}_hand_palm_link"
        xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
        # 9 cm out of the palm; the sign of y follows the side.
        assert xyz[0] == pytest.approx(model.GRASP[side][2][0], abs=1e-6)
        assert xyz[1] == pytest.approx(model.GRASP[side][2][1], abs=1e-6)


def test_upper_body_velocities_are_practical():
    """Guards against re-introducing raw URDF motor velocities."""
    limits = yaml.safe_load((CONFIG / "joint_limits.yaml").read_text(encoding="utf-8"))
    arm = [tj.URDF_JOINT_NAMES[i] for i in tj.arm_sdk_joints(29)]
    for name in arm:
        assert limits["joint_limits"][name]["max_velocity"] <= 2.0, (
            f"{name} plans at {limits['joint_limits'][name]['max_velocity']} rad/s; "
            "too fast for the real arm"
        )


def test_moveit_controllers_action_name_matches_the_executor():
    """The action the controller manager calls must be the one we serve."""
    cfg = yaml.safe_load((CONFIG / "moveit_controllers.yaml").read_text(encoding="utf-8"))
    assert cfg["moveit_controller_manager"].endswith("MoveItSimpleControllerManager")
    names = cfg["moveit_simple_controller_manager"]["controller_names"]
    assert names == ["g1_arm_controller"]
    entry = cfg["moveit_simple_controller_manager"]["g1_arm_controller"]
    assert entry["type"] == "FollowJointTrajectory"
    full = f"/{names[0]}/{entry['action_ns']}"
    assert full == tj.DEFAULT_ACTION_NAME


def test_moveit_controllers_joint_list_matches_arm_sdk():
    cfg = yaml.safe_load((CONFIG / "moveit_controllers.yaml").read_text(encoding="utf-8"))
    joints = cfg["moveit_simple_controller_manager"]["g1_arm_controller"]["joints"]
    assert joints == [tj.URDF_JOINT_NAMES[i] for i in tj.arm_sdk_joints(29)]


def test_ompl_request_adapters_is_a_string_not_a_list():
    """Regression: a YAML list here makes move_group abort on startup with
    'parameter ompl.request_adapters has invalid type: expected [string]'."""
    ompl = yaml.safe_load((CONFIG / "ompl_planning.yaml").read_text(encoding="utf-8"))
    assert isinstance(ompl["request_adapters"], str)
    assert isinstance(ompl["planning_plugin"], str)
    assert "FixStartStateCollision" in ompl["request_adapters"]


def test_ompl_configures_every_planning_group():
    ompl = yaml.safe_load((CONFIG / "ompl_planning.yaml").read_text(encoding="utf-8"))
    groups = {g.get("name") for g in ET.parse(CONFIG / "g1.srdf").getroot().findall("group")}
    for group in groups:
        assert group in ompl, f"ompl_planning.yaml has no section for {group}"
        assert ompl[group]["default_planner_config"] in ompl["planner_configs"]
        for planner in ompl[group]["planner_configs"]:
            assert planner in ompl["planner_configs"]


def test_move_group_parameters_are_flat_and_complete():
    module = _load_module("g1_moveit.launch.py")
    params = module.build_move_group_parameters()
    for key in (
        "robot_description",
        "robot_description_semantic",
        "robot_description_kinematics",
        "robot_description_planning",
        "planning_pipelines",
        "ompl",
        "trajectory_execution",
        "moveit_controller_manager",
        "moveit_simple_controller_manager",
    ):
        assert key in params, f"move_group parameter {key} missing"
    # Merged flat: nesting these under a wrapper is a classic move_group no-op.
    assert "moveit_controllers" not in params
    assert params["planning_pipelines"]["pipeline_names"] == ["ompl"]
    assert "<robot" in params["robot_description_semantic"]


def test_moveit_launch_builds_a_description_with_absolute_meshes():
    module = _load_module("g1_moveit.launch.py")
    params = module.build_move_group_parameters()
    mesh_files = [m.get("filename") for m in ET.fromstring(params["robot_description"]).iter("mesh")]
    assert mesh_files and all(f.startswith("file://") for f in mesh_files)


def test_moveit_launch_generates_a_description():
    module = _load_module("g1_moveit.launch.py")
    desc = module.generate_launch_description()
    assert desc is not None


def test_moveit_rviz_selects_a_configured_planning_group():
    rviz = yaml.safe_load((RVIZ / "g1_moveit.rviz").read_text(encoding="utf-8"))
    displays = rviz["Visualization Manager"]["Displays"]
    planning = [d for d in displays if d["Class"].endswith("MotionPlanning")]
    assert len(planning) == 1
    group = planning[0]["Planning Request"]["Planning Group"]
    srdf_groups = {g.get("name") for g in ET.parse(CONFIG / "g1.srdf").getroot().findall("group")}
    assert group in srdf_groups
    # A second robot model would z-fight with the planning display's own.
    assert not [d for d in displays if d["Class"].endswith("RobotModel")]


# --------------------------------------------------------------------------
# Real-robot pose (config/real_pose.yaml)
# --------------------------------------------------------------------------

def _load_real_pose() -> dict:
    text = (CONFIG / "real_pose.yaml").read_text(encoding="utf-8")
    # skip the leading comment block, keep the JSON object
    return json.loads(text[text.index("{"):])


def test_real_pose_file_covers_every_joint():
    data = _load_real_pose()
    assert data["mode_machine"] in (0, 5) or isinstance(data["mode_machine"], int)
    assert data["joint_names"] == list(tj.URDF_JOINT_NAMES)
    assert len(data["positions"]) == len(tj.URDF_JOINT_NAMES)


def test_real_pose_is_within_joint_limits():
    data = _load_real_pose()
    for name, value in zip(data["joint_names"], data["positions"]):
        if name not in tj.JOINT_LIMITS:
            continue
        lo, hi = tj.JOINT_LIMITS[name]
        assert lo <= value <= hi, f"{name}={value} outside [{lo}, {hi}]"


def test_real_home_and_sim_home_are_genuinely_different(srdf_root):
    """Guards the README warning: the MuJoCo keyframes are NOT the robot's pose.

    Comparing the two SRDF states rather than re-importing g1_teleop keeps this
    test inside g1_moveit; `sim_home` is generated from the same values.
    """
    states = {}
    for state in srdf_root.findall("group_state"):
        if state.get("group") != "upper_body":
            continue
        states[state.get("name")] = {
            j.get("name"): float(j.get("value")) for j in state.findall("joint")
        }
    arm = [tj.URDF_JOINT_NAMES[i] for i in tj.arm_sdk_joints(29)]
    worst = max(abs(states["home"][j] - states["sim_home"][j]) for j in arm)
    assert worst > 0.3, (
        f"home and sim_home differ by only {worst:.3f} rad; did one get overwritten?"
    )
    # ...and the elbow specifically, which is the big one.
    assert abs(states["home"]["left_elbow_joint"]
               - states["sim_home"]["left_elbow_joint"]) > 0.5


def test_srdf_home_state_matches_the_measured_robot_pose(srdf_root):
    data = _load_real_pose()
    real = dict(zip(data["joint_names"], data["positions"]))
    home = [s for s in srdf_root.findall("group_state")
            if s.get("name") == "home" and s.get("group") == "upper_body"]
    assert len(home) == 1
    values = {j.get("name"): float(j.get("value")) for j in home[0].findall("joint")}
    for name, value in values.items():
        assert value == pytest.approx(real[name], abs=1e-3), (
            f"{name}: SRDF home {value:+.4f} vs measured {real[name]:+.4f}"
        )


def test_srdf_keeps_a_simulation_home_state(srdf_root):
    names = {(s.get("name"), s.get("group")) for s in srdf_root.findall("group_state")}
    assert ("sim_home", "upper_body") in names
    assert ("home", "upper_body") in names


def test_launches_start_the_hand_bridge():
    """The hands are only usable if the bridge is actually started."""
    for name in ("g1.launch.py", "g1_real.launch.py"):
        text = (LAUNCH / name).read_text(encoding="utf-8")
        assert '("hand", "true"' in text, f"{name} has no hand launch argument"
        assert "hand_bridge" in text, f"{name} does not start hand_bridge"


def test_hand_bridge_entry_point_is_registered():
    setup_py = (PKG / "setup.py").read_text(encoding="utf-8")
    assert "hand_bridge = g1_moveit.hand_bridge:main" in setup_py


def test_setup_py_declares_every_module_node():
    """Each console script must point at a module that exists."""
    setup_py = (PKG / "setup.py").read_text(encoding="utf-8")
    for line in setup_py.splitlines():
        line = line.strip()
        if " = g1_moveit." not in line:
            continue
        module = line.split(" = g1_moveit.")[1].split(":")[0]
        assert (PKG / f"{module}.py").is_file(), f"missing module for entry point: {module}"
