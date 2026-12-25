#!/usr/bin/env python3
"""Fast, repeatable "reboot -> fresh scene -> plan -> confirmed grasp" session.

Two local commands are used around one robot-side read-only camera helper:

    # robot side (once per session, with video_hub_pc4 temporarily off):
    /usr/bin/python3 /home/unitree/live_scene_server.py \
        --host 192.168.123.164 --port 8765 --known-radius 0.0332

    ./scripts/g1_grasp_session.sh prepare
    # inspect the fresh numbers, then, only after the human confirms:
    ./scripts/g1_grasp_session.sh execute --yes

``prepare`` never sends an arm or hand command.  It refreshes the measured pose
and hands, takes a fresh RGB-D scene from the live scene HTTP service, updates
the scene fixture, starts the isolated offline MoveIt stack, generates a new
staged plan, stops that stack, and prints the plan.  It records hashes of the
plan and scene in ``tools/fixtures/grasp_preview.json``.

``execute`` refuses to run unless those hashes still match and the scene is
inside the confirmation window.  It then clears the built-in arm owner (only
``g1_arm_example``, never ``ai_sport``), starts the real stack once, verifies
that ``g1_trajectory`` is the only ``/arm_sdk`` publisher, performs the
required 0.1 rad single-joint self-check, and runs the held-session
per-segment replanner.  Finally it stops the stack it started, closes the
camera helper and restores the video service.
"""

from __future__ import annotations

import argparse
import copy
import datetime
import hashlib
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from urllib.error import URLError
from urllib.request import ProxyHandler, Request, build_opener

WS = Path(__file__).resolve().parent.parent
FIXTURES = WS / "tools" / "fixtures"
SCENE = FIXTURES / "bottle_scene.json"
PLAN = FIXTURES / "moveit_plan_staged.json"
PREVIEW = FIXTURES / "grasp_preview.json"
SCRIPT = WS / "scripts" / "run_g1_moveit.sh"
TOOLS = WS / "tools"
ARM_HEALTH = TOOLS / "arm_health.py"
FAILURE_RECOVERY = TOOLS / "failure_recovery.py"
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import grasp_limits  # noqa: E402
from g1_moveit import live_plan as lp  # noqa: E402
from g1_moveit.grasp_offsets import (  # noqa: E402
    resolve_descent_retract,
    resolve_retractions,
)
from g1_moveit.hand_bridge import CLOSED  # noqa: E402
from g1_moveit.runtime_guard import (  # noqa: E402
    GuardRejected,
    fetch_live_scene,
    validate_scene_for_plan,
)
from g1_core.artifacts import (  # noqa: E402
    ArtifactError,
    annotate_artifact,
    git_revision,
    validate_plan_document,
    verify_artifact,
    write_json_atomic,
)
from g1_core.runlog import RunRecorder  # noqa: E402
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE  # noqa: E402
from g1_core.session import MotionSession  # noqa: E402
from g1_core.deployment import (  # noqa: E402
    DeploymentError,
    check_service_metadata,
    local_service_code,
)

DEFAULT_SCENE_URL = "http://192.168.123.164:8765/scene"
SINGLE_JOINT = "right_elbow_joint"
SINGLE_JOINT_DELTA = -0.10
KNOWN_RADIUS = 0.0332
#: (pre-grasp height, planning attempts, allowed planning time).
#: The high staging approach uses a 20 cm approach guard and prefers a pre-grasp
#: at least 20 cm above the grasp so the hand remains above the bottle while
#: crossing the table edge.  The lower historical heights remain as fallbacks
#: for tighter reach/IK cases; the strict approach guard still rejects any path
#: that drops below 20 cm over the table.
PLAN_CANDIDATES = (
    (0.20, 200, 120.0),
    (0.20, 80, 60.0),
    (0.25, 200, 120.0),
    (0.22, 200, 120.0),
    (0.18, 200, 120.0),
    (0.15, 80, 60.0),
)
#: I-28/I-29: if no candidate plans against the nominal 200 mm approach
#: guard (e.g. after the bottle/robot shifted and only an 18 cm pre-grasp is
#: IK-reachable), retry with the same adaptive guard ladder the live runner
#: already uses (180 mm, then 150 mm).  The live 5 mm table floor, 10 mm
#: continuous clearance guard and 20 mm descent guard are unchanged, and the
#: chosen guard is recorded in the plan's ``approach_table_guard``.
PLAN_FALLBACK_CANDIDATES = (
    (0.20, 200, 120.0, 0.18),
    (0.18, 200, 120.0, 0.18),
    (0.20, 200, 120.0, 0.15),
    (0.18, 200, 120.0, 0.15),
)


class SessionError(RuntimeError):
    """A session step failed; ``stdout``/``stderr`` hold captured output."""

    def __init__(self, message, *, stdout: str = "", stderr: str = ""):
        super().__init__(message)
        self.stdout = stdout
        self.stderr = stderr


def _now():
    return datetime.datetime.now().astimezone()


def _sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _run(cmd, *, timeout: float, env=None, check: bool = True):
    shown = " ".join(str(part) for part in cmd)
    print(f"+ {shown}", flush=True)
    try:
        proc = subprocess.run(
            [str(part) for part in cmd], cwd=WS, env=env, text=True,
            capture_output=True, timeout=timeout,
        )
    except subprocess.TimeoutExpired as exc:
        def _text(value):
            if value is None:
                return ""
            if isinstance(value, bytes):
                return value.decode("utf-8", errors="replace")
            return str(value)

        stdout = _text(exc.stdout)
        stderr = _text(exc.stderr)
        if stdout.strip():
            print(stdout.rstrip())
        if stderr.strip():
            print(stderr.rstrip(), file=sys.stderr)
        raise SessionError(
            f"timeout after {timeout:.0f}s: {shown}",
            stdout=stdout,
            stderr=stderr,
        ) from exc
    if proc.stdout.strip():
        print(proc.stdout.rstrip())
    if proc.stderr.strip():
        print(proc.stderr.rstrip(), file=sys.stderr)
    if check and proc.returncode != 0:
        raise SessionError(
            f"command failed (exit {proc.returncode}): {shown}"
        )
    return proc


def _scene_root(scene_url: str) -> str:
    root = scene_url.split("?", 1)[0]
    if root.endswith("/scene"):
        root = root[:-len("/scene")]
    return root


def _scene_health_payload(scene_url: str) -> dict | None:
    url = _scene_root(scene_url) + "/health"
    opener = build_opener(ProxyHandler({}))
    try:
        with opener.open(url, timeout=3.0) as response:
            data = json.loads(response.read().decode("utf-8"))
    except Exception:
        return None
    if not isinstance(data, dict) or not data.get("ok"):
        return None
    return data


def _http_health(scene_url: str) -> bool:
    return _scene_health_payload(scene_url) is not None


def _require_scene_service(scene_url: str) -> None:
    health = _scene_health_payload(scene_url)
    if health is None:
        raise SessionError(
            "the robot-side live scene service is not reachable. Start it on the "
            "robot (with video_hub_pc4 temporarily off): "
            "/usr/bin/python3 /home/unitree/live_scene_server.py --host "
            "192.168.123.164 --port 8765 --known-radius 0.0332"
        )
    try:
        result = check_service_metadata(
            health, local_code=local_service_code(WS)
        )
    except DeploymentError as exc:
        raise SessionError(
            f"robot-side live scene service does not match this workspace: {exc}"
        ) from exc
    for warning in result.get("warnings", []):
        print(f"WARNING: {warning}")
    print(
        "live scene service: "
        f"protocol={result.get('protocol_version') or 'legacy'} "
        f"code_hashes={'verified' if not result['legacy'] else 'not checked'}"
    )


def _shutdown_scene_service(scene_url: str) -> None:
    root = _scene_root(scene_url)
    if not _http_health(scene_url):
        print("scene service already down")
        return
    opener = build_opener(ProxyHandler({}))
    request = Request(root + "/shutdown", data=b"", method="POST")
    try:
        with opener.open(request, timeout=5.0) as response:
            response.read()
    except Exception as exc:
        print(f"scene shutdown request: {exc}")
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        if not _http_health(scene_url):
            print("scene service stopped")
            return
        time.sleep(0.5)
    raise SessionError("scene service did not stop after /shutdown")


def _service_status() -> dict:
    proc = _run(
        [sys.executable, TOOLS / "robot_services.py", "--json", "status"],
        timeout=30.0,
    )
    return json.loads(proc.stdout.strip())


def _switch_service(name: str, state: str) -> None:
    _run(
        [sys.executable, TOOLS / "robot_services.py", "switch", name, state],
        timeout=30.0,
    )


def _arm_sdk_owners():
    proc = subprocess.run(
        ["ros2", "topic", "info", "-v", "/arm_sdk"], cwd=WS,
        text=True, capture_output=True, timeout=20.0,
    )
    output = (proc.stdout or "") + (proc.stderr or "")
    match = re.search(r"Publisher count:\s*(\d+)", output)
    if not match:
        return 0, []
    head = output.split("Subscription count:", 1)[0]
    names = re.findall(r"Node name:\s*(\S+)", head)
    return int(match.group(1)), names


def _wait_arm_sdk(expect_count: int, expect_names=None, timeout: float = 12.0) -> None:
    deadline = time.monotonic() + timeout
    count, names = 0, []
    while time.monotonic() < deadline:
        count, names = _arm_sdk_owners()
        if count == expect_count and (
            expect_names is None or names == list(expect_names)
        ):
            print(f"/arm_sdk publishers: {count} {names}")
            return
        time.sleep(0.5)
    raise SessionError(
        f"/arm_sdk publisher check failed: expected {expect_count} "
        f"{expect_names or ''}, found {count} {names}"
    )


def _require_no_stack() -> None:
    proc = _run([SCRIPT, "status"], timeout=30.0, check=False)
    text = (proc.stdout or "") + (proc.stderr or "")
    if "running:" in text or proc.returncode not in (0, 1):
        raise SessionError(
            "a MoveIt / arm stack is already running; stop it before this "
            "session (the offline and real MoveIt stacks must not overlap)"
        )
    if "not running" not in text:
        raise SessionError(f"could not determine stack status:\n{text}")


def _wait_no_stack(timeout: float = 20.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        proc = _run([SCRIPT, "status"], timeout=20.0, check=False)
        if "not running" in ((proc.stdout or "") + (proc.stderr or "")):
            print("stack status: not running")
            return
        time.sleep(0.5)
    raise SessionError("MoveIt stack is still running after stop")


def _refresh_fixtures() -> None:
    _run([sys.executable, str(TOOLS / "save_pose.py")], timeout=60.0)
    _run([sys.executable, str(TOOLS / "save_hand_state.py")], timeout=60.0)


def _load_pose():
    return [float(v) for v in json.loads(
        (FIXTURES / "current_pose.json").read_text(encoding="utf-8")
    )["q"]]


def _check_closed_hand() -> None:
    hands = json.loads((FIXTURES / "current_hands.json").read_text(encoding="utf-8"))
    faults = (hands.get("motor_faults") or {}).get("right") or []
    if faults:
        raise SessionError(
            "the right hand reports motor faults: "
            + "; ".join(str(fault) for fault in faults)
            + ".  A motor with mode!=1 or motorstate!=0 is disabled/protected "
            "(e.g. thumb_2 mode=0 motorstate=512 after a protection trip); "
            "do not close this hand.  Power-cycle the robot to clear a latched "
            "protection, then re-check mode/motorstate before preparing again."
        )
    error = lp.max_abs_difference(hands["right"], CLOSED["right"])
    print(f"right hand vs measured closed rest: {error:.3f} rad max")
    if error > DEFAULT_SAFETY_PROFILE.live_hand_rest_tolerance_rad:
        raise SessionError(
            "the right hand is not in the closed rest pose "
            f"(max error {error:.3f} rad). Close it before preparing the "
            "closed-hand approach."
        )


def _scene_from_live(template: dict, live: dict, pose: list, waist, frames: int) -> dict:
    """Update the scene fixture from a fresh live measurement.

    The live service reports an axis base at the table plane.  Its preferred
    source is the opaque orange cap top (cross-checked against the
    known-radius transparent-body fit); the free fit is diagnostic only.  A
    point at the measured height is projected along the table normal to the
    table plane so the planner does not add an extra body-height offset.
    """
    from g1_moveit.trajectory import URDF_JOINT_NAMES

    table_live = live["table"]
    bottle_live = live["bottle"]
    normal = [float(v) for v in table_live["plane_normal"]]
    offset = float(table_live["plane_offset"])
    if normal[2] <= 0.0:
        raise SessionError("live table normal does not point up")
    nx, ny, nz = normal
    bx, by = (float(v) for v in bottle_live["axis_base_xy"])
    table_z = (offset - nx * bx - ny * by) / nz
    radius = bottle_live.get("body_radius_m")
    radius = float(radius) if radius is not None else KNOWN_RADIUS
    if abs(radius - KNOWN_RADIUS) > 0.002:
        raise SessionError(
            f"live scene bottle radius {radius:.4f} m does not match the "
            f"known {KNOWN_RADIUS:.4f} m; restart the camera helper with "
            "--known-radius 0.0332"
        )
    height = float(bottle_live["cap_top_h_m"])
    if not (0.10 < height < 0.25):
        raise SessionError(f"implausible bottle height {height:.3f} m")

    template_bottle = template["bottle"]
    bottle = copy.deepcopy(template_bottle)
    bottle["axis_base_xy"] = [bx, by]
    bottle["axis_point"] = [bx, by, table_z + 0.075]
    bottle["body_radius_m"] = KNOWN_RADIUS
    bottle["cap_top_h_m"] = height
    bottle["axis_source"] = bottle_live.get("axis_source")
    if bottle_live.get("axis_base_xy_body") is not None:
        bottle["axis_base_xy_body"] = list(bottle_live["axis_base_xy_body"])
    if bottle_live.get("axis_base_xy_free") is not None:
        bottle["axis_base_xy_free"] = list(bottle_live["axis_base_xy_free"])
    if "top_z_m" in bottle_live:
        bottle["top_z_m"] = float(bottle_live["top_z_m"])
    bottle["note"] = (
        "bottle axis base at the table plane from the live RGB-D service; "
        "orange cap top is the preferred opaque axis anchor, with the known "
        "66.4 mm diameter body fit as fallback/diagnostic; "
        f"measured total height {height * 1000:.1f} mm; transparent PET body "
        f"free-fit diagnostic centre {bottle_live.get('axis_base_xy_free')}; "
        "heights are above the table plane"
    )
    bottle.pop("silhouette_u_m", None)
    bottle.pop("silhouette_v_m", None)
    bottle.pop("axis_point_note", None)
    bottle.pop("axis_direction", None)
    bottle["axis_direction"] = "along the table normal"

    table = {
        "plane_normal": normal,
        "plane_offset": offset,
        "note": "n . p = offset; n points up; z(x,y)=(offset-nx*x-ny*y)/nz",
        "z_at_origin": float(table_live.get("z_at_origin", offset / nz)),
        "note_edges": "visible tabletop edges from the live RGB-D capture; "
                      "the planning long-table guard enlarges them conservatively",
        "x_min": float(table_live["x_min"]),
        "x_max": float(table_live["x_max"]),
        "y_min": float(table_live["y_min"]),
        "y_max": float(table_live["y_max"]),
    }

    now = _now()
    old_xy = list(template_bottle.get("axis_base_xy", []))
    if len(old_xy) == 2:
        print(f"bottle centre changed: {old_xy} -> {[bx, by]} "
              f"({math.hypot(bx - old_xy[0], by - old_xy[1]) * 1000:.1f} mm)")
    pose_text = ", ".join(f"{v:.4f}" for v in waist)
    scene = copy.deepcopy(template)
    scene["measured_at"] = now.isoformat(timespec="seconds")
    scene["method"] = (
        "head D435i through the robot-side live_scene_server "
        f"({frames}-frame median); orange-cap axis with known-radius body "
        "fallback; live service reported "
        f"{live.get('measured_at')}"
    )
    scene["pose_source"] = (
        f"tools/fixtures/current_pose.json refreshed {now.isoformat(timespec='seconds')} "
        f"from /lowstate (read-only), waist joints [{pose_text}]"
    )
    scene["frame"] = "pelvis (x forward, y left, z up)"
    scene["table"] = table
    scene["bottle"] = bottle
    scene["reach"] = {"note": "computed by tools/grasp_session.py after the measurement"}
    return scene


def _compute_reach() -> dict:
    import numpy as np

    import ik
    import mujoco_bottle as mb

    model, data, scene, base, quat = mb.build_scene()
    pose = ik.load_pose()
    mb.reset(model, data, pose, base, quat)
    shoulder = np.array(data.xpos[model.body("right_shoulder_pitch_link").id], float)
    bx, by = (float(v) for v in scene["bottle"]["axis_base_xy"])
    n = np.asarray(scene["table"]["plane_normal"], float)
    n /= np.linalg.norm(n)
    offset = float(scene["table"]["plane_offset"])
    table_z = (offset - n[0] * bx - n[1] * by) / n[2]
    distances = {}
    for label, h in (("mid_body_h0.075", 0.075), ("grasp_h0.08", 0.08)):
        point = np.array([bx, by, table_z]) + n * h
        distances[label] = float(np.linalg.norm(shoulder - point))
    return {
        "max_shoulder_to_grasp_link_m": 0.5412,
        "right_shoulder_to_bottle_mid_body_m": distances["mid_body_h0.075"],
        "right_shoulder_to_bottle_at_grasp_h0.08_m": distances["grasp_h0.08"],
        "note": ("shoulder = right_shoulder_pitch_link origin in the refreshed "
                 "stance; computed by tools/grasp_session.py; the planning "
                 "stack proves reachability with IK from the actual scene"),
    }


def _offline_env() -> dict:
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = "77"
    env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    env["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain><General><Interfaces>'
        '<NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
    )
    env["G1_WS"] = str(WS)
    return env


def _stop_process_group(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=8.0)
        return
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    except ProcessLookupError:
        pass
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        pass


def _wait_offline_services(env, timeout: float = 60.0) -> None:
    required = {"/plan_kinematic_path", "/get_planning_scene", "/apply_planning_scene"}
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        proc = subprocess.run(
            ["ros2", "service", "list"], cwd=WS, env=env,
            text=True, capture_output=True, timeout=15.0,
        )
        services = set((proc.stdout or "").split())
        if required.issubset(services):
            # Let g1_plan_state's asynchronous apply_planning_scene settle
            # before the planner's scene check.
            time.sleep(2.0)
            return
        time.sleep(0.5)
    raise SessionError("offline MoveIt services did not become ready")


def _prepare_candidates(preferred_height: float | None = None):
    """Candidate (height, attempts, plan_time, approach_guard) order.

    By default keep the historical 20 cm-first order.  ``--pre-grasp-height``
    moves that height to the front (and inserts it if it is not one of the
    standard candidates); all other heights remain as fallbacks.
    """
    base = [(h, a, t, 0.20) for h, a, t in PLAN_CANDIDATES] + list(
        PLAN_FALLBACK_CANDIDATES
    )
    if preferred_height is None:
        return base
    preferred = [
        item for item in base if abs(item[0] - preferred_height) < 1e-9
    ]
    if not preferred:
        preferred = [(float(preferred_height), 200, 120.0, 0.20)]
    rest = [
        item for item in base if abs(item[0] - preferred_height) >= 1e-9
    ]
    return preferred + rest


def side_approach_margin(
    *, forward_approach: bool, side_up: float
) -> float:
    """Approach table-guard margin for low side approach (I-59).

    The side pre-grasp must open the hand under the hard 150 mm floor, so a
    low side-only approach uses 150 mm.  Combining it with the proven forward
    staging, or raising the side pre-grasp to 20 cm, keeps the proven 200 mm
    guard instead.
    """
    if forward_approach or float(side_up) >= 0.20 - 1e-9:
        return 0.20
    return 0.15


def _planner_command(
    height: float,
    attempts: int,
    plan_time: float,
    approach_margin: float,
    *,
    target_retract_x: float = 0.0,
    pre_grasp_retract_x: float | None = None,
    descent_retract_x: float = 0.0,
    approach_staging: bool = False,
    side_approach: bool = False,
    side_right: float = 0.14,
    side_up: float = 0.14,
    side_low_up: float = 0.03,
    forward_approach: bool = False,
    approach_back_x: float = 0.0,
    grasp_height_above_table: float | None = None,
    approach_down_deg: float | None = None,
    out: Path | None = None,
) -> list[str]:
    """Build the offline planner argv, including the retraction mode flags."""
    cmd = [
        sys.executable, str(TOOLS / "moveit_plan_staged.py"),
        "--pre-grasp-height", f"{height:.2f}",
        "--approach-table-top-margin", f"{approach_margin:.2f}",
        "--attempts", str(attempts),
        "--plan-time", str(plan_time),
    ]
    if out is not None:
        cmd += ["--out", str(out)]
    if side_approach:
        cmd += [
            "--side-approach",
            "--side-right", f"{side_right:.4f}",
            "--side-up", f"{side_up:.4f}",
            "--side-low-up", f"{side_low_up:.4f}",
        ]
    elif descent_retract_x > 0.0:
        cmd += ["--descent-retract-x", f"{descent_retract_x:.4f}"]
    else:
        pre = target_retract_x if pre_grasp_retract_x is None else pre_grasp_retract_x
        cmd += [
            "--target-retract-x", f"{target_retract_x:.4f}",
            "--pre-grasp-retract-x", f"{pre:.4f}",
        ]
    if approach_staging:
        cmd.append("--approach-staging")
    if forward_approach:
        cmd.append("--forward-approach")
    if approach_back_x > 0.0:
        cmd += ["--approach-back-x", f"{approach_back_x:.4f}"]
    if grasp_height_above_table is not None:
        cmd += [
            "--grasp-height-above-table", f"{float(grasp_height_above_table):.4f}"
        ]
    if approach_down_deg is not None:
        cmd += ["--approach-down-deg", f"{float(approach_down_deg):.2f}"]
    return cmd


def _select_best_plan(
    candidate_paths: list[Path],
    *,
    selection_out: dict | None = None,
) -> Path:
    """Rank accepted offline plans by torque/duration and install the winner.

    All candidates have already passed MoveIt collision/guard validation inside
    ``moveit_plan_staged.py``; this only orders them by the offline gravity
    torque proxy.  When metrics are unavailable, fall back to the first
    candidate (the historical first-accepted behaviour) rather than failing.
    """
    from g1_rsi import plan_selection

    if not candidate_paths:
        raise SessionError("no candidate plans to select from")
    decision = plan_selection.select_plan(candidate_paths, workspace=WS)
    ranked = decision["decision"]["ranking"]
    rejected = decision["decision"]["rejected"]
    if selection_out is not None:
        selection_out.update({
            "enabled": True,
            "available": decision["available"],
            "reason": decision.get("reason"),
            "weights": decision["decision"]["weights"],
            "candidates": len(candidate_paths),
            "ranking": [
                {
                    "rank": entry["rank"],
                    "score": entry["score"],
                    "tau2_sum": entry["features"]["tau2_sum"],
                    "peak_max_nm": entry["features"]["peak_max_nm"],
                    "duration_total_s": entry["features"]["duration_total_s"],
                }
                for entry in ranked
            ],
            "rejected": rejected,
        })
    chosen = Path(decision["selected"] or decision["fallback"])
    print("plan selection (offline torque/duration proxy):")
    for entry in ranked:
        f = entry["features"]
        print(f"  #{entry['rank']} {Path(entry['label']).name}: "
              f"score={entry['score']:.4f} "
              f"∫τ²={f['tau2_sum']:.1f} "
              f"peak={f['peak_max_nm']:.2f} Nm "
              f"dur={f['duration_total_s']:.2f} s")
    if rejected:
        print(f"  {len(rejected)} candidate(s) had unusable metrics")
    if chosen.resolve() != PLAN.resolve():
        doc = json.loads(chosen.read_text(encoding="utf-8"))
        write_json_atomic(PLAN, doc)
    print(f"selected plan: {chosen.name}")
    return chosen


def _generate_plan(
    preferred_height: float | None = None,
    target_retract_x: float = 0.0,
    pre_grasp_retract_x: float | None = None,
    descent_retract_x: float = 0.0,
    approach_staging: bool = False,
    side_approach: bool = False,
    side_right: float = 0.14,
    side_up: float = 0.14,
    side_low_up: float = 0.03,
    forward_approach: bool = False,
    approach_back_x: float = 0.0,
    grasp_height_above_table: float | None = None,
    approach_down_deg: float | None = None,
    plan_samples: int = 1,
    selection_out: dict | None = None,
):
    env = _offline_env()
    log_path = Path("/tmp/g1_grasp_offline_plan.log")
    candidate_dir = FIXTURES / ".plan_selection_candidates"
    print("starting isolated offline MoveIt (domain 77, interface lo) ...")
    with log_path.open("wb") as log:
        launch = subprocess.Popen(
            ["ros2", "launch", "g1_moveit", "g1_plan.launch.py",
             "rviz:=false", "right_hand:=real"],
            cwd=WS, env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            if launch.poll() is not None:
                raise SessionError(
                    "offline MoveIt launch died during startup:\n"
                    + log_path.read_text(errors="replace")[-4000:]
                )
            _wait_offline_services(env)
            if side_approach:
                # I-52: the side pre-grasp must open the hand under the hard
                # 150 mm approach guard floor, so the only sensible candidate
                # is the lowest allowed approach guard.
                height = (
                    0.25 if preferred_height is None
                    else float(preferred_height)
                )
                # I-59: when the side pre-grasp is raised enough (or the
                # proven forward staging is used), keep the 200 mm table guard
                # instead of dropping to the hard 150 mm floor.  A low side
                # pre-grasp (side_up < 0.20) still uses the 150 mm floor.
                approach_margin = side_approach_margin(
                    forward_approach=forward_approach, side_up=side_up
                )
                candidates = [(height, 200, 120.0, approach_margin)]
            else:
                candidates = _prepare_candidates(preferred_height)
            samples = max(1, int(plan_samples))
            for height, attempts, plan_time, approach_margin in candidates:
                print(f"trying pre-grasp height {height * 100:.0f} cm "
                      f"(attempts={attempts}, plan_time={plan_time:.0f}s, "
                      f"approach guard {approach_margin * 1000:.0f} mm) ...",
                      flush=True)
                accepted: list[Path] = []
                for sample in range(1, samples + 1):
                    if samples > 1:
                        candidate_dir.mkdir(parents=True, exist_ok=True)
                        out = candidate_dir / f"h{height:.2f}_s{sample}.json"
                    else:
                        out = PLAN
                    planner = _run(
                        _planner_command(
                            height,
                            attempts,
                            plan_time,
                            approach_margin,
                            target_retract_x=target_retract_x,
                            pre_grasp_retract_x=pre_grasp_retract_x,
                            descent_retract_x=descent_retract_x,
                            approach_staging=approach_staging,
                            side_approach=side_approach,
                            side_right=side_right,
                            side_up=side_up,
                            side_low_up=side_low_up,
                            forward_approach=forward_approach,
                            approach_back_x=approach_back_x,
                            grasp_height_above_table=grasp_height_above_table,
                            approach_down_deg=approach_down_deg,
                            out=out,
                        ),
                        timeout=300.0, env=env, check=False,
                    )
                    if planner.returncode != 0:
                        print(f"pre-grasp height {height * 100:.0f} cm "
                              f"sample {sample}/{samples} rejected")
                        break
                    accepted.append(out)
                if accepted:
                    print(f"offline plan accepted at pre-grasp height "
                          f"{height * 100:.0f} cm "
                          f"({len(accepted)} sample(s))")
                    if samples > 1:
                        _select_best_plan(accepted, selection_out=selection_out)
                    return height
                print(f"pre-grasp height {height * 100:.0f} cm rejected; "
                      "trying the next candidate")
            raise SessionError(
                "offline planner failed for all retry candidates "
                f"{[(h, a, m) for h, a, _, m in candidates]}"
            )
        finally:
            _stop_process_group(launch)
            if candidate_dir.exists():
                shutil.rmtree(candidate_dir, ignore_errors=True)
            try:
                _wait_no_stack(20.0)
            except SessionError as exc:
                print(f"WARNING: offline stack cleanup: {exc}", file=sys.stderr)


def _sim_verify_command(close_thumb_delay: float = 0.0) -> list[str]:
    """Build the MuJoCo rehearsal command for ``prepare --sim-verify``.

    I-64: when the prepared close delays the thumb, pass the same delay to the
    replay so the rehearsal validates the close mode that execute will use.
    """
    cmd = [
        sys.executable, str(TOOLS / "mujoco_play_staged.py"),
        "--plan", str(PLAN), "--long-table",
    ]
    if float(close_thumb_delay) > 0.0:
        cmd += ["--close-thumb-delay", f"{float(close_thumb_delay):.3f}"]
    return cmd


def _sim_verify(close_thumb_delay: float = 0.0) -> None:
    if close_thumb_delay > 0.0:
        print(f"sim-verify: staged close with thumb delay "
              f"{close_thumb_delay:.2f} s")
    _run(_sim_verify_command(close_thumb_delay), timeout=240.0)


def _print_plan(plan: dict, scene: dict) -> None:
    target = plan["target"]
    bottle = scene["bottle"]
    table = scene["table"]
    print()
    print("=== fresh grasp plan ===")
    print(f"scene measured_at: {scene['measured_at']}")
    print(f"bottle centre (pelvis): "
          f"({bottle['axis_base_xy'][0]:.5f}, {bottle['axis_base_xy'][1]:.5f})"
          f"  body radius {bottle['body_radius_m'] * 1000:.1f} mm")
    print(f"table z at bottle: "
          f"{(table['plane_offset'] - table['plane_normal'][0] * bottle['axis_base_xy'][0] - table['plane_normal'][1] * bottle['axis_base_xy'][1]) / table['plane_normal'][2]:.5f} m")
    print(f"table guard: {plan.get('table_guard', {}).get('top_margin_m', 0.0) * 1000:.0f} mm raised, "
          f"x=[{plan.get('table_guard', {}).get('x_min')}, {plan.get('table_guard', {}).get('x_max')}], "
          f"y=[{plan.get('table_guard', {}).get('y_min')}, {plan.get('table_guard', {}).get('y_max')}]")
    approach_guard = plan.get("approach_table_guard", {})
    print(f"approach guard: {approach_guard.get('top_margin_m', 0.0) * 1000:.0f} mm raised "
          "(closed-hand approach only); descent uses the "
          f"{plan.get('table_guard', {}).get('top_margin_m', 0.0) * 1000:.0f} mm guard")
    print(f"target grasp link position: "
          f"{[round(float(v), 4) for v in target['grasp_link_position_pelvis']]}")
    grasp_height = float(
        target.get("grasp_height_above_table", grasp_limits.GRASP_HEIGHT_DEFAULT_M)
        or grasp_limits.GRASP_HEIGHT_DEFAULT_M
    )
    default_height = grasp_limits.GRASP_HEIGHT_DEFAULT_M
    if abs(grasp_height - default_height) <= 1e-9:
        height_note = ""
    elif grasp_height > default_height:
        height_note = " (sag-compensated; default 10.0 cm)"
    else:
        height_note = " (I-66 upright low grasp; default 10.0 cm)"
    print(f"grasp height above table: {grasp_height * 100:.1f} cm{height_note}")
    approach_down = target.get("approach_down_deg")
    if approach_down is not None:
        print(f"palm approach down: {float(approach_down):.1f} deg")
    side_approach = bool(target.get("side_approach", False))
    if side_approach:
        print(
            "low side approach (I-52): closed-hand pre-grasp right "
            f"{float(target.get('side_approach_right_m', 0.0)) * 1000:.0f} mm "
            "/ up "
            f"{float(target.get('side_approach_up_m', 0.0)) * 1000:.0f} mm "
            "above the grasp target; open hand lowers at the right side to "
            f"up {float(target.get('side_approach_low_up_m', 0.0)) * 1000:.0f} "
            "mm above the grasp target, then moves laterally in"
        )
        print(
            "side-low waypoint position: "
            f"{[round(float(v), 4) for v in (target.get('side_approach_side_low_position_pelvis') or [])]}"
        )
    elif target.get("forward_approach"):
        print(
            "forward/sagittal approach (I-53): pre-grasp IK branch chosen "
            "near the rest pose so the hand rises forward (+X), not upper-right"
        )
    else:
        print(f"pre-grasp height above grasp: "
              f"{target.get('pre_grasp_height_above_grasp_m', 0.0) * 100:.0f} cm")
    target_retract = float(target.get("target_retract_x_m", 0.0) or 0.0)
    pre_retract = float(
        target.get("pre_grasp_retract_x_m", target_retract) or 0.0
    )
    descent_retract = float(target.get("descent_retract_x_m", 0.0) or 0.0)
    if target.get("approach_staging"):
        print(
            "approach staging (high/right, then over table): "
            f"target {target.get('approach_staging_position_pelvis')}, "
            f"q {[round(float(v), 3) for v in target.get('approach_staging_q') or []]}"
        )
    if side_approach:
        pass
    elif descent_retract > 0.0:
        print(
            "retract-then-forward descent: descend vertically at x-"
            f"{descent_retract * 1000:.0f} mm, then move forward "
            f"{descent_retract * 1000:.0f} mm to the un-retracted grasp target"
        )
    elif target_retract > 0.0 or pre_retract > 0.0:
        print(
            "retracted descent (towards robot): grasp target x-"
            f"{target_retract * 1000:.0f} mm, pre-grasp x-"
            f"{pre_retract * 1000:.0f} mm"
        )
    print(f"q_pre: {[round(float(v), 3) for v in target['q_pre']]}")
    print(f"q_g:   {[round(float(v), 3) for v in target['q_g']]}")
    for stage in plan["stages"]:
        pieces = stage["segments"]
        print(f"{stage['name']}: {len(pieces)} segment(s), "
              f"{sum(float(p['duration_s']) for p in pieces):.2f} s")
        for piece in pieces:
            info = piece["validation"]
            print(f"  {piece['name']}: {len(piece['points'])} points, "
                  f"{piece['duration_s']:.2f}s, "
                  f"excursion {info['max_excursion_rad']:.3f} rad "
                  f"({info['max_excursion_joint']}), "
                  f"peak {info['peak_velocity_rad_s']:.3f} rad/s")
    print("hand: right open after approach, right close after descent")
    print(f"self-check: {SINGLE_JOINT} {SINGLE_JOINT_DELTA:+.2f} rad and back "
          "after the real stack starts")
    print("live execution: every arm segment is replanned from measured state "
          f"with <={DEFAULT_SAFETY_PROFILE.max_segment_excursion_rad:g} rad and "
          f"<={DEFAULT_SAFETY_PROFILE.max_segment_duration_s:g} s; "
          "arm_sdk stays engaged across segments")


def _write_preview(
    plan: dict, scene: dict, close_thumb_delay: float | None = None,
    selection: dict | None = None,
) -> None:
    doc = {
        "prepared_at": _now().isoformat(timespec="seconds"),
        "plan_path": str(PLAN),
        "scene_path": str(SCENE),
        "plan_sha256": _sha256(PLAN),
        "scene_sha256": _sha256(SCENE),
        "plan_created_at": plan.get("created_at"),
        "scene_measured_at": scene.get("measured_at"),
        "bottle_xy": scene["bottle"]["axis_base_xy"],
        "table_guard_top_margin_m": plan.get("table_guard", {}).get("top_margin_m"),
        "approach_table_guard_top_margin_m": plan.get(
            "approach_table_guard", {}
        ).get("top_margin_m"),
        "grasp_height_above_table_m": plan.get("target", {}).get(
            "grasp_height_above_table"
        ),
        "approach_down_deg": plan.get("target", {}).get("approach_down_deg"),
        # I-64: the staged-close delay rehearsed by --sim-verify and inherited
        # by execute when --close-thumb-delay is omitted.
        "close_thumb_delay_s": close_thumb_delay,
        "pre_grasp_height_m": plan.get("target", {}).get(
            "pre_grasp_height_above_grasp_m"
        ),
        "target_retract_x_m": plan.get("target", {}).get(
            "target_retract_x_m", 0.0
        ),
        "pre_grasp_retract_x_m": plan.get("target", {}).get(
            "pre_grasp_retract_x_m", 0.0
        ),
        "descent_retract_x_m": plan.get("target", {}).get(
            "descent_retract_x_m", 0.0
        ),
        "approach_staging": plan.get("target", {}).get(
            "approach_staging", False
        ),
        "side_approach": plan.get("target", {}).get(
            "side_approach", False
        ),
        "forward_approach": plan.get("target", {}).get(
            "forward_approach", False
        ),
        "side_approach_right_m": plan.get("target", {}).get(
            "side_approach_right_m"
        ),
        "side_approach_up_m": plan.get("target", {}).get(
            "side_approach_up_m"
        ),
        "side_approach_low_up_m": plan.get("target", {}).get(
            "side_approach_low_up_m"
        ),
        "plan_artifact_id": plan.get("artifact_id"),
        "plan_schema_version": plan.get("schema_version"),
        "scene_artifact_id": scene.get("artifact_id"),
        # P1.5: offline torque/duration ranking of accepted candidates
        # (None / absent when --plan-samples was not used).
        "plan_selection": selection or None,
        "safety_profile": DEFAULT_SAFETY_PROFILE.descriptor(),
        "provenance": {"code": git_revision(WS)},
    }
    doc = annotate_artifact(
        doc,
        kind="grasp_preview",
        producer="tools/grasp_session.py",
    )
    write_json_atomic(PREVIEW, doc)
    print(f"preview recorded: {PREVIEW}")


def prepare(args) -> int:
    _require_scene_service(args.scene_url)
    _require_no_stack()
    if PREVIEW.exists():
        PREVIEW.unlink()
        print("cleared the previous preview (a new plan will be recorded)")
    if PLAN.exists():
        # A failed plan run must not leave the previous plan next to the new
        # scene (manual MuJoCo replays would silently pair them).
        PLAN.unlink()
        print("cleared the previous plan (a new plan will be recorded)")
    _refresh_fixtures()
    _check_closed_hand()
    pose = _load_pose()
    waist = pose[12:15]
    live = fetch_live_scene(
        args.scene_url, waist, frames=args.frames, timeout_s=args.scene_timeout
    )
    template = json.loads(SCENE.read_text(encoding="utf-8"))
    scene = _scene_from_live(template, live, pose, waist, args.frames)
    print(f"updated {SCENE} from the live measurement")

    scene["reach"] = _compute_reach()
    scene = annotate_artifact(
        scene,
        kind="scene",
        producer="tools/grasp_session.py",
        safety_profile=DEFAULT_SAFETY_PROFILE,
        provenance={"code": git_revision(WS)},
    )
    write_json_atomic(SCENE, scene)

    preferred_height = getattr(args, "pre_grasp_height", None)
    if preferred_height is not None:
        preferred_height = float(preferred_height)
        if not 0.10 <= preferred_height <= 0.30:
            raise SessionError(
                "--pre-grasp-height must be between 0.10 and 0.30 m, got "
                f"{preferred_height:g}"
            )
    grasp_height = getattr(args, "grasp_height_above_table", None)
    approach_down_deg = validate_approach_down_deg(
        getattr(args, "approach_down_deg", None)
    )
    grasp_height = validate_grasp_height_above_table(
        grasp_height, approach_down_deg
    )
    close_thumb_delay = validate_close_thumb_delay(
        getattr(args, "close_thumb_delay", None)
    )
    try:
        target_retract_x, pre_grasp_retract_x = resolve_retractions(
            float(getattr(args, "target_retract_x", 0.0) or 0.0),
            getattr(args, "pre_grasp_retract_x", None),
        )
        descent_retract_x = resolve_descent_retract(
            float(getattr(args, "descent_retract_x", 0.0) or 0.0),
            getattr(args, "target_retract_x", 0.0) or 0.0,
            getattr(args, "pre_grasp_retract_x", None),
        )
    except ValueError as exc:
        raise SessionError(str(exc)) from exc
    plan_samples = int(getattr(args, "plan_samples", 1))
    if not 1 <= plan_samples <= 5:
        raise SessionError("--plan-samples must be between 1 and 5, got "
                           f"{plan_samples}")
    selection: dict = {}
    selected_height = _generate_plan(
        preferred_height,
        target_retract_x,
        pre_grasp_retract_x,
        descent_retract_x,
        bool(getattr(args, "approach_staging", False)),
        bool(getattr(args, "side_approach", False)),
        float(getattr(args, "side_right", 0.14)),
        float(getattr(args, "side_up", 0.14)),
        float(getattr(args, "side_low_up", 0.03)),
        bool(getattr(args, "forward_approach", False)),
        float(getattr(args, "approach_back_x", 0.0)),
        grasp_height,
        approach_down_deg,
        plan_samples=plan_samples,
        selection_out=selection,
    )
    plan = json.loads(PLAN.read_text(encoding="utf-8"))
    try:
        validate_plan_document(plan)
        validate_scene_for_plan(plan, scene, max_age_s=600.0)
        recipe = lp.extract_recipe(plan)
    except (ArtifactError, GuardRejected, lp.RecipeError) as exc:
        raise SessionError(f"new plan did not pass validation: {exc}") from exc
    if args.sim_verify:
        _sim_verify(close_thumb_delay)
    _print_plan(plan, scene)
    if close_thumb_delay > 0.0:
        rehearsed = " (rehearsed by --sim-verify)" if args.sim_verify else ""
        print(f"hand close: thumb delayed {close_thumb_delay:.2f} s"
              f"{rehearsed}; execute inherits this delay unless overridden")
    if getattr(args, "side_approach", False):
        print("selected mode: low side approach (I-52)")
    elif getattr(args, "forward_approach", False):
        print("selected mode: forward/sagittal approach (I-53)")
    else:
        print(f"selected pre-grasp height: {selected_height * 100:.0f} cm")
    _write_preview(plan, scene, close_thumb_delay, selection or None)
    print()
    print("PREPARE_READY")
    print("No arm or hand command was sent.  The real stack is still stopped.")
    print("After the human confirms the numbers above, run:")
    print("  ./scripts/g1_grasp_session.sh execute --yes")
    return 0


def _verify_preview(plan: dict, scene: dict, args) -> None:
    if not PREVIEW.is_file():
        raise SessionError("no prepared preview; run 'prepare' first")
    preview = json.loads(PREVIEW.read_text(encoding="utf-8"))
    try:
        verify_artifact(preview, expected_kind="grasp_preview")
    except ArtifactError as exc:
        raise SessionError(f"prepared preview failed verification: {exc}") from exc
    if preview.get("plan_sha256") != _sha256(PLAN):
        raise SessionError("plan changed since prepare; re-run prepare")
    if preview.get("scene_sha256") != _sha256(SCENE):
        raise SessionError("scene fixture changed since prepare; re-run prepare")
    if (
        preview.get("plan_artifact_id") is not None
        and preview.get("plan_artifact_id") != plan.get("artifact_id")
    ):
        raise SessionError("plan artifact id changed since prepare; re-run prepare")
    try:
        validate_plan_document(plan)
        validate_scene_for_plan(plan, scene, max_age_s=args.confirm_window_s)
        lp.extract_recipe(plan)
    except (ArtifactError, GuardRejected, lp.RecipeError) as exc:
        raise SessionError(f"prepared plan no longer passes the gates: {exc}") from exc
    return preview


def _cleanup_camera(args) -> None:
    if args.leave_camera:
        print("camera helper left running (--leave-camera)")
        return
    _shutdown_scene_service(args.scene_url)
    if args.video_after == "on":
        _switch_service("video_hub_pc4", "on")
    elif args.video_after == "off":
        _switch_service("video_hub_pc4", "off")
    status = _service_status()
    print(f"services after cleanup: {status}")


def _json_from_output(stdout: str):
    """Parse either a single JSON document or the last JSON object line."""
    text = (stdout or "").strip()
    if not text:
        return None
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        pass
    for line in reversed(text.splitlines()):
        line = line.strip()
        if line.startswith("{"):
            try:
                return json.loads(line)
            except json.JSONDecodeError:
                continue
    return None


def _check_arm_health_before_start(rest_tolerance: float | None = None) -> dict:
    """Refuse to take /arm_sdk over when an arm is disabled or over-temperature.

    This is the 2026-12-18 I-26 gate: after the right arm overheated and the
    motors went to mode=0, restarting the stack or enabling g1_arm_example
    would send commands to an arm that is not following them.  The check is
    read-only and runs before any service switch or stack start.

    ``rest_tolerance`` mirrors ``--handover-rest-tolerance`` so the pre-start
    rest gate and the trajectory node's fresh-handover gate agree.  Without
    it a run allowed with e.g. 0.12 rad for a known small wrist-roll offset
    would still be rejected here by arm_health's default 0.10 rad.

    arm_health keeps its own 0.10 rad cap for at_rest / hold-timeout
    semantics; we therefore consume its measured deviation and compare it
    with the explicitly confirmed handover tolerance here instead of
    weakening arm_health.
    """
    cmd = [sys.executable, str(ARM_HEALTH), "--json"]
    print(f"+ {' '.join(cmd)}", flush=True)
    try:
        proc = subprocess.run(
            cmd, cwd=WS, text=True, capture_output=True, timeout=20.0
        )
    except subprocess.TimeoutExpired as exc:
        raise SessionError(
            "arm health check timed out before stack start; nothing was enabled"
        ) from exc
    if proc.stderr.strip():
        print(proc.stderr.rstrip(), file=sys.stderr)
    document = _json_from_output(proc.stdout)
    if isinstance(document, dict):
        faults = document.get("faults") or []
        fault_text = "; ".join(
            str(item.get("message") if isinstance(item, dict) else item)
            for item in faults
        )
        max_temps = []
        for side in ("left", "right"):
            entry = document.get(side) or {}
            if entry.get("max_temperature_c") is not None:
                max_temps.append(
                    f"{side} max {float(entry['max_temperature_c']):.0f} C"
                )
        print(
            "arm health before start: "
            f"healthy={bool(document.get('healthy'))}"
            + (f", {', '.join(max_temps)}" if max_temps else "")
            + (f"; faults: {fault_text}" if fault_text else "")
        )
    elif proc.stdout.strip():
        # Not JSON (e.g. a runner error): keep the raw text for diagnosis.
        print(proc.stdout.rstrip())
    if proc.returncode != 0 or not isinstance(document, dict) or not document.get("healthy"):
        reason = (
            document.get("reason") or document.get("message")
            or document.get("error")
            if isinstance(document, dict) else None
        )
        raise SessionError(
            "arm health check failed before stack start "
            f"(exit {proc.returncode}"
            + (f": {reason}" if reason else "")
            + "); cool/inspect and re-check with ./scripts/arm_health.sh; "
            "nothing was enabled"
        )
    deviation = document.get("right_rest_deviation_rad")
    joint = document.get("right_rest_deviation_joint") or "right arm"
    at_rest = bool(document.get("right_at_rest", False))
    if rest_tolerance is not None and deviation is not None:
        at_rest = float(deviation) <= float(rest_tolerance) + 1e-9
        if at_rest and not document.get("right_at_rest", False):
            print(
                "WARNING: fresh-handover rest tolerance "
                f"{float(rest_tolerance):.3f} rad allows right arm deviation "
                f"{float(deviation):.4f} rad at {joint} "
                "(default 0.100 rad; recorded in the run log)"
            )
    if not at_rest:
        detail = (
            f"{float(deviation) * 1000:.0f} mrad at {joint}"
            if deviation is not None else "unknown deviation"
        )
        raise SessionError(
            "right arm is healthy but not at handover rest "
            f"({detail}); refusing to start a fresh stack in a non-rest pose "
            "(I-23: the fresh handover weight ramp can pull the arm toward "
            "rest). Return the arm to rest first and re-run this check; "
            "nothing was enabled"
        )
    return document


def _run_failure_recovery(args, *, release_hand: bool = False) -> dict:
    """Try to return the arm safely after a failed live run.

    ``tools/failure_recovery.py`` is deliberately conservative: it only uses
    the already-engaged stack, never commands an unhealthy arm, and leaves the
    stack holding if the return plan fails.

    ``release_hand=True`` (I-56, post-close return) makes failure_recovery pass
    ``--release-hand`` to ``return_right_arm.sh``, which opens the right hand
    with the hand bridge before planning the retrace.  A closed hand at the
    grasp pose overlaps the static bottle in the MoveIt scene, so retrace could
    not be planned at all without releasing first.  The held object is released
    at the grasp pose, not carried.
    """
    cmd = [sys.executable, str(FAILURE_RECOVERY), "--json"]
    if release_hand:
        cmd.append("--release-hand")
    if getattr(args, "return_attempts", None) is not None:
        cmd += ["--return-attempts", str(int(args.return_attempts))]
    if getattr(args, "return_retry_delay", None) is not None:
        cmd += [
            "--return-retry-delay", f"{float(args.return_retry_delay):g}"
        ]
    # Give a cancelled action a moment to stop moving before the recovery
    # program snapshots the pose for its return plan.
    time.sleep(1.0)
    print(f"+ {' '.join(cmd)}", flush=True)
    try:
        proc = subprocess.run(
            cmd, cwd=WS, text=True, capture_output=True,
            timeout=float(args.recovery_timeout),
        )
    except subprocess.TimeoutExpired:
        print(
            "WARNING: failure recovery timed out; the stack is left untouched "
            "at its current pose for inspection.",
            file=sys.stderr,
        )
        return {
            "outcome": "error",
            "message": f"failure recovery timed out after {args.recovery_timeout:.0f}s",
        }
    if proc.stderr.strip():
        print(proc.stderr.rstrip(), file=sys.stderr)
    document = _json_from_output(proc.stdout)
    if not isinstance(document, dict):
        if proc.stdout.strip():
            print(proc.stdout.rstrip())
        return {
            "outcome": "error",
            "message": (
                "could not parse failure recovery output "
                f"(exit {proc.returncode})"
            ),
        }
    document.setdefault("returncode", proc.returncode)
    # failure_recovery.py reports ``status``; the session cleanup policy uses
    # ``outcome``.  Normalize to one name without losing the other.
    if document.get("outcome") is None and document.get("status") is not None:
        document["outcome"] = document["status"]
    status = document.get("outcome")
    print(
        f"failure recovery: status={status} "
        f"action={document.get('action')} "
        f"power_off_required={bool(document.get('power_off_required'))}"
    )
    message = document.get("operator_message")
    if message and str(message) not in (proc.stderr or ""):
        print(str(message))
    return document


def _live_hand_was_commanded(output: str) -> bool:
    """True when ``run_live_grasp`` reached an open/close hand request.

    ``--release-hand`` is needed before retracing when the hand may be closed
    at the grasp pose (it would overlap the static bottle and block planning),
    and it is safe there because the arm is already at/below the high
    pre-grasp where opening is part of the normal sequence.  Failures before
    the first hand request (approach, self-check) keep the hand closed at a
    high pose, so ``return_right_arm.sh`` is called without ``--release-hand``
    (opening near rest can contact the hip; see retrace.py I-22).
    """
    text = output or ""
    return "right hand open:" in text or "right hand close:" in text


def _policy_flag_warnings(args, field: str, policy_value, label: str) -> None:
    current = getattr(args, field, None)
    if current is not None and abs(float(current) - float(policy_value)) > 1e-9:
        print(
            f"WARNING: explicit --{label} {current} overrides policy value "
            f"{policy_value}",
            file=sys.stderr,
        )


def _apply_policy_bundle_to_execute(args) -> dict | None:
    """Load an opt-in PolicyBundle and fill unset execute/recovery flags.

    Explicit CLI overrides always win; the bundle cannot loosen the frozen
    SafetyProfile and is validated before any robot command.  Returns metadata
    for the run record, or ``None`` when no bundle was supplied.
    """
    policy_path = getattr(args, "policy_bundle", None)
    if not policy_path:
        return None
    try:
        from g1_rsi import policy as pol
    except ImportError as exc:
        raise SessionError(f"PolicyBundle support unavailable: {exc}") from exc
    path = Path(policy_path)
    if not path.is_absolute():
        path = WS / path
    try:
        document = pol.load_policy(path, workspace=WS)
        report = pol.validate_policy(document)
    except pol.PolicyError as exc:
        raise SessionError(f"invalid policy bundle {policy_path}: {exc}") from exc
    surface = document["mutable_surface"]
    grasp = surface["grasp"]
    perception = surface["perception"]
    recovery = surface["recovery"]
    for field, value, label in (
        ("checkpoint_tolerance", grasp["checkpoint_tolerance_rad"], "checkpoint-tolerance"),
        ("live_table_angle_tol_deg", grasp["live_table_angle_tol_deg"], "live-table-angle-tol-deg"),
        ("live_scene_anchor_grace_s", perception["live_scene_anchor_grace_s"], "live-scene-anchor-grace-s"),
        ("live_scene_anchor_retries", perception["live_scene_anchor_retries"], "live-scene-anchor-retries"),
        ("live_scene_anchor_retry_delay_s", perception["live_scene_anchor_retry_delay_s"], "live-scene-anchor-retry-delay-s"),
        ("open_settle_s", perception["open_settle_s"], "open-settle-s"),
        ("return_attempts", recovery["return_attempts"], "return-attempts"),
        ("return_retry_delay", recovery["return_retry_delay_s"], "return-retry-delay"),
    ):
        current = getattr(args, field, None)
        if current is None:
            setattr(args, field, value)
        else:
            _policy_flag_warnings(args, field, value, label)
    for field, policy_value, label in (
        ("direct_approach", grasp["direct_approach"], "direct-approach"),
        ("live_target_correction", grasp["live_target_correction"], "live-target-correction"),
    ):
        if policy_value and not getattr(args, field, False):
            setattr(args, field, True)
        elif getattr(args, field, False) and not policy_value:
            print(
                f"WARNING: explicit --{label} overrides policy value false",
                file=sys.stderr,
            )
    print(
        f"policy bundle: {document.get('policy_id')} v"
        f"{document.get('version')} sha256="
        f"{str(report.get('policy_hash') or '')[:16]} "
        "(validated; explicit CLI flags win)"
    )
    return {
        "path": str(path.relative_to(WS)) if path.is_relative_to(WS) else str(path),
        "policy_id": document.get("policy_id"),
        "version": document.get("version"),
        "policy_hash": report.get("policy_hash"),
        "safety_profile_sha256": report.get("safety_profile_sha256"),
    }


def _live_extra_flags(args) -> list[str]:
    flags: list[str] = []
    retries = getattr(args, "live_scene_anchor_retries", None)
    if retries is not None:
        flags += ["--live-scene-anchor-retries", str(int(retries))]
    delay = getattr(args, "live_scene_anchor_retry_delay_s", None)
    if delay is not None:
        flags += [
            "--live-scene-anchor-retry-delay-s", f"{float(delay):g}"
        ]
    settle = getattr(args, "open_settle_s", None)
    if settle is not None:
        flags += ["--open-settle-s", f"{float(settle):g}"]
    return flags


def failure_cleanup_decision(
    *,
    success: bool,
    stack_started: bool,
    stack_running: bool,
    recovery_outcome: str | None,
    stop_on_failure: bool,
    no_auto_return: bool,
) -> tuple[str, str]:
    """Decide what cleanup may do with the arm stack after a run.

    Returns ``(action, reason)`` where action is one of:

    ``stop``           stop the stack with the single-instance script;
    ``verify_stopped`` recovery already stopped the stack (or found it
                       stopped); verify ownership and mark cleanup done;
    ``hold``           leave the engaged stack running and holding;
    ``none``           this run never started the stack.

    A failure with a healthy arm is first returned to handover rest by
    ``tools/failure_recovery.py``; only an ``arm_at_rest``/``already_at_rest``
    outcome permits the stop.  ``hold`` is the safe result when the return
    path failed or an arm is unhealthy and the recovery could not stop it.
    """
    if not stack_started:
        return "none", "stack start was never requested"
    if success:
        return "stop", "run succeeded"
    if stack_running and not no_auto_return:
        if recovery_outcome in ("arm_at_rest", "already_at_rest"):
            return "stop", "failure recovery confirmed handover rest"
        if recovery_outcome in ("stack_stopped", "nothing_to_do"):
            return (
                "verify_stopped",
                "failure recovery stopped the arm stack or found it stopped",
            )
        return (
            "hold",
            "failure recovery did not confirm handover rest; keep the engaged "
            "stack holding for inspection",
        )
    if not stack_running:
        return "stop", "stack was not verified running"
    if stop_on_failure:
        return "stop", "operator requested --stop-stack-on-failure"
    return (
        "hold",
        "execution failed; the engaged stack is preserved at the current pose",
    )


def post_close_return_cleanup(outcome: str | None) -> tuple[str, str]:
    """Cleanup decision after an opt-in post-close same-stack return.

    A successful close normally stops the stack at the grasp pose.  With
    ``--return-after-close`` the arm is first returned to handover rest in the
    same engaged stack; only a confirmed rest (or an already stopped stack)
    permits cleanup to stop it.  If the return failed, keep the engaged stack
    holding for inspection instead of dropping the arm.
    """
    if outcome in ("arm_at_rest", "already_at_rest"):
        return "stop", "post-close return confirmed handover rest"
    if outcome in ("stack_stopped", "nothing_to_do"):
        return (
            "verify_stopped",
            "post-close return stopped the arm stack or found it stopped",
        )
    return (
        "hold",
        "post-close return did not confirm handover rest; keep the engaged "
        "stack holding for inspection",
    )


def validate_temperature_window(warn_c: float, stop_c: float) -> None:
    """Validate execute's legacy single-threshold soft stop window (I-34/I-36).

    ``execute`` defaults to a 65 C warn / 80 C soft stop, below the official
    G1 casing limit (85 C) used as ``failure_recovery``'s hard stop, so the
    failure path first returns the arm to rest.  Winding overheat is 120 C in
    the official SDK; this guard compares max(casing, winding), so the 85 C
    hard stop remains conservative on the winding channel.
    """
    warn = float(warn_c)
    stop = float(stop_c)
    if not (math.isfinite(warn) and math.isfinite(stop)):
        raise SessionError("arm temperature thresholds must be finite")
    if warn <= 0.0 or warn >= stop:
        raise SessionError(
            f"invalid arm temperature window: warn={warn:g} C, "
            f"stop={stop:g} C (need 0 < warn < stop)"
        )
    if stop > 80.0:
        raise SessionError(
            f"arm temperature stop {stop:g} C exceeds execute's 80 C cap; "
            "failure_recovery treats >=85 C (official G1 casing limit) as "
            "unhealthy and stops the stack"
        )


def validate_channel_temperature_window(
    casing_warn_c: float,
    casing_stop_c: float,
    winding_warn_c: float,
    winding_stop_c: float,
) -> None:
    """Validate execute's per-channel soft stop window (I-42).

    The soft stops must stay strictly below failure_recovery's hard stops
    (casing 85 C / winding 115 C) so a soft-stop failure path still sees a
    healthy arm and can return it to rest first.
    """
    values = {
        "casing_warn": float(casing_warn_c),
        "casing_stop": float(casing_stop_c),
        "winding_warn": float(winding_warn_c),
        "winding_stop": float(winding_stop_c),
    }
    if not all(math.isfinite(value) for value in values.values()):
        raise SessionError("arm temperature thresholds must be finite")
    for label, warn_key, stop_key, hard in (
        ("casing", "casing_warn", "casing_stop", 85.0),
        ("winding", "winding_warn", "winding_stop", 115.0),
    ):
        warn = values[warn_key]
        stop = values[stop_key]
        if warn <= 0.0 or warn >= stop:
            raise SessionError(
                f"invalid {label} temperature window: warn={warn:g} C, "
                f"stop={stop:g} C (need 0 < warn < stop)"
            )
        if stop >= hard:
            raise SessionError(
                f"{label} temperature soft stop {stop:g} C must stay below "
                f"failure_recovery's {hard:g} C hard stop"
            )


def validate_scene_timeout(value: float | None) -> float | None:
    """Validate the optional per-request live-scene HTTP timeout override."""
    if value is None:
        return None
    timeout = float(value)
    if not math.isfinite(timeout) or timeout < 2.0 or timeout > 30.0:
        raise SessionError(
            f"--scene-timeout must be in [2, 30] s, got {value!r}"
        )
    return timeout


def validate_close_thumb_delay(value: float | None) -> float:
    """Validate the optional I-64 staged-close thumb delay."""
    if value is None:
        return 0.0
    delay = float(value)
    if not math.isfinite(delay) or delay < 0.0 or delay > 2.0:
        raise SessionError(
            f"--close-thumb-delay must be in [0, 2.0] s, got {value!r}"
        )
    return delay


def close_thumb_delay_launch_arg(value: float) -> str:
    """Format the staged-close delay for ``run_g1_moveit.sh start``.

    Keep a decimal point in the value: ROS 2 declares ``close_thumb_delay`` as
    DOUBLE and ``-p close_thumb_delay:=1`` is parsed as INTEGER, which rclpy
    rejects unless the node uses dynamic typing.  ``execute`` must never trip
    that type check, so 1.0 s is sent as ``1.00``.
    """
    return f"hand_close_thumb_delay:={float(value):.3f}"


def resolve_close_thumb_delay(
    cli_value: float | None, preview_value: float | None
) -> tuple[float, str | None]:
    """Resolve the I-64 staged-close delay for ``execute``.

    An explicit ``--close-thumb-delay`` wins.  When omitted, the value that
    ``prepare`` recorded in the preview (and that ``--sim-verify`` rehearsed,
    if enabled) is used.  If the explicit value differs from the preview, the
    rehearsal did not cover the executed close and a warning is returned.
    Old previews without the field fall back to the CLI value or 0.0.
    """
    cli = None if cli_value is None else validate_close_thumb_delay(cli_value)
    prepared = (
        None if preview_value is None else validate_close_thumb_delay(preview_value)
    )
    warning = None
    if cli is None:
        if prepared is None:
            return 0.0, (
                "prepared preview has no close_thumb_delay_s (old preview); "
                "using 0.00 s simultaneous close.  Re-run prepare with "
                "--close-thumb-delay and --sim-verify if a staged close is "
                "intended."
            )
        return prepared, None
    if prepared is not None and abs(cli - prepared) > 1e-9:
        warning = (
            f"--close-thumb-delay {cli:.2f} s differs from the prepared preview "
            f"({prepared:.2f} s); --sim-verify rehearsed the preview close, not "
            "this one"
        )
    return cli, warning


def validate_approach_down_deg(value: float | None) -> float | None:
    """Validate the optional palm approach tilt override (I-65)."""
    if value is None:
        return None
    deg = float(value)
    if (
        not math.isfinite(deg)
        or deg < grasp_limits.APPROACH_DOWN_MIN_DEG
        or deg > grasp_limits.APPROACH_DOWN_MAX_DEG
    ):
        raise SessionError(
            f"--approach-down-deg must be in [0, 30] deg, got {value!r}"
        )
    return deg


# I-65/I-66: ranges live in tools/grasp_limits.py so planner/session/geometry
# agree; keep these aliases for callers and tests.
GRASP_HEIGHT_MIN = grasp_limits.GRASP_HEIGHT_MIN_M
GRASP_HEIGHT_MAX = grasp_limits.GRASP_HEIGHT_MAX_M
LOW_GRASP_MAX_DOWN_DEG = grasp_limits.LOW_GRASP_MAX_DOWN_DEG
DEFAULT_APPROACH_DOWN_DEG = grasp_limits.APPROACH_DOWN_DEFAULT_DEG


def validate_grasp_height_above_table(
    value: float | None, approach_down_deg: float | None = None
) -> float | None:
    """Validate the optional I-55/I-66 grasp height override.

    Heights below 0.10 m are only accepted with an upright palm
    (``approach_down_deg <= 5``): when the fingers extend horizontally the
    open hand keeps about 36-56 mm of table clearance, while at the default
    30 deg (or 15 deg) tilt the fingers hang below the grasp link.  A lower
    grasp with a tilted palm is refused rather than relying on collision
    checks alone.
    """
    if value is None:
        return None
    if approach_down_deg is not None:
        # Validate the tilt explicitly: a NaN/out-of-range tilt must not
        # silently bypass the upright-palm rule for low grasps.
        approach_down_deg = validate_approach_down_deg(approach_down_deg)
    try:
        return grasp_limits.validate_grasp_height(value, approach_down_deg)
    except ValueError as exc:
        raise SessionError(f"--grasp-height-above-table: {exc}") from exc


def execute(args) -> int:
    if not args.yes:
        raise SessionError(
            "real execution needs --yes after the human has seen the prepared "
            "numbers; nothing was sent"
        )
    _require_scene_service(args.scene_url)
    _require_no_stack()
    plan = json.loads(PLAN.read_text(encoding="utf-8"))
    scene = json.loads(SCENE.read_text(encoding="utf-8"))
    preview = _verify_preview(plan, scene, args)
    _print_plan(plan, scene)
    policy_meta = _apply_policy_bundle_to_execute(args)
    if getattr(args, "direct_approach", False) and getattr(
        args, "forward_stage_checkpoints", False
    ):
        raise SessionError(
            "--direct-approach and --forward-stage-checkpoints are mutually "
            "exclusive"
        )
    if getattr(args, "forward_stage_checkpoints", False):
        try:
            recipe = lp.extract_recipe(plan)
        except lp.RecipeError as exc:
            raise SessionError(
                f"cannot extract the live recipe for reduced checkpoints: {exc}"
            ) from exc
        stages = list(recipe.get("forward_stage_checkpoints") or [])
        if not stages:
            raise SessionError(
                "--forward-stage-checkpoints needs a plan prepared with "
                "--forward-approach; this plan has no forward stage poses. "
                "Re-prepare or use the saved checkpoints."
            )
        saved = len(recipe["approach_checkpoints"])
        labels = list(recipe.get("forward_stage_labels") or [])
        print(
            f"approach checkpoints: {saved} saved -> {len(stages) + 1} "
            "forward-stage checkpoints ("
            + " -> ".join(labels + ["q_pre"])
            + "); per-piece guards and segment limits unchanged"
        )
    scene_timeout = validate_scene_timeout(getattr(args, "scene_timeout", None))
    if scene_timeout is not None:
        print(
            f"live scene request timeout override: {scene_timeout:.1f} s "
            "(default 5.0 s; scene gates unchanged)"
        )
    close_thumb_delay, close_delay_note = resolve_close_thumb_delay(
        getattr(args, "close_thumb_delay", None),
        preview.get("close_thumb_delay_s"),
    )
    if close_delay_note:
        print(f"WARNING: {close_delay_note}")
    if close_thumb_delay > 0.0:
        source = (
            "prepared preview"
            if getattr(args, "close_thumb_delay", None) is None
            else "execute flag"
        )
        print(
            f"hand close: thumb delayed {close_thumb_delay:.2f} s "
            f"({source}; index/middle fingers close first; same limits/preload)"
        )
    legacy_temperature = (
        args.arm_temperature_warn is not None
        or args.arm_temperature_stop is not None
    )
    if legacy_temperature:
        legacy_warn = (
            65.0 if args.arm_temperature_warn is None
            else float(args.arm_temperature_warn)
        )
        legacy_stop = (
            80.0 if args.arm_temperature_stop is None
            else float(args.arm_temperature_stop)
        )
        validate_temperature_window(legacy_warn, legacy_stop)
        print(
            f"arm temperature guard (legacy single-threshold): "
            f"warn {legacy_warn:.0f} C / stop {legacy_stop:.0f} C"
        )
    else:
        validate_channel_temperature_window(
            args.arm_casing_temperature_warn,
            args.arm_casing_temperature_stop,
            args.arm_winding_temperature_warn,
            args.arm_winding_temperature_stop,
        )
        print(
            "arm temperature guard (per-channel): "
            f"casing warn {args.arm_casing_temperature_warn:.0f} / "
            f"stop {args.arm_casing_temperature_stop:.0f} C; "
            f"winding warn {args.arm_winding_temperature_warn:.0f} / "
            f"stop {args.arm_winding_temperature_stop:.0f} C "
            "(hard stops casing 85 / winding 115 C)"
        )
    handover_tolerance = args.handover_rest_tolerance
    if handover_tolerance is not None:
        if (
            not math.isfinite(float(handover_tolerance))
            or float(handover_tolerance) <= 0.0
            or float(handover_tolerance) > 0.20
        ):
            raise SessionError(
                "handover-rest tolerance must be in (0, 0.20] rad"
            )
        print(
            "WARNING: temporary fresh-handover rest tolerance "
            f"{float(handover_tolerance):.3f} rad for this run "
            "(default 0.100 rad); recorded in the run log"
        )
    post_run_hold_s = float(getattr(args, "post_run_hold_s", 0.0) or 0.0)
    if post_run_hold_s < 0.0 or post_run_hold_s > 30.0:
        raise SessionError("--post-run-hold-s must be in [0, 30] s")
    live_table_angle_tol = args.live_table_angle_tol_deg
    if live_table_angle_tol is not None:
        if (
            not math.isfinite(float(live_table_angle_tol))
            or float(live_table_angle_tol) <= 0.0
            or float(live_table_angle_tol) > 4.0
        ):
            raise SessionError(
                "live table-angle tolerance override must be in (0, 4.0] deg"
            )
        print(
            "WARNING: live table-angle tolerance override for this run: "
            f"{float(live_table_angle_tol):.2f} deg (default 2.0 deg); "
            "table offset, bottle centre and clearance gates unchanged"
        )
    services = _service_status()
    if services.get("ai_sport") != 0:
        raise SessionError(
            f"ai_sport is not running (status={services.get('ai_sport')}); "
            "refusing to continue"
        )
    print(f"services before takeover: {services}")

    run = None
    try:
        preview_doc = json.loads(PREVIEW.read_text(encoding="utf-8"))
        run = RunRecorder.create(
            WS / "log" / "runs",
            kind="grasp_execute",
            metadata={
                "plan": str(PLAN),
                "scene": str(SCENE),
                "plan_artifact_id": plan.get("artifact_id"),
                "scene_artifact_id": scene.get("artifact_id"),
                "safety_profile": DEFAULT_SAFETY_PROFILE.descriptor(),
                "preview_sha256": _sha256(PREVIEW),
                "policy_bundle": policy_meta,
            },
        )
        run.record_artifact("plan.json", plan)
        run.record_artifact("scene.json", scene)
        run.record_artifact("preview.json", preview_doc)
        run.emit("execute_authorized", services=services)
        if policy_meta is not None:
            run.emit("policy_bundle_loaded", **policy_meta)
    except Exception as exc:  # noqa: BLE001 - auditing must not block a safe stop
        print(f"WARNING: could not create run record: {exc}", file=sys.stderr)
        run = None

    def record(event: str, **fields) -> None:
        if run is not None:
            try:
                run.emit(event, **fields)
            except Exception as exc:  # noqa: BLE001
                print(f"WARNING: run record write failed: {exc}", file=sys.stderr)

    live_session_report = (
        run.run_dir / "live_session.json" if run is not None else None
    )

    def record_live_session() -> None:
        if live_session_report is None or not live_session_report.is_file():
            return
        try:
            document = json.loads(
                live_session_report.read_text(encoding="utf-8")
            )
        except Exception as exc:  # noqa: BLE001
            print(f"WARNING: could not read live session report: {exc}",
                  file=sys.stderr)
            return
        record(
            "live_session_recorded",
            path=str(live_session_report),
            artifact_id=document.get("artifact_id"),
            phase=document.get("phase"),
            actions=document.get("actions", []),
        )

    motion_session = MotionSession()
    success = False
    rc = 1
    failure_release_hand = False
    post_close_return_outcome = None
    post_close_cleanup = None
    try:
        arm_health = _check_arm_health_before_start(handover_tolerance)
        record("arm_health_prestart", healthy=True, summary=arm_health)
        if services.get("g1_arm_example") == 0:
            _switch_service("g1_arm_example", "off")
        _wait_arm_sdk(0, timeout=12.0)
        motion_session.start_requested()
        stack_start_args = [
            SCRIPT, "start", "rviz:=false", "gravity_ff:=true",
            f"auto_release_after:={args.auto_release_after}",
        ]
        if handover_tolerance is not None:
            stack_start_args.append(
                f"handover_rest_tolerance:={float(handover_tolerance):g}"
            )
        if args.gravity_waist:
            stack_start_args.append("gravity_waist:=true")
            print(
                "gravity waist feed-forward enabled for this run "
                "(joints 12-14; kp/kd unchanged)"
            )
        if close_thumb_delay > 0.0:
            stack_start_args.append(close_thumb_delay_launch_arg(close_thumb_delay))
        _run(
            stack_start_args,
            timeout=90.0,
        )
        _wait_arm_sdk(1, ["g1_trajectory"], timeout=15.0)
        motion_session.start_verified()
        record("stack_started")
        motion_session.begin_execution()

        current = _load_pose()
        from g1_moveit.trajectory import URDF_JOINT_NAMES
        elbow = current[URDF_JOINT_NAMES.index(SINGLE_JOINT)]
        print(f"single-joint self-check: {SINGLE_JOINT} "
              f"{elbow:+.4f} -> {elbow + SINGLE_JOINT_DELTA:+.4f} rad and back")
        check = _run(
            ["ros2", "run", "g1_moveit", "execute_plan",
             "--group", "right_arm", "--delta",
             f"{SINGLE_JOINT}={SINGLE_JOINT_DELTA:+.2f}", "--yes"],
            timeout=180.0,
        )
        if check.stdout.count("error_code=0 (SUCCESS)") < 2:
            raise SessionError(
                "single-joint self-check did not report both outbound and "
                "return success"
            )
        time.sleep(1.0)
        record("selfcheck_passed", joint=SINGLE_JOINT,
               delta_rad=SINGLE_JOINT_DELTA)

        live_command = [
            "ros2", "run", "g1_moveit", "run_live_grasp",
            "--scene-url", args.scene_url,
            "--scene-max-age-s", str(args.confirm_window_s),
            "--selfcheck-confirmed", "--yes",
        ]
        if post_run_hold_s > 0.0:
            # I-58: the hold lives inside run_live_grasp so hand motor mode /
            # motorstate and arm health are monitored throughout it; a fault
            # during the hold fails the live run before EXECUTE_OK is printed.
            live_command += [
                "--post-grasp-hold-s", f"{post_run_hold_s:g}",
            ]
            print(
                f"grasp hold: {post_run_hold_s:.1f}s inside the live runner "
                "(right-hand motors monitored; EXECUTE_OK only after the hold)"
            )
        if legacy_temperature:
            live_command += [
                "--arm-temperature-warn", str(legacy_warn),
                "--arm-temperature-stop", str(legacy_stop),
            ]
        else:
            live_command += [
                "--arm-casing-temperature-warn",
                str(args.arm_casing_temperature_warn),
                "--arm-casing-temperature-stop",
                str(args.arm_casing_temperature_stop),
                "--arm-winding-temperature-warn",
                str(args.arm_winding_temperature_warn),
                "--arm-winding-temperature-stop",
                str(args.arm_winding_temperature_stop),
            ]
        if getattr(args, "replan_every_approach_piece", False):
            live_command.append("--replan-every-approach-piece")
        if getattr(args, "direct_approach", False):
            live_command.append("--direct-approach")
        if getattr(args, "forward_stage_checkpoints", False):
            live_command.append("--forward-stage-checkpoints")
        if scene_timeout is not None:
            live_command += ["--scene-timeout", f"{scene_timeout:g}"]
        if getattr(args, "live_target_correction", False):
            live_command.append("--live-target-correction")
        if getattr(args, "freeze_descent_correction", False):
            live_command.append("--freeze-descent-correction")
        if live_table_angle_tol is not None:
            live_command += [
                "--live-table-angle-tol-deg", str(float(live_table_angle_tol))
            ]
        anchor_grace_s = float(
            getattr(args, "live_scene_anchor_grace_s", 0.0) or 0.0
        )
        if anchor_grace_s > 0.0:
            live_command += [
                "--live-scene-anchor-grace-s", str(anchor_grace_s)
            ]
        checkpoint_tol = getattr(args, "checkpoint_tolerance", None)
        if checkpoint_tol is not None:
            live_command += [
                "--checkpoint-tolerance", str(float(checkpoint_tol))
            ]
        live_command += _live_extra_flags(args)
        if live_session_report is not None:
            live_command += ["--session-report", str(live_session_report)]
        # Unbuffered output so a timeout still leaves the phase markers needed
        # to decide whether the hand was already at/below the pre-grasp.
        live_env = {**os.environ, "PYTHONUNBUFFERED": "1"}
        try:
            live = _run(
                live_command,
                timeout=args.live_timeout,
                env=live_env,
                check=False,
            )
        except SessionError as exc:
            failure_release_hand = _live_hand_was_commanded(
                getattr(exc, "stdout", "")
            )
            raise
        if live.returncode != 0 or "grasp sequence complete" not in live.stdout:
            failure_release_hand = _live_hand_was_commanded(live.stdout)
            raise SessionError("live grasp did not complete")

        record_live_session()
        motion_session.succeed()
        success = True
        rc = 0
        record("grasp_complete")
        print("EXECUTE_OK")
        if getattr(args, "return_after_close", False):
            print(
                "post-close return: opening the right hand to release any "
                "held object at the grasp pose, then returning the right arm "
                "to handover rest in the same engaged stack"
            )
            recovery = _run_failure_recovery(args, release_hand=True)
            post_close_return_outcome = str(
                recovery.get("outcome") or "unknown"
            )
            record(
                "post_close_return",
                outcome=post_close_return_outcome,
                detail=recovery,
            )
            print(f"post-close return outcome: {post_close_return_outcome}")
            post_close_cleanup = post_close_return_cleanup(
                post_close_return_outcome
            )
            if post_close_cleanup[0] != "stop":
                print(
                    "WARNING: post-close return did not confirm handover rest; "
                    "leaving the engaged stack holding for inspection",
                    file=sys.stderr,
                )
    except SessionError as exc:
        record_live_session()
        motion_session.fail(str(exc))
        print(f"EXECUTE_FAILED: {exc}", file=sys.stderr)
        record("execute_failed", error=str(exc))
    finally:
        recovery = None
        if motion_session.stack_started:
            if (
                not success
                and motion_session.stack_running
                and not args.no_auto_return
            ):
                recovery = _run_failure_recovery(
                    args, release_hand=failure_release_hand
                )
                outcome = str(recovery.get("outcome") or "unknown")
                record("failure_recovery", outcome=outcome, detail=recovery)
                print(f"failure recovery outcome: {outcome}")
                if recovery.get("power_off_required"):
                    print(
                        "POWER OFF NOW: failure recovery reports an unhealthy "
                        "or unverifiable arm / failed stop. Do not restart the "
                        "stack; power the robot off and let it cool before any "
                        "read-only inspection.",
                        file=sys.stderr,
                    )
            elif (
                not success
                and motion_session.stack_running
                and args.no_auto_return
            ):
                print(
                    "WARNING: --no-auto-return is set; failure recovery is "
                    "disabled and the legacy stop decision is used.",
                    file=sys.stderr,
                )
            if success and post_close_cleanup is not None:
                action, reason = post_close_cleanup
            else:
                action, reason = failure_cleanup_decision(
                    success=success,
                    stack_started=motion_session.stack_started,
                    stack_running=motion_session.stack_running,
                    recovery_outcome=(recovery or {}).get("outcome"),
                    stop_on_failure=args.stop_stack_on_failure,
                    no_auto_return=args.no_auto_return,
                )
            if action == "stop":
                print(f"stack cleanup: {reason}")
                motion_session.request_stop()
                try:
                    _run([SCRIPT, "stop"], timeout=60.0)
                    _wait_no_stack(20.0)
                    _wait_arm_sdk(0, timeout=10.0)
                    motion_session.stop_complete()
                except Exception as exc:
                    print(f"WARNING: stack cleanup problem: {exc}", file=sys.stderr)
                    if success:
                        rc = 1
            elif action == "verify_stopped":
                # Recovery already stopped the stack (or confirmed it was not
                # running).  Verify the ownership state before marking the
                # session complete.
                try:
                    _wait_no_stack(10.0)
                    _wait_arm_sdk(0, timeout=5.0)
                    motion_session.request_stop()
                    motion_session.stop_complete()
                    print(f"stack cleanup: {reason}")
                except Exception as exc:
                    print(
                        f"WARNING: post-recovery stack verification: {exc}",
                        file=sys.stderr,
                    )
            elif action == "hold":
                print("WARNING: execution failed; arm stack left RUNNING and "
                      "engaged at the current pose for safety.", file=sys.stderr)
                if recovery is not None:
                    print(
                        "WARNING: failure recovery did not confirm handover "
                        "rest; follow the recovery messages above before "
                        "touching the stack.",
                        file=sys.stderr,
                    )
                print("Do not stop it until the arms are safely returned or the "
                      "operator accepts the release; inspect first, then use "
                      "./scripts/run_g1_moveit.sh stop deliberately.",
                      file=sys.stderr)
                if args.auto_release_after > 0.0:
                    print(
                        "WARNING: auto_release_after is nonzero ("
                        f"{args.auto_release_after:.1f}s); the arms may release "
                        "automatically after that gap.",
                        file=sys.stderr,
                    )
        try:
            _cleanup_camera(args)
        except Exception as exc:
            print(f"WARNING: camera/video cleanup problem: {exc}", file=sys.stderr)
            if success:
                rc = 1
        if success:
            print("stack stopped; camera helper stopped; "
                  f"video_hub_pc4 -> {args.video_after}")
    if run is not None:
        try:
            run.close(status="ok" if success else "failed", return_code=rc)
        except Exception as exc:  # noqa: BLE001
            print(f"WARNING: run record close failed: {exc}", file=sys.stderr)
    if rc == 0:
        _run([WS / "scripts" / "ai_preflight.sh"], timeout=60.0, check=False)
    return rc


def cleanup(args) -> int:
    _cleanup_camera(args)
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    sub = p.add_subparsers(dest="command", required=True)

    def common(sp):
        sp.add_argument("--scene-url", default=DEFAULT_SCENE_URL)
        sp.add_argument("--leave-camera", action="store_true",
                        help="do not stop the camera helper or change video")
        sp.add_argument("--video-after", choices=("on", "off", "keep"),
                        default="on")

    prep = sub.add_parser("prepare")
    prep.add_argument("--scene-url", default=DEFAULT_SCENE_URL)
    prep.add_argument("--frames", type=int, default=5)
    prep.add_argument("--scene-timeout", type=float, default=20.0)
    prep.add_argument("--sim-verify", action="store_true",
                      help="also run the MuJoCo staged replay before reporting")
    prep.add_argument(
        "--pre-grasp-height",
        type=float,
        default=None,
        help="prefer this pre-grasp height in metres (e.g. 0.25) before the "
             "standard 20 cm-first candidate order; the normal fallbacks are "
             "still tried if it cannot be planned (default: standard order)",
    )
    prep.add_argument(
        "--target-retract-x",
        type=float,
        default=0.0,
        help="retract the grasp target this many metres towards the robot "
             "(pelvis -x) so the open hand descends behind the bottle cap "
             "(default 0; max 0.08)",
    )
    prep.add_argument(
        "--pre-grasp-retract-x",
        type=float,
        default=None,
        help="retract the pre-grasp this many metres towards the robot "
             "(default: same as --target-retract-x; larger values give a "
             "diagonal descent with more cap clearance; max 0.10)",
    )
    prep.add_argument(
        "--descent-retract-x",
        type=float,
        default=0.0,
        help="retract-then-forward descent (I-48): descend vertically at "
             "grasp_x - this many metres, then move forward to the normal "
             "grasp target and close there; default 0; max 0.08",
    )
    prep.add_argument(
        "--approach-staging",
        action="store_true",
        help="I-51: approach via a high right-side staging pose first, then "
             "move over the table at height to the pre-grasp (default off)",
    )
    prep.add_argument(
        "--side-approach",
        action="store_true",
        help="I-52: low side approach: closed hand ends at a right-side "
             "pre-grasp, opens there, lowers at the right side to about 5 cm "
             "above the table, then moves laterally in to the bottle body. "
             "Uses the 150 mm approach guard floor (default off)",
    )
    prep.add_argument(
        "--side-right",
        type=float,
        default=0.14,
        help="I-52: right offset (pelvis -y) of the side pre-grasp and "
             "side-low waypoint (default 0.14 m)",
    )
    prep.add_argument(
        "--side-up",
        type=float,
        default=0.14,
        help="I-52: closed-hand side pre-grasp height above the grasp target; "
             "must let the open hand clear the 150 mm approach guard "
             "(default 0.14 m)",
    )
    prep.add_argument(
        "--side-low-up",
        type=float,
        default=0.03,
        help="I-52: open-hand side-low waypoint height above the grasp target "
             "(default 0.03 m, about 5 cm table clearance)",
    )
    prep.add_argument(
        "--forward-approach",
        action="store_true",
        help="I-53: forward/sagittal approach: select the pre-grasp IK branch "
             "closest to the rest pose so the closed hand rises forward (+X) "
             "to the pre-grasp instead of abducting to the upper right "
             "(default off)",
    )
    prep.add_argument(
        "--approach-back-x",
        type=float,
        default=0.0,
        help="extend the raised approach table guard this many metres behind "
             "the measured table edge so the closed hand cannot dip low "
             "behind the visible edge (default 0; approach only)",
    )
    prep.add_argument(
        "--grasp-height-above-table",
        type=float,
        default=None,
        help="I-55: grasp-link height above the table plane in metres "
             "(default: planner default 0.10).  Raise to about 0.115 to "
             "compensate the ~13 mm real-arm sag at the low forward target "
             "while keeping the open hand above the 10 mm table clearance "
             "guard; the closed hand then lands near the nominal 10 cm grasp "
             "height.  I-66: lower to 0.08-0.10 only together with an "
             "upright palm (--approach-down-deg <= 5), where the fingers "
             "extend horizontally and keep ~36-56 mm of table clearance.  "
             "Allowed range [0.08, 0.13].",
    )
    prep.add_argument(
        "--close-thumb-delay",
        type=float,
        default=None,
        help="I-64: hold the thumb back this many seconds during the close "
             "so the index/middle fingers close first (0-2 s; default 0 = "
             "simultaneous close).  Passed to --sim-verify so the rehearsal "
             "matches the real close, recorded in the preview, and inherited "
             "by execute when its --close-thumb-delay is omitted.",
    )
    prep.add_argument(
        "--approach-down-deg",
        type=float,
        default=None,
        help="I-65: downward tilt of the palm approach axis in degrees "
             "(default 30; 0-30 allowed).  Smaller values keep the palm more "
             "upright/vertical; the grasp target position is unchanged.  "
             "Example: 10 or 15.",
    )
    prep.add_argument(
        "--plan-samples",
        type=int,
        default=1,
        help="P1.5: independently sample this many accepted OMPL plans at the "
             "first feasible configuration (1-5; default 1 = historical "
             "first-accepted behaviour) and pick the lowest offline gravity "
             "torque/duration proxy among them.  All candidates still pass "
             "the full MoveIt guard/collision checks; ranking never relaxes "
             "a safety gate.  Recording in grasp_preview.json.",
    )

    exe = sub.add_parser("execute")
    common(exe)
    exe.add_argument("--yes", action="store_true")
    exe.add_argument("--confirm-window-s", type=float, default=1800.0)
    exe.add_argument(
        "--auto-release-after", type=float, default=0.0,
        help="arm_sdk auto-release gap in seconds (default 0 disables it so "
             "the stack can hold a failed/inspectable pose without dropping)",
    )
    exe.add_argument(
        "--stop-stack-on-failure", action="store_true",
        help="legacy behavior: stop the arm stack immediately after an "
             "execution failure.  The default failure path first tries to "
             "return the right arm to handover rest and only then stops; "
             "this flag only applies with --no-auto-return.",
    )
    exe.add_argument(
        "--no-auto-return", action="store_true",
        help="do not run the automatic failure recovery (return-to-rest / "
             "unhealthy-arm stop); use the pre-2026-12-18 cleanup behavior",
    )
    exe.add_argument(
        "--recovery-timeout", type=float, default=270.0,
        help="wall-clock limit for the failure recovery / return-to-rest "
             "program (default 270 s; must exceed failure_recovery's own "
             "worst-case budget of status+health+return+stop)",
    )
    exe.add_argument(
        "--return-after-close",
        action="store_true",
        help="after a successful close, open the right hand to release any "
             "held object at the grasp pose, then return the right arm to "
             "handover rest in the same engaged stack before stopping it "
             "(opt-in; the object is released, not carried).  Opening first "
             "is required because a closed hand at the grasp pose overlaps "
             "the static bottle and MoveIt rejects the retrace start state "
             "(I-56).  Default is the historical stop-at-grasp-pose cleanup.",
    )
    exe.add_argument(
        "--post-run-hold-s", type=float, default=2.0,
        help="seconds to hold the closed grasp after a successful close; the "
             "hold runs inside run_live_grasp with continuous right-hand motor "
             "and arm-health monitoring, and EXECUTE_OK is printed only after "
             "it completes.  A fault during the hold fails the run and goes "
             "through the normal release + retrace recovery",
    )
    exe.add_argument("--live-timeout", type=float, default=600.0)
    exe.add_argument(
        "--replan-every-approach-piece",
        action="store_true",
        help="legacy strict live-grasp behavior: replan from measured state "
             "before every <=0.45 rad approach piece instead of reusing the "
             "remaining pieces of the current plan (default reuses them only "
             "after refreshing the live scene and checking the measured start, "
             "guard and current-state validity; any mismatch replans).",
    )
    exe.add_argument(
        "--direct-approach", action="store_true",
        help="plan the closed-hand approach straight to q_pre instead of the "
             "saved intermediate checkpoints; all table guards, live scene "
             "checks, segment limits and MotionGuard stay enforced.  Reduces "
             "the number of planning holds/hand-offs on the way to q_pre.",
    )
    exe.add_argument(
        "--forward-stage-checkpoints", action="store_true",
        help="use only the prepared plan's forward staging poses (wind-up, "
             "forward lift, rise above table) plus q_pre as approach "
             "checkpoints instead of every saved segment endpoint.  Gives the "
             "live runner one OMPL leg per prepared forward stage, removing "
             "most per-checkpoint planning holds while every table guard, "
             "live-scene gate, segment limit and MotionGuard still applies to "
             "every piece.  Requires a plan prepared with --forward-approach; "
             "mutually exclusive with --direct-approach.",
    )
    exe.add_argument(
        "--live-target-correction",
        action="store_true",
        help="allow the live runner to shift the descent target by the bounded "
             "live-vs-plan bottle/table offset. Default is off: without it, "
             "descent fails closed when live-vs-plan drift exceeds 12 mm / "
             "1.25 deg. Only enable when the live RGB-D scene is trusted; "
             "correction is capped at 20 mm xy / 30 mm z / 2 deg.",
    )
    exe.add_argument(
        "--freeze-descent-correction",
        action="store_true",
        help="I-47: with --live-target-correction, take the bounded correction "
             "once from the first descent measurement and reuse it for later "
             "segments, so an open hand that nudges the bottle does not make "
             "the target chase it. Same safety bounds/gates; no effect unless "
             "--live-target-correction is set. Default off.",
    )
    exe.add_argument(
        "--live-table-angle-tol-deg", type=float, default=None,
        help="per-run override for the live table-normal tolerance in degrees "
             "(default: safety profile 2.0 deg; capped at 4.0 deg). Only the "
             "angle gate is relaxed; table-offset, bottle-centre and clearance "
             "guards are unchanged. Logged; intended for a verified static "
             "table with robot torso/camera flex.",
    )
    exe.add_argument(
        "--live-scene-anchor-grace-s", type=float, default=None,
        help="bounded orange-cap occlusion/outlier fallback (default 0 = "
             "disabled). "
             "With >0, when the cap is hidden at q_pre/descent but the table "
             "is still measured, the live runner may use the last valid "
             "orange_cap bottle with the current live table for up to this "
             "many seconds (capped at 30).  Target correction, table/clearance "
             "gates and MotionGuard stay enforced; any table drift or stale "
             "anchor still aborts.",
    )
    exe.add_argument(
        "--checkpoint-tolerance", type=float, default=None,
        help="override the live runner's approach checkpoint tolerance in rad "
             "(default 0.05).  Also used to accept a small controller "
             "GOAL_TOLERANCE_VIOLATED (-5) on an approach/q_pre piece when the "
             "measured arm is within this tolerance; descent segments are "
             "never accepted (A-5).  Keep small (<=0.10).",
    )
    exe.add_argument(
        "--scene-timeout", type=float, default=None,
        help="override the live runner's per-request live-scene HTTP timeout "
             "in seconds (default 5.0; allowed [2, 30]).  Does not loosen any "
             "scene gate; use when a 5-frame measurement at an occluded "
             "q_pre/descent pose, or a request queued behind the during-motion "
             "watcher, needs longer than 5 s.",
    )
    exe.add_argument(
        "--policy-bundle", default=None,
        help="optional validated PolicyBundle (YAML/JSON) whose mutable fields "
             "fill unset execute/recovery flags; explicit CLI flags win.  The "
             "SafetyProfile, kp/kd, limits and approval gate remain frozen; "
             "policy bounds are enforced before any robot command.",
    )
    exe.add_argument(
        "--live-scene-anchor-retries", type=int, default=None,
        help="override live runner orange-cap anchor retries (default 2)",
    )
    exe.add_argument(
        "--live-scene-anchor-retry-delay-s", type=float, default=None,
        help="override live runner anchor retry delay (default 0.4 s)",
    )
    exe.add_argument(
        "--open-settle-s", type=float, default=None,
        help="override post-open camera settle time (default 0.5 s)",
    )
    exe.add_argument(
        "--return-attempts", type=int, default=None,
        help="override failure_recovery same-stack return attempts (default 2)",
    )
    exe.add_argument(
        "--return-retry-delay", type=float, default=None,
        help="override failure_recovery return retry delay (default 0.5 s)",
    )
    exe.add_argument(
        "--arm-temperature-warn", type=float, default=None,
        help="legacy single-threshold mode: warning level in C (with "
             "--arm-temperature-stop; default 65 C when that mode is used). "
             "If omitted, the per-channel casing/winding defaults below apply.",
    )
    exe.add_argument(
        "--arm-temperature-stop", type=float, default=None,
        help="legacy single-threshold mode: soft stop in C (default 80 C when "
             "that mode is used; capped at 80 C by execute).",
    )
    exe.add_argument(
        "--arm-casing-temperature-warn", type=float, default=70.0,
        help="per-channel mode: warn when casing (temperature[0]) >= this "
             "value in C (default 70 C)",
    )
    exe.add_argument(
        "--arm-casing-temperature-stop", type=float, default=78.0,
        help="per-channel mode: soft stop when casing >= this value in C "
             "(default 78 C; must stay below failure_recovery's 85 C hard stop)",
    )
    exe.add_argument(
        "--arm-winding-temperature-warn", type=float, default=85.0,
        help="per-channel mode: warn when winding (temperature[1]) >= this "
             "value in C (default 85 C)",
    )
    exe.add_argument(
        "--arm-winding-temperature-stop", type=float, default=95.0,
        help="per-channel mode: soft stop when winding >= this value in C "
             "(default 95 C; must stay below failure_recovery's 115 C hard stop)",
    )
    exe.add_argument(
        "--handover-rest-tolerance", type=float, default=None,
        help="temporary fresh /arm_sdk handover rest tolerance for this run "
             "(default: stack safety profile 0.100 rad; only intended for a "
             "small known non-rest joint, e.g. left_wrist_roll, and capped at "
             "0.200 rad). The value is passed to run_g1_moveit.sh start and "
             "recorded in the run log.",
    )
    exe.add_argument(
        "--gravity-waist", action="store_true",
        help="also feed the model gravity torque at the waist joints 12-14 "
             "(same kp/kd, no gain change). Reduces torso/waist sag under "
             "arm load, which otherwise shows up as live table-angle drift. "
             "Passed to run_g1_moveit.sh start as gravity_waist:=true.",
    )
    exe.add_argument(
        "--close-thumb-delay", type=float, default=None,
        help="I-64: hold the thumb back this many seconds during a hand close "
             "so the index/middle fingers close first (0-2 s).  If omitted, "
             "the value recorded by prepare is used (the one --sim-verify "
             "rehearsed; 0.0 for an old preview without it).  An explicit "
             "value overrides the preview and warns if it differs.  Forwarded "
             "to the stack as hand_close_thumb_delay:=...; same close speed, "
             "lead limit, contact/stall detection and preload.",
    )

    clean = sub.add_parser("cleanup")
    common(clean)
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "prepare":
            return prepare(args)
        if args.command == "execute":
            return execute(args)
        if args.command == "cleanup":
            return cleanup(args)
        raise SessionError(f"unknown command {args.command}")
    except SessionError as exc:
        print(f"SESSION_ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
