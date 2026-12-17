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
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

from g1_moveit import live_plan as lp  # noqa: E402
from g1_moveit.hand_bridge import CLOSED  # noqa: E402
from g1_moveit.runtime_guard import (  # noqa: E402
    GuardRejected,
    fetch_live_scene,
    validate_scene_for_plan,
)

DEFAULT_SCENE_URL = "http://192.168.123.164:8765/scene"
SINGLE_JOINT = "right_elbow_joint"
SINGLE_JOINT_DELTA = -0.10
KNOWN_RADIUS = 0.0332
#: (pre-grasp height, planning attempts, allowed planning time).
#: The 15 cm approach is the historical fast path.  For the wider/closer
#: bottle area the table guard needs more search time and a higher pre-grasp;
#: 18 cm has produced valid plans at 80 and 200 attempts.  The extra retries
#: are deliberate because OMPL's sampled path is stochastic.
PLAN_CANDIDATES = (
    (0.15, 80, 60.0),
    (0.18, 80, 60.0),
    (0.18, 200, 120.0),
    (0.18, 200, 120.0),
)


class SessionError(RuntimeError):
    pass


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
        raise SessionError(f"timeout after {timeout:.0f}s: {shown}") from exc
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


def _http_health(scene_url: str) -> bool:
    url = _scene_root(scene_url) + "/health"
    opener = build_opener(ProxyHandler({}))
    try:
        with opener.open(url, timeout=3.0) as response:
            data = json.loads(response.read().decode("utf-8"))
    except Exception:
        return False
    return bool(data.get("ok"))


def _require_scene_service(scene_url: str) -> None:
    if _http_health(scene_url):
        return
    raise SessionError(
        "the robot-side live scene service is not reachable. Start it on the "
        "robot (with video_hub_pc4 temporarily off): "
        "/usr/bin/python3 /home/unitree/live_scene_server.py --host "
        "192.168.123.164 --port 8765 --known-radius 0.0332"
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
    error = lp.max_abs_difference(hands["right"], CLOSED["right"])
    print(f"right hand vs measured closed rest: {error:.3f} rad max")
    if error > 0.12:
        raise SessionError(
            "the right hand is not in the closed rest pose "
            f"(max error {error:.3f} rad). Close it before preparing the "
            "closed-hand approach."
        )


def _scene_from_live(template: dict, live: dict, pose: list, waist, frames: int) -> dict:
    """Update the scene fixture from a fresh live measurement.

    The free-fit bottle centre is kept for diagnostics; the planner target
    uses the known-radius body fit returned by the current live service.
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
    if "top_z_m" in bottle_live:
        bottle["top_z_m"] = float(bottle_live["top_z_m"])
    bottle["note"] = (
        "known 66.4 mm diameter body fit from the live RGB-D service; "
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
        f"({frames}-frame median); known-radius body fit; live service reported "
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


def _generate_plan():
    env = _offline_env()
    log_path = Path("/tmp/g1_grasp_offline_plan.log")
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
            for height, attempts, plan_time in PLAN_CANDIDATES:
                print(f"trying pre-grasp height {height * 100:.0f} cm "
                      f"(attempts={attempts}, plan_time={plan_time:.0f}s) ...",
                      flush=True)
                planner = _run(
                    [sys.executable, str(TOOLS / "moveit_plan_staged.py"),
                     "--pre-grasp-height", f"{height:.2f}",
                     "--attempts", str(attempts),
                     "--plan-time", str(plan_time)],
                    timeout=300.0, env=env, check=False,
                )
                if planner.returncode == 0:
                    print(f"offline plan accepted at pre-grasp height "
                          f"{height * 100:.0f} cm")
                    return height
                print(f"pre-grasp height {height * 100:.0f} cm rejected; "
                      "trying the next candidate")
            raise SessionError(
                "offline planner failed for all retry candidates "
                f"{[(h, a) for h, a, _ in PLAN_CANDIDATES]}"
            )
        finally:
            _stop_process_group(launch)
            try:
                _wait_no_stack(20.0)
            except SessionError as exc:
                print(f"WARNING: offline stack cleanup: {exc}", file=sys.stderr)


def _sim_verify() -> None:
    _run(
        [sys.executable, str(TOOLS / "mujoco_play_staged.py"), "--long-table"],
        timeout=240.0,
    )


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
    print(f"target grasp link position: "
          f"{[round(float(v), 4) for v in target['grasp_link_position_pelvis']]}")
    print(f"pre-grasp height above grasp: "
          f"{target.get('pre_grasp_height_above_grasp_m', 0.0) * 100:.0f} cm")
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
          "with <=0.45 rad and <=8 s; arm_sdk stays engaged across segments")


def _write_preview(plan: dict, scene: dict) -> None:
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
        "pre_grasp_height_m": plan.get("target", {}).get(
            "pre_grasp_height_above_grasp_m"
        ),
    }
    PREVIEW.write_text(json.dumps(doc, indent=1), encoding="utf-8")
    print(f"preview recorded: {PREVIEW}")


def prepare(args) -> int:
    _require_scene_service(args.scene_url)
    _require_no_stack()
    if PREVIEW.exists():
        PREVIEW.unlink()
        print("cleared the previous preview (a new plan will be recorded)")
    _refresh_fixtures()
    _check_closed_hand()
    pose = _load_pose()
    waist = pose[12:15]
    live = fetch_live_scene(
        args.scene_url, waist, frames=args.frames, timeout_s=args.scene_timeout
    )
    template = json.loads(SCENE.read_text(encoding="utf-8"))
    scene = _scene_from_live(template, live, pose, waist, args.frames)
    SCENE.write_text(json.dumps(scene, indent=1), encoding="utf-8")
    print(f"updated {SCENE} from the live measurement")

    scene["reach"] = _compute_reach()
    SCENE.write_text(json.dumps(scene, indent=1), encoding="utf-8")

    selected_height = _generate_plan()
    plan = json.loads(PLAN.read_text(encoding="utf-8"))
    try:
        validate_scene_for_plan(plan, scene, max_age_s=600.0)
        recipe = lp.extract_recipe(plan)
    except (GuardRejected, lp.RecipeError) as exc:
        raise SessionError(f"new plan did not pass validation: {exc}") from exc
    if args.sim_verify:
        _sim_verify()
    _print_plan(plan, scene)
    print(f"selected pre-grasp height: {selected_height * 100:.0f} cm")
    _write_preview(plan, scene)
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
    if preview.get("plan_sha256") != _sha256(PLAN):
        raise SessionError("plan changed since prepare; re-run prepare")
    if preview.get("scene_sha256") != _sha256(SCENE):
        raise SessionError("scene fixture changed since prepare; re-run prepare")
    try:
        validate_scene_for_plan(plan, scene, max_age_s=args.confirm_window_s)
        lp.extract_recipe(plan)
    except (GuardRejected, lp.RecipeError) as exc:
        raise SessionError(f"prepared plan no longer passes the gates: {exc}") from exc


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
    _verify_preview(plan, scene, args)
    _print_plan(plan, scene)

    services = _service_status()
    if services.get("ai_sport") != 0:
        raise SessionError(
            f"ai_sport is not running (status={services.get('ai_sport')}); "
            "refusing to continue"
        )
    print(f"services before takeover: {services}")

    stack_start_attempted = False
    stack_running = False
    success = False
    rc = 1
    try:
        if services.get("g1_arm_example") == 0:
            _switch_service("g1_arm_example", "off")
        _wait_arm_sdk(0, timeout=12.0)
        stack_start_attempted = True
        _run(
            [SCRIPT, "start", "rviz:=false", "gravity_ff:=true",
             f"auto_release_after:={args.auto_release_after}"],
            timeout=90.0,
        )
        _wait_arm_sdk(1, ["g1_trajectory"], timeout=15.0)
        stack_running = True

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

        live = _run(
            ["ros2", "run", "g1_moveit", "run_live_grasp",
             "--scene-url", args.scene_url,
             "--scene-max-age-s", str(args.confirm_window_s),
             "--selfcheck-confirmed", "--yes"],
            timeout=args.live_timeout,
        )
        if live.returncode != 0 or "grasp sequence complete" not in live.stdout:
            raise SessionError("live grasp did not complete")

        success = True
        rc = 0
        print("EXECUTE_OK")
        if args.post_run_hold_s > 0.0:
            print(f"holding the result for {args.post_run_hold_s:.1f}s before cleanup")
            time.sleep(args.post_run_hold_s)
    except SessionError as exc:
        print(f"EXECUTE_FAILED: {exc}", file=sys.stderr)
    finally:
        if stack_start_attempted:
            stop_stack = success or args.stop_stack_on_failure or not stack_running
            if stop_stack:
                try:
                    _run([SCRIPT, "stop"], timeout=60.0)
                    _wait_no_stack(20.0)
                    _wait_arm_sdk(0, timeout=10.0)
                except Exception as exc:
                    print(f"WARNING: stack cleanup problem: {exc}", file=sys.stderr)
                    if success:
                        rc = 1
            else:
                print("WARNING: execution failed; arm stack left RUNNING and "
                      "engaged at the current pose for safety.", file=sys.stderr)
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
        help="old behavior: stop the arm stack after any execution failure. "
             "By default a failure leaves the stack running and holding the "
             "current pose so the operator can inspect/return it deliberately.",
    )
    exe.add_argument("--post-run-hold-s", type=float, default=2.0)
    exe.add_argument("--live-timeout", type=float, default=600.0)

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
