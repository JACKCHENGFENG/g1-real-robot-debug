"""Runtime safety guards for replaying a stored staged plan on the robot.

The guards in this module are deliberately pure Python so they can be tested
without ROS, DDS or a real robot.  They cover two needs from hard rule 10:

* :func:`validate_scene_for_plan` refuses a plan unless it was generated from
  the current camera measurement, the measurement is recent, and the long-table
  guard keeps at least a 5 mm vertical margin.
* :class:`MotionGuard` watches the live joint state and action feedback while an
  arm trajectory is running.  It raises a fault on sustained tracking error,
  gross torque overload, excessive measured joint speed, a change of the robot
  mode, or missing live data.  ``run_staged_plan`` cancels the action on a
  fault.  This is a joint-space safety net, not a force/torque sensor: a light
  touch can still be below its thresholds.

The code here says "gross torque" on purpose.  The torque estimate is the
robot's ``motor_state[].tau_est`` and the limits are a fraction of the URDF
effort limit; they are a last-resort protection, not a calibrated contact
detector.
"""

from __future__ import annotations

import copy
import json
import math
import threading
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime, timedelta
from typing import Dict, Optional
from urllib.error import URLError
from urllib.parse import urlencode
from urllib.request import ProxyHandler, build_opener

from g1_core.deployment import (
    DeploymentError,
    check_service_metadata,
    local_service_code,
)
from g1_core.robot_model import ARM_EFFORT_LIMIT_NM
from g1_core.safety_profile import DEFAULT_SAFETY_PROFILE as _SAFETY

#: Effort limits are model data; the fraction and all guard thresholds come
#: from the single versioned SafetyProfile.  The names remain for callers.
DEFAULT_SCENE_MAX_AGE_S = _SAFETY.scene_max_age_s
DEFAULT_TABLE_MARGIN_M = _SAFETY.live_table_margin_m
DEFAULT_PLAN_TABLE_FALLBACK_MARGIN_M = _SAFETY.plan_table_fallback_margin_m
DEFAULT_TORQUE_LIMIT_SCALE = _SAFETY.torque_limit_scale
DEFAULT_MAX_TRACKING_ERROR_RAD = _SAFETY.max_tracking_error_rad
DEFAULT_TRACKING_ERROR_HOLD_S = _SAFETY.tracking_error_hold_s
DEFAULT_MAX_MEASURED_SPEED_RAD_S = _SAFETY.max_measured_speed_rad_s
DEFAULT_STARTUP_GRACE_S = _SAFETY.startup_grace_s
DEFAULT_LOWSTATE_TIMEOUT_S = _SAFETY.lowstate_timeout_s
DEFAULT_FEEDBACK_TIMEOUT_S = _SAFETY.feedback_timeout_s

#: Tolerances for the live RGB-D measurement during motion.  They are wider
#: than the offline gate because the camera sees one object at a time and the
#: arm/lighting cause a few millimetres of noise.  Exceeding them aborts the
#: run rather than trying to servo from a noisy measurement.
DEFAULT_LIVE_TABLE_OFFSET_TOL_M = _SAFETY.live_table_offset_tolerance_m
DEFAULT_LIVE_TABLE_ANGLE_TOL_RAD = _SAFETY.live_table_angle_tolerance_rad
DEFAULT_LIVE_BOTTLE_XY_TOL_M = _SAFETY.live_bottle_xy_tolerance_m
DEFAULT_LIVE_SCENE_TIMEOUT_S = _SAFETY.live_scene_timeout_s

#: Tolerances for "the plan's embedded scene is the current fixture".  These
#: are intentionally tight: the fixture should be copied verbatim into the
#: plan.  A remeasurement that differs at all must be followed by a replan.
_POSITION_TOL_M = 5e-4
_ANGLE_TOL_RAD = 5e-4


def table_guard_candidates(
    plan_margin_m: float,
    live_margin_m: float,
    fallback_margin_m: float,
) -> tuple[float, ...]:
    """Descending table-guard margins to try for a live planning segment.

    The plan's own guard is the preferred planning margin.  If the measured
    current state is already inside that boundary, use a smaller fallback
    margin rather than refusing a state that still satisfies the live safety
    floor.  The live margin is always the last candidate and is never reduced.
    """
    plan = float(plan_margin_m)
    live = float(live_margin_m)
    fallback = float(fallback_margin_m)
    if any(not math.isfinite(v) or v <= 0.0 for v in (plan, live, fallback)):
        raise ValueError("table guard margins must be finite and positive")
    plan = max(plan, live)
    fallback = min(max(fallback, live), plan)
    return tuple(dict.fromkeys((plan, fallback, live)))


#: The closed-hand approach is planned under a raised table guard so the arm
#: stays well above the tabletop while crossing the table edge.  The saved
#: 20 cm guard left the internal checkpoint at only ~200 mm clearance, so a
#: 7.7 mrad waist drift (1.8 mm at the hand) made that fixed checkpoint an
#: invalid planning target (2026-12-18, I-26).  Live re-planning may lower the
#: *planning* guard along this ladder, but never below 15 cm: the live table
#: safety floor (5 mm), the continuous clearance guard (10 mm) and the
#: descent guard (20 mm) are unchanged.  The bottle remains a live collision
#: object and the handoff target is still a 20 cm pre-grasp.
DEFAULT_APPROACH_GUARD_FALLBACK_M = 0.18
MIN_APPROACH_GUARD_MARGIN_M = 0.15


def approach_guard_candidates(
    plan_margin_m: float,
    fallback_margin_m: float = DEFAULT_APPROACH_GUARD_FALLBACK_M,
    floor_margin_m: float = MIN_APPROACH_GUARD_MARGIN_M,
) -> tuple[float, ...]:
    """Descending raised-table guard margins for live approach re-planning.

    The plan's nominal guard is preferred.  If a fixed checkpoint or a path
    becomes invalid under it after a small live waist drift, the runner may
    retry at the fallback and then at the hard floor.  The floor is enforced
    here, not just in the CLI, so a profile or caller cannot silently lower
    the approach clearance below 15 cm.
    """
    plan = float(plan_margin_m)
    fallback = float(fallback_margin_m)
    floor = float(floor_margin_m)
    if any(not math.isfinite(v) or v <= 0.0 for v in (plan, fallback, floor)):
        raise ValueError("approach guard margins must be finite and positive")
    if floor < MIN_APPROACH_GUARD_MARGIN_M - 1e-12:
        raise ValueError(
            "approach guard floor cannot be below the hard floor "
            f"{MIN_APPROACH_GUARD_MARGIN_M * 1000:.0f} mm"
        )
    # Raising the guard is always allowed (it is stricter); lowering it below
    # the hard floor is not.
    plan = max(plan, floor)
    fallback = min(max(fallback, floor), plan)
    return tuple(dict.fromkeys((plan, fallback, floor)))


class GuardRejected(RuntimeError):
    """The plan or robot state is not allowed to proceed."""


@dataclass(frozen=True)
class GuardFault:
    kind: str
    message: str
    joint: Optional[str] = None
    value: Optional[float] = None


def _parse_time(value, label: str) -> datetime:
    if not isinstance(value, str) or not value:
        raise GuardRejected(f"{label} is missing or is not an ISO timestamp: {value!r}")
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError as exc:
        raise GuardRejected(f"{label} is not a valid ISO timestamp: {value!r}") from exc
    if parsed.tzinfo is None:
        raise GuardRejected(f"{label} must include a timezone: {value!r}")
    return parsed


def _vector(value, length: int, label: str) -> Sequence[float]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise GuardRejected(f"{label} is not a vector: {value!r}")
    if len(value) != length:
        raise GuardRejected(f"{label} has {len(value)} entries, expected {length}")
    try:
        return [float(v) for v in value]
    except (TypeError, ValueError) as exc:
        raise GuardRejected(f"{label} contains a non-number: {value!r}") from exc


def _number(value, label: str) -> float:
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise GuardRejected(f"{label} is not a number: {value!r}") from exc


def _normal_angle(a: Sequence[float], b: Sequence[float]) -> float:
    # Both plane normals point upward and are nearly unit length.  Normalise
    # defensively instead of assuming it.
    na = math.sqrt(sum(v * v for v in a))
    nb = math.sqrt(sum(v * v for v in b))
    if na <= 0.0 or nb <= 0.0:
        raise GuardRejected("table plane normal has zero length")
    dot = sum(x * y for x, y in zip(a, b)) / (na * nb)
    return math.acos(max(-1.0, min(1.0, dot)))


def _scene_error_messages(plan_scene: Mapping, current_scene: Mapping) -> list[str]:
    errors: list[str] = []
    try:
        pt = plan_scene["table"]
        ct = current_scene["table"]
        pb = plan_scene["bottle"]
        cb = current_scene["bottle"]
    except (KeyError, TypeError) as exc:
        raise GuardRejected(f"scene lacks table/bottle data: {exc}") from exc

    table_keys = ("x_min", "x_max", "y_min", "y_max", "plane_offset")
    for key in table_keys:
        p = _number(pt.get(key), f"plan scene table.{key}")
        c = _number(ct.get(key), f"current scene table.{key}")
        if abs(p - c) > _POSITION_TOL_M:
            errors.append(f"table.{key} differs by {abs(p - c) * 1000:.2f} mm")

    pn = _vector(pt.get("plane_normal"), 3, "plan scene table.plane_normal")
    cn = _vector(ct.get("plane_normal"), 3, "current scene table.plane_normal")
    angle = _normal_angle(pn, cn)
    if angle > _ANGLE_TOL_RAD:
        errors.append(f"table normal differs by {math.degrees(angle):.3f} deg")

    pxy = _vector(pb.get("axis_base_xy"), 2, "plan scene bottle.axis_base_xy")
    cxy = _vector(cb.get("axis_base_xy"), 2, "current scene bottle.axis_base_xy")
    dxy = math.hypot(pxy[0] - cxy[0], pxy[1] - cxy[1])
    if dxy > _POSITION_TOL_M:
        errors.append(f"bottle centre differs by {dxy * 1000:.2f} mm")

    bottle_keys = ("body_radius_m", "body_top_h_m", "shoulder_top_h_m", "cap_top_h_m")
    for key in bottle_keys:
        p = _number(pb.get(key), f"plan scene bottle.{key}")
        c = _number(cb.get(key), f"current scene bottle.{key}")
        if abs(p - c) > _POSITION_TOL_M:
            errors.append(f"bottle.{key} differs by {abs(p - c) * 1000:.2f} mm")
    return errors


def validate_scene_for_plan(
    plan: Mapping,
    scene: Mapping,
    *,
    now: Optional[datetime] = None,
    max_age_s: float = DEFAULT_SCENE_MAX_AGE_S,
    table_margin_m: float = DEFAULT_TABLE_MARGIN_M,
) -> Dict[str, float]:
    """Validate a plan's embedded scene against the current camera fixture.

    The plan is required to embed ``scene.measured_at`` (``moveit_plan_staged.py``
    writes it).  The current fixture must be no older than ``max_age_s`` and
    must have been measured no later than the plan was created.  The table and
    bottle geometry must match exactly within sub-millimetre tolerance.
    """
    now = now or datetime.now().astimezone()
    if now.tzinfo is None:
        raise GuardRejected("now must be timezone-aware")
    plan_scene = plan.get("scene")
    if not isinstance(plan_scene, Mapping):
        raise GuardRejected("plan has no embedded scene")

    plan_measured = _parse_time(plan_scene.get("measured_at"), "plan scene measured_at")
    current_measured = _parse_time(scene.get("measured_at"), "current scene measured_at")
    plan_created = _parse_time(plan.get("created_at"), "plan created_at")

    errors: list[str] = []
    scene_age = (now - current_measured).total_seconds()
    if scene_age < -5.0:
        errors.append(f"camera scene timestamp is {abs(scene_age):.1f} s in the future")
    elif scene_age > max_age_s:
        errors.append(
            f"camera scene is {scene_age:.1f} s old (limit {max_age_s:.1f} s); "
            "remeasure before planning/executing"
        )
    if plan_created < current_measured - timedelta(seconds=1.0):
        errors.append(
            "plan was created before the current camera measurement; replan from "
            "the new scene first"
        )
    if abs((plan_measured - current_measured).total_seconds()) > 0.05:
        errors.append("plan's embedded scene timestamp is not the current fixture")

    guard = plan.get("table_guard")
    if not isinstance(guard, Mapping) or not guard.get("enabled"):
        errors.append("plan has no enabled long-table guard")
    else:
        margin = _number(guard.get("top_margin_m"), "plan table_guard.top_margin_m")
        if margin < table_margin_m:
            errors.append(
                f"table guard vertical margin {margin * 1000:.1f} mm is below "
                f"the required {table_margin_m * 1000:.1f} mm"
            )

    errors.extend(_scene_error_messages(plan_scene, scene))
    if errors:
        raise GuardRejected("; ".join(errors))
    return {
        "scene_age_s": scene_age,
        "plan_age_s": (now - plan_created).total_seconds(),
        "table_margin_m": float(guard.get("top_margin_m", 0.0)),
    }


def _live_scene_errors(
    plan_scene: Mapping,
    live: Mapping,
    *,
    table_offset_tol_m: float,
    table_angle_tol_rad: float,
    bottle_xy_tol_m: float,
) -> tuple[list[str], Dict[str, float]]:
    if not isinstance(live, Mapping) or not live.get("ok"):
        raise GuardRejected(f"live scene is not ok: {live!r}")
    try:
        pt = plan_scene["table"]
        pb = plan_scene["bottle"]
        lt = live["table"]
        lb = live["bottle"]
    except (KeyError, TypeError) as exc:
        raise GuardRejected(f"live scene lacks table/bottle data: {exc}") from exc

    errors: list[str] = []
    plan_normal = _vector(pt.get("plane_normal"), 3, "plan table normal")
    live_normal = _vector(lt.get("plane_normal"), 3, "live table normal")
    angle = _normal_angle(plan_normal, live_normal)
    if angle > table_angle_tol_rad:
        errors.append(
            f"live table normal differs by {math.degrees(angle):.2f} deg "
            f"(limit {math.degrees(table_angle_tol_rad):.1f})"
        )
    plan_offset = _number(pt.get("plane_offset"), "plan table plane_offset")
    live_offset = _number(lt.get("plane_offset"), "live table plane_offset")
    offset_error = abs(plan_offset - live_offset)
    if offset_error > table_offset_tol_m:
        errors.append(
            f"live table height differs by {offset_error * 1000:.1f} mm "
            f"(limit {table_offset_tol_m * 1000:.1f})"
        )

    pxy = _vector(pb.get("axis_base_xy"), 2, "plan bottle centre")
    lxy = _vector(lb.get("axis_base_xy"), 2, "live bottle centre")
    centre_error = math.hypot(pxy[0] - lxy[0], pxy[1] - lxy[1])
    if centre_error > bottle_xy_tol_m:
        errors.append(
            f"live bottle centre differs by {centre_error * 1000:.1f} mm "
            f"(limit {bottle_xy_tol_m * 1000:.1f})"
        )
    # I-30: at frames=2 the orange cap was often not detected and the live
    # service silently fell back to the known-radius body fit (biased ~12 mm
    # at rest, much worse when the arm entered the camera view, with a bogus
    # 0.27 m cap height).  When the plan used the opaque orange cap, do not
    # accept a body-fit bottle centre as if it were the same anchor.
    plan_anchor = pb.get("axis_source") if isinstance(pb, Mapping) else None
    live_anchor = lb.get("axis_source") if isinstance(lb, Mapping) else None
    if plan_anchor == "orange_cap" and live_anchor not in (None, "orange_cap"):
        errors.append(
            f"live bottle anchor fell back to {live_anchor or 'missing'} "
            "(orange cap not detected); body-fit centre is not trusted"
        )
    if live_anchor == "orange_cap":
        plan_h = pb.get("cap_top_h_m") if isinstance(pb, Mapping) else None
        live_h = lb.get("cap_top_h_m") if isinstance(lb, Mapping) else None
        if plan_h is not None and live_h is not None:
            height_error = abs(float(live_h) - float(plan_h))
            if height_error > 0.030:
                errors.append(
                    f"live orange-cap height differs by "
                    f"{height_error * 1000:.1f} mm (limit 30.0)"
                )
    return errors, {
        "table_angle_deg": math.degrees(angle),
        "table_offset_mm": offset_error * 1000.0,
        "bottle_xy_mm": centre_error * 1000.0,
    }


def validate_live_scene(
    plan_scene: Mapping,
    live: Mapping,
    *,
    table_offset_tol_m: float = DEFAULT_LIVE_TABLE_OFFSET_TOL_M,
    table_angle_tol_rad: float = DEFAULT_LIVE_TABLE_ANGLE_TOL_RAD,
    bottle_xy_tol_m: float = DEFAULT_LIVE_BOTTLE_XY_TOL_M,
) -> Dict[str, float]:
    """Compare a live RGB-D measurement to the scene the plan was built on."""
    errors, metrics = _live_scene_errors(
        plan_scene, live,
        table_offset_tol_m=table_offset_tol_m,
        table_angle_tol_rad=table_angle_tol_rad,
        bottle_xy_tol_m=bottle_xy_tol_m,
    )
    if errors:
        raise GuardRejected("; ".join(errors))
    return metrics


_ANCHOR_OCCLUSION_MARKERS = (
    "orange cap not detected",
    "body_known_radius",
    "body-fit centre is not trusted",
    "anchor fell back",
    # During descent the opening hand/arm can partially occlude the cap so the
    # detector still reports an orange cap but with a badly biased height
    # (2026-12-19 16:41: 47.6 mm vs 30 mm limit).  This is the same occlusion
    # class and is eligible for the bounded last-valid fallback; all table and
    # height gates are re-checked on the synthetic scene.
    "orange-cap height differs",
    "orange cap height differs",
)

_BOTTLE_OUTLIER_MARKERS = (
    "bottle centre differs",
    "bottle center differs",
)


def is_anchor_occlusion_error(error: BaseException | str) -> bool:
    """Return True for the known orange-cap occlusion/anchor-fallback errors.

    Only these errors are eligible for a short measurement retry (I-44): the
    arm/hand can transiently hide the orange cap while the hand is opening or
    moving at q_pre.  Table drift, bottle-centre drift and every other
    ``GuardRejected`` condition are never retried here; their gates stay
    exactly as strict as before.
    """
    text = str(error).lower()
    return any(marker in text for marker in _ANCHOR_OCCLUSION_MARKERS)


def is_bottle_outlier_error(error: BaseException | str) -> bool:
    """Return True when the live orange-cap centre jumps beyond its gate.

    At q_pre/descent the opening hand can make the detector report a spurious
    orange cap 30+ mm from the bottle (2026-12-19 17:06: 30.1 mm jump while
    descending).  This predicate is intentionally separate from
    :func:`is_anchor_occlusion_error`: callers may only treat it as an
    outlier during descent and only with the bounded last-valid fallback.
    The approach/startup paths must keep failing closed on a real jump.
    """
    text = str(error).lower()
    return any(marker in text for marker in _BOTTLE_OUTLIER_MARKERS)


def is_live_scene_timeout_error(error: BaseException | str) -> bool:
    """Return True when one live-scene HTTP request exceeded its timeout.

    A 5-frame measurement can be slow while the arm/hand occludes the cap,
    and the during-motion watcher can hold the robot-side camera lock when the
    next pre-plan request arrives.  This predicate lets the caller retry one
    request (never loosen any scene gate); connection-refused and invalid
    responses are not treated as timeouts.
    """
    text = str(error).lower()
    return "live scene service unreachable" in text and "timed out" in text


def fetch_live_scene(
    url: str,
    waist,
    *,
    frames: int = 2,
    timeout_s: float = DEFAULT_LIVE_SCENE_TIMEOUT_S,
    hint_xy=None,
    hint_radius_m: Optional[float] = None,
) -> Mapping:
    """GET one live measurement from the robot-side scene service."""
    if len(waist) != 3:
        raise GuardRejected("waist must contain yaw, roll, pitch")
    params = {
        "waist": ",".join(f"{float(v):.6f}" for v in waist),
        "frames": str(int(frames)),
    }
    if hint_xy is not None or hint_radius_m is not None:
        if hint_xy is None or hint_radius_m is None:
            raise GuardRejected("hint_xy and hint_radius_m must be supplied together")
        if len(hint_xy) != 2 or float(hint_radius_m) <= 0.0:
            raise GuardRejected("invalid live-scene object hint")
        params["hint"] = (
            f"{float(hint_xy[0]):.6f},{float(hint_xy[1]):.6f},"
            f"{float(hint_radius_m):.6f}"
        )
    query = urlencode(params)
    separator = "&" if "?" in url else "?"
    target = f"{url}{separator}{query}"
    opener = build_opener(ProxyHandler({}))
    try:
        with opener.open(target, timeout=float(timeout_s)) as response:
            body = response.read()
    except (URLError, OSError, TimeoutError) as exc:
        raise GuardRejected(f"live scene service unreachable: {exc}") from exc
    try:
        data = json.loads(body.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise GuardRejected(f"live scene service returned invalid JSON: {exc}") from exc
    if not isinstance(data, Mapping) or not data.get("ok"):
        raise GuardRejected(f"live scene service error: {data!r}")
    try:
        from . import model

        local_code = local_service_code(model.workspace_root())
    except Exception:
        # An installed control package may not carry the source tools tree.
        # The protocol check still applies; only the source-hash comparison
        # needs the checkout.
        local_code = None
    try:
        check_service_metadata(data, local_code=local_code)
    except DeploymentError as exc:
        raise GuardRejected(f"live scene service version check failed: {exc}") from exc
    return data


def live_scene_hint(plan_scene: Mapping, margin_m: float = 0.02):
    """Return ``(x, y, radius)`` around the planned bottle for live detection."""
    try:
        xy = _vector(plan_scene["bottle"]["axis_base_xy"], 2, "plan bottle centre")
        radius = _number(plan_scene["bottle"]["body_radius_m"], "plan bottle radius")
    except (KeyError, TypeError) as exc:
        raise GuardRejected(f"plan scene lacks bottle hint data: {exc}") from exc
    return (xy[0], xy[1], max(0.01, radius + float(margin_m)))


class LiveSceneWatcher:
    """Poll the robot-side scene service while one arm motion is running.

    The fetch function is injectable for tests.  ``poll_once`` is deliberately
    synchronous so the comparison logic can be exercised without threads.
    """

    def __init__(
        self,
        url: str,
        plan_scene: Mapping,
        waist,
        *,
        frames: int = 2,
        timeout_s: float = DEFAULT_LIVE_SCENE_TIMEOUT_S,
        hint_xy=None,
        hint_radius_m: Optional[float] = None,
        interval_s: float = 0.2,
        table_angle_tol_rad: Optional[float] = None,
        anchor_retries: int = 0,
        anchor_retry_delay_s: float = 0.4,
        anchor_fallback_bottle: Optional[Mapping] = None,
        anchor_fallback_captured_at: Optional[float] = None,
        anchor_grace_s: float = 0.0,
        allow_bottle_outlier_fallback: bool = False,
        fetch=fetch_live_scene,
    ) -> None:
        self.url = url
        self.plan_scene = plan_scene
        self.waist = [float(v) for v in waist]
        self.frames = int(frames)
        self.timeout_s = float(timeout_s)
        self.hint_xy = hint_xy
        self.hint_radius_m = hint_radius_m
        self.interval_s = float(interval_s)
        self.table_angle_tol_rad = (
            None if table_angle_tol_rad is None else float(table_angle_tol_rad)
        )
        if isinstance(anchor_retries, bool) or int(anchor_retries) < 0:
            raise ValueError("anchor_retries must be a non-negative integer")
        if not math.isfinite(float(anchor_retry_delay_s)) or float(anchor_retry_delay_s) < 0.0:
            raise ValueError("anchor_retry_delay_s must be finite and >= 0")
        self.anchor_retries = int(anchor_retries)
        self.anchor_retry_delay_s = float(anchor_retry_delay_s)
        if (
            not math.isfinite(float(anchor_grace_s))
            or float(anchor_grace_s) < 0.0
        ):
            raise ValueError("anchor_grace_s must be finite and >= 0")
        self.anchor_fallback_bottle = (
            copy.deepcopy(dict(anchor_fallback_bottle))
            if isinstance(anchor_fallback_bottle, Mapping)
            else None
        )
        self.anchor_fallback_captured_at = (
            None
            if anchor_fallback_captured_at is None
            else float(anchor_fallback_captured_at)
        )
        self.anchor_grace_s = float(anchor_grace_s)
        self.allow_bottle_outlier_fallback = bool(
            allow_bottle_outlier_fallback
        )
        self._anchor_fallback_used = False
        self._fetch = fetch
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._fault: Optional[GuardFault] = None
        self._metrics: Optional[Dict[str, float]] = None

    @property
    def fault(self) -> Optional[GuardFault]:
        with self._lock:
            return self._fault

    @property
    def metrics(self) -> Optional[Dict[str, float]]:
        with self._lock:
            return dict(self._metrics) if self._metrics is not None else None

    @property
    def anchor_fallback_used(self) -> bool:
        with self._lock:
            return self._anchor_fallback_used

    def _validate(self, live: Mapping) -> Dict[str, float]:
        if self.table_angle_tol_rad is None:
            return validate_live_scene(self.plan_scene, live)
        return validate_live_scene(
            self.plan_scene,
            live,
            table_angle_tol_rad=self.table_angle_tol_rad,
        )

    def _fallback_from_last_valid(
        self, live: Optional[Mapping]
    ) -> Optional[Mapping]:
        """Use the last valid orange-cap bottle with the *current* live table.

        Only used when ``anchor_grace_s > 0`` and for an anchor/occlusion
        error, or for a bottle-centre outlier when the caller explicitly
        enabled descent-only outlier fallback.  The table in the returned
        scene is the current measurement; the bottle is the last orange_cap
        measurement (bounded by grace).
        """
        if (
            self.anchor_grace_s <= 0.0
            or self.anchor_fallback_bottle is None
            or self.anchor_fallback_captured_at is None
            or not isinstance(live, Mapping)
            or not isinstance(live.get("table"), Mapping)
        ):
            return None
        age = time.monotonic() - self.anchor_fallback_captured_at
        if age < -5.0 or age > self.anchor_grace_s:
            return None
        synthetic = copy.deepcopy(dict(live))
        synthetic["ok"] = True
        synthetic["bottle"] = copy.deepcopy(self.anchor_fallback_bottle)
        return synthetic

    def poll_once(self) -> Optional[GuardFault]:
        attempts = 1 + self.anchor_retries
        for attempt in range(attempts):
            live = None
            try:
                live = self._fetch(
                    self.url, self.waist, frames=self.frames,
                    timeout_s=self.timeout_s,
                    hint_xy=self.hint_xy, hint_radius_m=self.hint_radius_m,
                )
                metrics = self._validate(live)
                break
            except GuardRejected as exc:
                anchor_like = is_anchor_occlusion_error(exc) or (
                    self.allow_bottle_outlier_fallback
                    and is_bottle_outlier_error(exc)
                )
                if anchor_like:
                    synthetic = self._fallback_from_last_valid(live)
                    if synthetic is not None:
                        try:
                            metrics = self._validate(synthetic)
                        except GuardRejected:
                            synthetic = None
                        if synthetic is not None:
                            live = synthetic
                            with self._lock:
                                self._anchor_fallback_used = True
                            break
                if (
                    attempt + 1 < attempts
                    and anchor_like
                ):
                    time.sleep(self.anchor_retry_delay_s)
                    continue
                with self._lock:
                    if self._fault is None:
                        self._fault = GuardFault("live_scene", str(exc))
                    return self._fault
        with self._lock:
            self._metrics = metrics
        return None

    def _run(self) -> None:
        while not self._stop_event.is_set() and self.fault is None:
            self.poll_once()
            if self.fault is not None:
                break
            self._stop_event.wait(self.interval_s)

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("live-scene watcher already started")
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run, name="g1_live_scene_watch", daemon=True
        )
        self._thread.start()

    def stop(self, timeout_s: float = 0.3) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout_s)


class MotionGuard:
    """Watch live joint state/action feedback while one arm step runs.

    Parameters are radians, seconds, newtons-metres.  ``started_at`` is the
    ``time.monotonic()`` value when the action goal was sent; if omitted the
    constructor's current clock is used (tests pass their own values).
    """

    def __init__(
        self,
        joints: Sequence[str],
        *,
        torque_limit_scale: float = DEFAULT_TORQUE_LIMIT_SCALE,
        max_tracking_error_rad: float = DEFAULT_MAX_TRACKING_ERROR_RAD,
        tracking_error_hold_s: float = DEFAULT_TRACKING_ERROR_HOLD_S,
        max_measured_speed_rad_s: float = DEFAULT_MAX_MEASURED_SPEED_RAD_S,
        startup_grace_s: float = DEFAULT_STARTUP_GRACE_S,
        lowstate_timeout_s: float = DEFAULT_LOWSTATE_TIMEOUT_S,
        feedback_timeout_s: float = DEFAULT_FEEDBACK_TIMEOUT_S,
        started_at: Optional[float] = None,
    ) -> None:
        if not (0.0 < torque_limit_scale <= 1.0):
            raise ValueError("torque_limit_scale must be in (0, 1]")
        if max_tracking_error_rad <= 0.0 or tracking_error_hold_s < 0.0:
            raise ValueError("tracking thresholds must be positive")
        if max_measured_speed_rad_s <= 0.0:
            raise ValueError("max_measured_speed_rad_s must be positive")
        if startup_grace_s < 0.0 or lowstate_timeout_s <= 0.0 or feedback_timeout_s <= 0.0:
            raise ValueError("startup grace must be >= 0 and timeouts must be positive")
        self.joints = tuple(joints)
        self.torque_limit_scale = float(torque_limit_scale)
        self.torque_limits = {
            name: ARM_EFFORT_LIMIT_NM[name] * self.torque_limit_scale
            for name in self.joints
            if name in ARM_EFFORT_LIMIT_NM
        }
        self.max_tracking_error_rad = float(max_tracking_error_rad)
        self.tracking_error_hold_s = float(tracking_error_hold_s)
        self.max_measured_speed_rad_s = float(max_measured_speed_rad_s)
        self.startup_grace_s = float(startup_grace_s)
        self.lowstate_timeout_s = float(lowstate_timeout_s)
        self.feedback_timeout_s = float(feedback_timeout_s)
        self.started_at = time.monotonic() if started_at is None else float(started_at)

        self.expected_mode: Optional[int] = None
        self.fault: Optional[GuardFault] = None
        self.last_lowstate_at: Optional[float] = None
        self.last_feedback_at: Optional[float] = None
        self.peak_tracking_error_rad = 0.0
        self.peak_tracking_error_joint: Optional[str] = None
        self.peak_abs_speed_rad_s = 0.0
        self.peak_abs_tau_nm: Dict[str, float] = {name: 0.0 for name in self.joints}
        self._tracking_since: Optional[float] = None
        self._torque_since: Dict[str, float] = {}
        self._speed_since: Dict[str, float] = {}

    # -- internal helpers ---------------------------------------------------

    def _fail(self, kind: str, message: str, *, joint: Optional[str] = None,
              value: Optional[float] = None) -> None:
        if self.fault is None:
            self.fault = GuardFault(kind=kind, message=message, joint=joint, value=value)

    def fail(self, kind: str, message: str, *, joint: Optional[str] = None,
             value: Optional[float] = None) -> None:
        """Record an externally detected safety fault (e.g. bad feedback)."""
        self._fail(kind, message, joint=joint, value=value)

    def _sustained(self, table: Dict[str, float], name: str, over: bool,
                   now: float, hold_s: float) -> bool:
        if not over:
            table.pop(name, None)
            return False
        table.setdefault(name, now)
        return now - table[name] >= hold_s

    # -- observations -------------------------------------------------------

    def observe_state(
        self,
        q: Mapping[str, float],
        dq: Mapping[str, float],
        tau_est: Mapping[str, float],
        now: float,
    ) -> None:
        """Feed measured positions/velocities/torque estimates.

        ``q`` is accepted for API completeness but not threshold-checked here;
        the action feedback is used for tracking error because it knows the
        desired path.
        """
        now = float(now)
        if self.fault is not None:
            return
        self.last_lowstate_at = now
        for name in self.joints:
            if name in tau_est:
                value = abs(float(tau_est[name]))
                self.peak_abs_tau_nm[name] = max(self.peak_abs_tau_nm[name], value)
                limit = self.torque_limits.get(name)
                if limit is not None and self._sustained(
                    self._torque_since, name, value > limit, now,
                    self.tracking_error_hold_s,
                ):
                    self._fail(
                        "torque",
                        f"{name} torque estimate {value:.2f} N*m exceeds "
                        f"{limit:.2f} N*m for {self.tracking_error_hold_s:.2f} s",
                        joint=name, value=value,
                    )
                    return

            if name in dq:
                speed = abs(float(dq[name]))
                self.peak_abs_speed_rad_s = max(self.peak_abs_speed_rad_s, speed)
                if self._sustained(
                    self._speed_since, name, speed > self.max_measured_speed_rad_s,
                    now, self.tracking_error_hold_s,
                ):
                    self._fail(
                        "speed",
                        f"{name} measured speed {speed:.3f} rad/s exceeds "
                        f"{self.max_measured_speed_rad_s:.3f} rad/s for "
                        f"{self.tracking_error_hold_s:.2f} s",
                        joint=name, value=speed,
                    )
                    return

    def observe_lowstate(
        self,
        mode_machine: int,
        q: Mapping[str, float],
        dq: Mapping[str, float],
        tau_est: Mapping[str, float],
        now: float,
    ) -> None:
        """Feed a full LowState sample, including the robot mode check."""
        now = float(now)
        if self.fault is not None:
            return
        mode = int(mode_machine)
        if self.expected_mode is None:
            self.expected_mode = mode
        elif mode != self.expected_mode:
            self._fail("mode", f"mode_machine changed {self.expected_mode} -> {mode}")
            return
        self.observe_state(q, dq, tau_est, now)

    def observe_feedback(self, errors: Mapping[str, float], now: float) -> None:
        now = float(now)
        if self.fault is not None:
            return
        self.last_feedback_at = now
        worst = 0.0
        worst_joint: Optional[str] = None
        for name in self.joints:
            if name not in errors:
                continue
            value = abs(float(errors[name]))
            if value > worst:
                worst, worst_joint = value, name
        if worst > self.peak_tracking_error_rad:
            self.peak_tracking_error_rad = worst
            self.peak_tracking_error_joint = worst_joint
        if worst > self.max_tracking_error_rad:
            if self._tracking_since is None:
                self._tracking_since = now
            if now - self._tracking_since >= self.tracking_error_hold_s:
                self._fail(
                    "tracking",
                    f"tracking error {worst:.3f} rad at {worst_joint} exceeds "
                    f"{self.max_tracking_error_rad:.3f} rad for "
                    f"{self.tracking_error_hold_s:.2f} s",
                    joint=worst_joint, value=worst,
                )
        else:
            self._tracking_since = None

    def poll(self, now: float) -> Optional[GuardFault]:
        """Check time-based limits without new data.  Call every control tick."""
        now = float(now)
        if self.fault is not None:
            return self.fault
        if now - self.started_at <= self.startup_grace_s:
            return None
        if self.last_lowstate_at is None:
            self._fail("lowstate", "no /lowstate observation after startup grace")
        elif now - self.last_lowstate_at > self.lowstate_timeout_s:
            self._fail(
                "lowstate",
                f"no /lowstate for {now - self.last_lowstate_at:.2f} s",
            )
        if self.fault is not None:
            return self.fault
        if self.last_feedback_at is None:
            self._fail("feedback", "no action feedback after startup grace")
        elif now - self.last_feedback_at > self.feedback_timeout_s:
            self._fail(
                "feedback",
                f"no action feedback for {now - self.last_feedback_at:.2f} s",
            )
        return self.fault

    def summary(self) -> str:
        return (
            f"peaks: tracking {self.peak_tracking_error_rad:.3f} rad"
            f" ({self.peak_tracking_error_joint or 'n/a'}), "
            f"speed {self.peak_abs_speed_rad_s:.3f} rad/s, "
            f"max|tau| {max(self.peak_abs_tau_nm.values(), default=0.0):.2f} N*m"
        )
