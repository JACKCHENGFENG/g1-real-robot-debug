"""Read-only live world sampling for the agent.

This provider takes one short, read-only snapshot of the robot state:

* ``/lowstate`` for the 29 body joints;
* ``/dex3/left/state`` and ``/dex3/right/state`` for both hands;
* the existing robot-side live scene HTTP service for the table/bottle scene.

It never publishes a command, calls a service on the robot or starts an arm
stack.  The default agent configuration still uses the fixture provider; live
sampling must be selected explicitly with ``world.source: live``.

The sampler and scene fetcher are injectable so the pure composition and
freshness logic can be tested without ROS or a camera.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional, Sequence
from urllib.error import URLError
from urllib.parse import urlencode, urlparse, urlunparse
from urllib.request import ProxyHandler, Request, build_opener

from g1_core.deployment import (
    DeploymentError,
    check_service_metadata,
    local_service_code,
)
from g1_core.robot_model import FINGER_NAMES
from g1_core.world import Observation, WorldSnapshot

from .joints import BODY_JOINT_NAMES
from .state import WorldStore, _parse_timestamp, _utc

LOWSTATE_TOPIC = "/lowstate"
LEFT_HAND_TOPIC = "/dex3/left/state"
RIGHT_HAND_TOPIC = "/dex3/right/state"


@dataclass
class RobotSample:
    """One read-only sample of body and hand states."""

    body_q: Optional[list[float]] = None
    body_at: Optional[datetime] = None
    left_hand_q: Optional[list[float]] = None
    left_hand_at: Optional[datetime] = None
    right_hand_q: Optional[list[float]] = None
    right_hand_at: Optional[datetime] = None
    error: Optional[str] = None


@dataclass
class SceneSample:
    """One response from the robot-side live scene service."""

    payload: Optional[Mapping[str, Any]] = None
    measured_at: Optional[datetime] = None
    error: Optional[str] = None


def _parse_scene_timestamp(raw: Any) -> datetime:
    if not isinstance(raw, str) or not raw.strip():
        raise ValueError("scene response has no measured_at")
    return _parse_timestamp(raw)


def fetch_scene_http(
    scene_url: str,
    waist: Sequence[float],
    *,
    frames: int,
    timeout_s: float,
    workspace_root: str,
) -> SceneSample:
    """Read one live scene measurement over HTTP.

    The URL may be the full ``/scene`` endpoint or the service root.  The
    request is a GET only; the only side effect is the camera measurement the
    existing server already exposes.
    """
    try:
        parsed = urlparse(scene_url)
    except ValueError as exc:
        return SceneSample(error=f"invalid scene URL: {exc}")
    if parsed.scheme not in ("http", "https") or not parsed.netloc:
        return SceneSample(error=f"invalid scene URL: {scene_url!r}")
    path = parsed.path or "/scene"
    if not path.endswith("/scene"):
        path = path.rstrip("/") + "/scene"
    query = urlencode({
        "waist": ",".join(f"{float(v):.6f}" for v in waist),
        "frames": str(int(frames)),
    })
    request_url = urlunparse(
        (parsed.scheme, parsed.netloc, path, "", query, "")
    )
    opener = build_opener(ProxyHandler({}))
    try:
        request = Request(
            request_url,
            headers={"Accept": "application/json"},
            method="GET",
        )
        with opener.open(request, timeout=timeout_s) as response:
            payload = json.loads(response.read().decode("utf-8"))
    except (OSError, URLError, TimeoutError, ValueError) as exc:
        return SceneSample(error=f"{type(exc).__name__}: {exc}")
    if not isinstance(payload, Mapping) or not payload.get("ok"):
        error = payload.get("error") if isinstance(payload, Mapping) else None
        return SceneSample(error=f"live scene service returned not-ok: {error}")

    try:
        metadata = check_service_metadata(
            payload,
            local_code=local_service_code(workspace_root),
        )
    except DeploymentError as exc:
        return SceneSample(error=str(exc))
    warnings = "; ".join(metadata.get("warnings") or []) or None
    try:
        measured_at = _parse_scene_timestamp(payload.get("measured_at"))
    except ValueError as exc:
        return SceneSample(payload=payload, error=str(exc))
    return SceneSample(
        payload=dict(payload),
        measured_at=measured_at,
        error=warnings,
    )


def sample_ros_once(*, timeout_s: float = 2.0) -> RobotSample:
    """Subscribe once to body/hand state topics and return what arrived.

    This intentionally does not publish, call services or create a long-lived
    node.  Missing data is reported in ``RobotSample.error``.
    """
    sample = RobotSample()
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
        from unitree_hg.msg import HandState, LowState
    except Exception as exc:  # noqa: BLE001 - optional runtime dependency
        sample.error = f"ROS runtime is unavailable: {type(exc).__name__}: {exc}"
        return sample

    owns_init = not rclpy.ok()
    node = None
    try:
        if owns_init:
            rclpy.init()
        node = Node(f"g1_agent_live_world_{time.monotonic_ns()}")
        received = {"body": False, "left": False, "right": False}
        lowstate_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        def on_lowstate(msg) -> None:
            if received["body"]:
                return
            received["body"] = True
            sample.body_q = [
                float(motor.q) for motor in msg.motor_state[:len(BODY_JOINT_NAMES)]
            ]
            sample.body_at = datetime.now(timezone.utc)

        def make_hand_callback(side: str):
            def callback(msg) -> None:
                if received[side]:
                    return
                received[side] = True
                values = [float(motor.q) for motor in msg.motor_state]
                setattr(sample, f"{side}_hand_q", values)
                setattr(sample, f"{side}_hand_at", datetime.now(timezone.utc))

            return callback

        node.create_subscription(
            LowState, LOWSTATE_TOPIC, on_lowstate, lowstate_qos
        )
        node.create_subscription(
            HandState, LEFT_HAND_TOPIC, make_hand_callback("left"), 10
        )
        node.create_subscription(
            HandState, RIGHT_HAND_TOPIC, make_hand_callback("right"), 10
        )
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline and not all(received.values()):
            rclpy.spin_once(node, timeout_sec=0.1)
    except Exception as exc:  # noqa: BLE001 - report ROS setup/sampling failure
        sample.error = f"ROS live sample failed: {type(exc).__name__}: {exc}"
    finally:
        if node is not None:
            node.destroy_node()
        if owns_init:
            rclpy.try_shutdown()

    missing = [
        name for name, present in (
            ("/lowstate", sample.body_q is not None),
            ("left hand", sample.left_hand_q is not None),
            ("right hand", sample.right_hand_q is not None),
        )
        if not present
    ]
    if missing:
        detail = f"missing {'; '.join(missing)} within {timeout_s:.1f}s"
        sample.error = (
            f"{sample.error}; {detail}" if sample.error else detail
        )
    return sample


class LiveWorldProvider:
    """Compose a read-only live snapshot with explicit freshness metadata."""

    def __init__(
        self,
        workspace: str,
        fixtures_dir: str,
        *,
        scene_url: Optional[str] = None,
        stale_after_s: float = 300.0,
        clock: Optional[Callable[[], datetime]] = None,
        sampler: Optional[Callable[[], RobotSample]] = None,
        scene_fetcher: Optional[Callable[[Sequence[float]], SceneSample]] = None,
        ros_timeout_s: float = 2.0,
        scene_frames: int = 2,
        scene_timeout_s: float = 5.0,
    ) -> None:
        self.workspace = str(workspace)
        self.fixtures_dir = fixtures_dir
        self.scene_url = str(scene_url).strip() if scene_url else None
        self.stale_after_s = float(stale_after_s)
        self._clock = clock or (lambda: datetime.now(timezone.utc))
        self._fixture = WorldStore(
            workspace,
            fixtures_dir,
            stale_after_s=stale_after_s,
            clock=self._clock,
        )
        self._sampler = sampler or (
            lambda: sample_ros_once(timeout_s=ros_timeout_s)
        )
        self._scene_fetcher = scene_fetcher or (
            lambda waist: fetch_scene_http(
                self.scene_url or "",
                waist,
                frames=scene_frames,
                timeout_s=scene_timeout_s,
                workspace_root=self.workspace,
            )
        )

    def snapshot(self, *, now: datetime | None = None) -> WorldSnapshot:
        try:
            sample = self._sampler()
        except Exception as exc:  # noqa: BLE001 - an observation must survive
            sample = RobotSample(
                error=f"live sampler failed: {type(exc).__name__}: {exc}"
            )

        scene: Optional[SceneSample] = None
        if self.scene_url:
            if sample.body_q is None or len(sample.body_q) != len(BODY_JOINT_NAMES):
                scene = SceneSample(
                    error=(
                        "live scene request skipped: /lowstate waist is unavailable"
                    )
                )
            else:
                try:
                    scene = self._scene_fetcher(sample.body_q[12:15])
                except Exception as exc:  # noqa: BLE001
                    scene = SceneSample(
                        error=(
                            "live scene fetch failed: "
                            f"{type(exc).__name__}: {exc}"
                        )
                    )

        moment = _utc(now or self._clock())
        observations = {
            "pose": self._pose_observation(sample, moment),
            "hands": self._hands_observation(sample, moment),
        }
        if self.scene_url:
            observations["scene"] = self._scene_observation(scene, moment)
        else:
            observations["scene"] = self._fixture.snapshot(
                now=moment
            ).observations["scene"]
        return WorldSnapshot(
            captured_at=moment.isoformat(),
            mode="live_read_only",
            observations=observations,
        )

    def _pose_observation(
        self, sample: RobotSample, now: datetime
    ) -> Observation:
        source = f"{LOWSTATE_TOPIC} (one-shot read-only)"
        if sample.body_q is None:
            return self._missing("pose", source, sample.error or "no /lowstate sample")
        if len(sample.body_q) != len(BODY_JOINT_NAMES):
            return self._missing(
                "pose",
                source,
                f"/lowstate has {len(sample.body_q)} body joints, "
                f"expected {len(BODY_JOINT_NAMES)}",
            )
        at = _utc(sample.body_at or now)
        age = (now - at).total_seconds()
        return Observation(
            name="pose",
            data={"q": [float(value) for value in sample.body_q]},
            source=source,
            timestamp=at.isoformat(),
            age_s=round(age, 3),
            live=True,
            stale=age < 0 or age > self.stale_after_s,
            timestamp_source=(
                "ros_receive_time" if sample.body_at is not None else "capture_time"
            ),
        )

    def _hands_observation(
        self, sample: RobotSample, now: datetime
    ) -> Observation:
        source = (
            f"{LEFT_HAND_TOPIC}, {RIGHT_HAND_TOPIC} "
            "(one-shot read-only)"
        )
        if sample.left_hand_q is None or sample.right_hand_q is None:
            missing = [
                side for side, value in (
                    ("left", sample.left_hand_q),
                    ("right", sample.right_hand_q),
                )
                if value is None
            ]
            return self._missing(
                "hands",
                source,
                sample.error or f"missing hand state: {', '.join(missing)}",
            )
        if (
            len(sample.left_hand_q) != len(FINGER_NAMES)
            or len(sample.right_hand_q) != len(FINGER_NAMES)
        ):
            return self._missing(
                "hands",
                source,
                "hand state must contain "
                f"{len(FINGER_NAMES)} joints per side",
            )
        left_at = _utc(sample.left_hand_at or now)
        right_at = _utc(sample.right_hand_at or now)
        at = max(left_at, right_at)
        age = (now - at).total_seconds()
        timestamp_source = (
            "ros_receive_time"
            if sample.left_hand_at is not None and sample.right_hand_at is not None
            else "capture_time"
        )
        return Observation(
            name="hands",
            data={
                "source": source,
                "fingers": list(FINGER_NAMES),
                "left": [float(value) for value in sample.left_hand_q],
                "right": [float(value) for value in sample.right_hand_q],
                "saved_at": at.isoformat(),
            },
            source=source,
            timestamp=at.isoformat(),
            age_s=round(age, 3),
            live=True,
            stale=age < 0 or age > self.stale_after_s,
            timestamp_source=timestamp_source,
        )

    def _scene_observation(
        self, scene: Optional[SceneSample], now: datetime
    ) -> Observation:
        source = self.scene_url or "live scene service"
        if scene is None or scene.payload is None:
            return self._missing(
                "scene", source, (scene.error if scene else None) or "no scene sample"
            )
        at = _utc(scene.measured_at or now)
        age = (now - at).total_seconds()
        error = scene.error
        if scene.measured_at is None:
            error = (
                f"{error}; scene response has no measured_at"
                if error else "scene response has no measured_at"
            )
        stale = error is not None or age < 0 or age > self.stale_after_s
        return Observation(
            name="scene",
            data=dict(scene.payload),
            source=source,
            timestamp=at.isoformat(),
            age_s=round(age, 3),
            live=True,
            stale=stale,
            timestamp_source=(
                "measured_at" if scene.measured_at is not None else "capture_time"
            ),
            error=error,
        )

    @staticmethod
    def _missing(name: str, source: str, error: str) -> Observation:
        return Observation(
            name=name,
            data=None,
            source=source,
            timestamp=None,
            age_s=None,
            live=False,
            stale=True,
            error=error,
        )
