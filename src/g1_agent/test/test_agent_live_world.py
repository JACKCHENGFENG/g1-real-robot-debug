"""The live provider stays read-only and reports freshness honestly."""

from __future__ import annotations

import json
import threading
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from g1_agent.app import build_world_store
from g1_agent.config import AgentConfig
from g1_agent.world.live import (
    LiveWorldProvider,
    RobotSample,
    SceneSample,
    fetch_scene_http,
)
from g1_core.deployment import local_service_code

NOW = datetime(2026, 12, 18, 0, 0, tzinfo=timezone.utc)
WORKSPACE = Path(__file__).resolve().parents[3]


def _body_q() -> list[float]:
    values = [0.0] * 29
    values[12:15] = [0.1, -0.2, 0.3]
    return values


def _sample() -> RobotSample:
    return RobotSample(
        body_q=_body_q(),
        body_at=NOW - timedelta(seconds=1),
        left_hand_q=[0.0] * 7,
        left_hand_at=NOW - timedelta(seconds=2),
        right_hand_q=[0.0] * 7,
        right_hand_at=NOW - timedelta(seconds=1),
    )


def test_live_snapshot_keeps_provenance_and_uses_the_measured_waist(tmp_path):
    seen_waist = []

    def fetch_scene(waist):
        seen_waist.append(list(waist))
        return SceneSample(
            payload={"ok": True, "table": {"z_at_origin": -0.03}},
            measured_at=NOW - timedelta(seconds=1),
        )

    provider = LiveWorldProvider(
        tmp_path,
        tmp_path / "fixtures",
        scene_url="http://192.168.123.164:8765/scene",
        stale_after_s=300,
        clock=lambda: NOW,
        sampler=_sample,
        scene_fetcher=fetch_scene,
    )
    snapshot = provider.snapshot()

    assert snapshot.mode == "live_read_only"
    assert snapshot.live is True
    assert snapshot.stale_observations == []
    assert seen_waist == [[0.1, -0.2, 0.3]]
    pose = snapshot.observations["pose"]
    assert pose.live is True
    assert pose.stale is False
    assert pose.timestamp_source == "ros_receive_time"
    assert pose.age_s == 1.0
    assert pose.data["q"] == _body_q()
    hands = snapshot.observations["hands"]
    assert hands.live is True
    assert hands.timestamp_source == "ros_receive_time"
    assert hands.age_s == 1.0
    assert hands.data["left"] == [0.0] * 7
    assert hands.data["right"] == [0.0] * 7
    scene = snapshot.observations["scene"]
    assert scene.live is True
    assert scene.timestamp_source == "measured_at"
    assert scene.age_s == 1.0
    assert scene.data["table"]["z_at_origin"] == -0.03


def test_missing_lowstate_is_reported_and_scene_is_skipped(tmp_path):
    provider = LiveWorldProvider(
        tmp_path,
        tmp_path / "fixtures",
        scene_url="http://192.168.123.164:8765/scene",
        clock=lambda: NOW,
        sampler=lambda: RobotSample(error="missing /lowstate"),
        scene_fetcher=lambda waist: SceneSample(
            payload={"ok": True}, measured_at=NOW
        ),
    )
    snapshot = provider.snapshot()
    assert snapshot.mode == "live_read_only"
    assert snapshot.live is False
    pose = snapshot.observations["pose"]
    assert pose.live is False
    assert pose.data is None
    assert "missing /lowstate" in (pose.error or "")
    scene = snapshot.observations["scene"]
    assert scene.live is False
    assert "waist is unavailable" in (scene.error or "")
    assert snapshot.stale_observations == ["hands", "pose", "scene"]


def test_scene_fetch_failure_does_not_hide_live_body_state(tmp_path):
    provider = LiveWorldProvider(
        tmp_path,
        tmp_path / "fixtures",
        scene_url="http://192.168.123.164:8765/scene",
        clock=lambda: NOW,
        sampler=_sample,
        scene_fetcher=lambda waist: (_ for _ in ()).throw(
            RuntimeError("camera offline")
        ),
    )
    snapshot = provider.snapshot()
    assert snapshot.observations["pose"].live is True
    assert snapshot.observations["hands"].live is True
    scene = snapshot.observations["scene"]
    assert scene.live is False
    assert "camera offline" in (scene.error or "")
    assert snapshot.live is False


def test_stale_scene_is_kept_but_flagged(tmp_path):
    provider = LiveWorldProvider(
        tmp_path,
        tmp_path / "fixtures",
        scene_url="http://192.168.123.164:8765/scene",
        stale_after_s=300,
        clock=lambda: NOW,
        sampler=_sample,
        scene_fetcher=lambda waist: SceneSample(
            payload={"ok": True},
            measured_at=NOW - timedelta(seconds=600),
        ),
    )
    snapshot = provider.snapshot()
    scene = snapshot.observations["scene"]
    assert scene.live is True
    assert scene.stale is True
    assert scene.age_s == 600.0
    assert snapshot.stale_observations == ["scene"]


def test_no_scene_url_falls_back_to_the_fixture_scene(tmp_path):
    fixtures = tmp_path / "fixtures"
    fixtures.mkdir()
    (fixtures / "bottle_scene.json").write_text(
        json.dumps({"measured_at": (NOW - timedelta(seconds=10)).isoformat()}),
        encoding="utf-8",
    )
    provider = LiveWorldProvider(
        tmp_path,
        fixtures,
        clock=lambda: NOW,
        sampler=_sample,
    )
    snapshot = provider.snapshot()
    scene = snapshot.observations["scene"]
    assert scene.live is False
    assert scene.stale is False
    assert snapshot.live is False


def test_http_scene_fetch_checks_protocol_and_sends_the_waist(tmp_path):
    captured = {}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802 - test server API
            parsed = urlparse(self.path)
            captured["path"] = parsed.path
            captured["query"] = parse_qs(parsed.query)
            body = json.dumps(
                {
                    "ok": True,
                    "service": "g1-live-scene",
                    "protocol_version": 2,
                    "service_version": "2",
                    "code": local_service_code(WORKSPACE),
                    "measured_at": NOW.isoformat(),
                    "table": {},
                }
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format, *args):  # noqa: A002
            return

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        port = server.server_address[1]
        sample = fetch_scene_http(
            f"http://127.0.0.1:{port}/scene",
            [0.1, -0.2, 0.3],
            frames=2,
            timeout_s=2.0,
            workspace_root=str(WORKSPACE),
        )
    finally:
        server.shutdown()
        thread.join(timeout=2)
    assert sample.error is None
    assert sample.measured_at == NOW
    assert sample.payload["protocol_version"] == 2
    assert captured["path"] == "/scene"
    assert captured["query"]["frames"] == ["2"]
    assert captured["query"]["waist"] == ["0.100000,-0.200000,0.300000"]


def test_live_source_is_explicitly_selected_and_defaults_to_fixture(tmp_path):
    default = AgentConfig.load(workspace=WORKSPACE)
    assert default.world_source == "fixture"

    config_path = tmp_path / "agent.yaml"
    config_path.write_text(
        json.dumps(
            {
                "world": {
                    "source": "live",
                    "live": {
                        "scene_url": "http://192.168.123.164:8765/scene",
                        "ros_timeout_s": 1.5,
                        "scene_frames": 3,
                        "scene_timeout_s": 4.0,
                    },
                }
            }
        ),
        encoding="utf-8",
    )
    config = AgentConfig.load(config_path, workspace=tmp_path)
    assert config.world_source == "live"
    assert config.live_scene_url.endswith("/scene")
    assert config.live_ros_timeout_s == 1.5
    assert config.live_scene_frames == 3
    assert config.live_scene_timeout_s == 4.0
    assert isinstance(build_world_store(config), LiveWorldProvider)
