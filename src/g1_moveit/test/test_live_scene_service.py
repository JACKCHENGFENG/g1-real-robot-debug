"""The robot service metadata is served and checked on the control side."""

from __future__ import annotations

import json
import os
import sys
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from urllib.request import ProxyHandler, build_opener

import pytest

from g1_core import deployment
from g1_moveit import runtime_guard as rg

WORKSPACE = Path(__file__).resolve().parents[3]
TOOLS = WORKSPACE / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import live_scene_server as service  # noqa: E402


def test_server_constants_match_the_shared_protocol():
    assert service.SERVICE_NAME == deployment.LIVE_SCENE_SERVICE_NAME
    assert service.PROTOCOL_VERSION == deployment.LIVE_SCENE_PROTOCOL_VERSION
    assert service.SERVICE_VERSION == deployment.LIVE_SCENE_SERVICE_VERSION
    metadata = service.service_metadata()
    check = deployment.check_service_metadata(
        {"ok": True, **metadata},
        local_code=deployment.local_service_code(WORKSPACE),
    )
    assert check["legacy"] is False


def test_live_scene_service_forces_single_thread_blas_environment():
    for key in (
        "OPENBLAS_NUM_THREADS",
        "OMP_NUM_THREADS",
        "MKL_NUM_THREADS",
        "NUMEXPR_NUM_THREADS",
        "VECLIB_MAXIMUM_THREADS",
    ):
        assert os.environ.get(key) == "1"


def test_health_and_scene_endpoints_publish_metadata_and_version_check():
    records = []

    class FakeCamera:
        def snapshot(self, waist, frames, hint=None):
            records.append((list(waist), frames, hint))
            return {"ok": True, "table": {}, "bottle": {}}

    httpd = ThreadingHTTPServer(("127.0.0.1", 0), service.make_handler(FakeCamera()))
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    try:
        base = f"http://127.0.0.1:{httpd.server_address[1]}"
        opener = build_opener(ProxyHandler({}))
        with opener.open(base + "/health", timeout=2.0) as response:
            health = json.loads(response.read().decode("utf-8"))
        assert health["ok"] is True
        assert health["protocol_version"] == deployment.LIVE_SCENE_PROTOCOL_VERSION
        deployment.check_service_metadata(
            health, local_code=deployment.local_service_code(WORKSPACE)
        )
        scene = rg.fetch_live_scene(
            base + "/scene", [0.0, 0.0, 0.0], timeout_s=2.0
        )
        assert scene["protocol_version"] == deployment.LIVE_SCENE_PROTOCOL_VERSION
        assert scene["table"] == {}
        assert records == [([0.0, 0.0, 0.0], 2, None)]
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=2.0)


class _Response:
    def __init__(self, payload):
        self._body = json.dumps(payload).encode("utf-8")

    def read(self):
        return self._body

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


class _Opener:
    def __init__(self, payload):
        self._payload = payload

    def open(self, *args, **kwargs):
        return _Response(self._payload)


def _serve(monkeypatch, payload):
    monkeypatch.setattr(rg, "build_opener", lambda *a, **k: _Opener(payload))


def test_fetch_live_scene_accepts_legacy_but_rejects_protocol_mismatch(monkeypatch):
    legacy = {"ok": True, "service": "g1-live-scene", "table": {}, "bottle": {}}
    _serve(monkeypatch, legacy)
    assert rg.fetch_live_scene("http://example/scene", [0, 0, 0])["ok"] is True

    versioned = {
        "ok": True,
        **service.service_metadata(),
        "table": {},
        "bottle": {},
    }
    _serve(monkeypatch, versioned)
    assert rg.fetch_live_scene("http://example/scene", [0, 0, 0])["ok"] is True

    bad = {"ok": True, "service": "g1-live-scene", "protocol_version": 99}
    _serve(monkeypatch, bad)
    with pytest.raises(rg.GuardRejected, match="protocol 99"):
        rg.fetch_live_scene("http://example/scene", [0, 0, 0])
