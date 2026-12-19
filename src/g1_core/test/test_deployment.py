"""Robot-side service metadata and deployment-drift checks."""

from __future__ import annotations

from pathlib import Path

import pytest

from g1_core.deployment import (
    LIVE_SCENE_PROTOCOL_VERSION,
    LIVE_SCENE_SERVICE_NAME,
    LIVE_SCENE_SERVICE_VERSION,
    DeploymentError,
    check_service_metadata,
    local_service_code,
)

WORKSPACE = Path(__file__).resolve().parents[3]


def _payload(**overrides):
    payload = {
        "ok": True,
        "service": LIVE_SCENE_SERVICE_NAME,
        "protocol_version": LIVE_SCENE_PROTOCOL_VERSION,
        "service_version": LIVE_SCENE_SERVICE_VERSION,
        "code": local_service_code(WORKSPACE),
    }
    payload.update(overrides)
    return payload


def test_local_code_hashes_the_two_deployed_source_files():
    code = local_service_code(WORKSPACE)
    assert set(code) == {"live_scene_server.py", "measure_scene.py"}
    assert all(isinstance(value, str) and len(value) == 64
               for value in code.values())


def test_matching_versioned_service_and_legacy_service_are_accepted():
    matching = check_service_metadata(
        _payload(), local_code=local_service_code(WORKSPACE)
    )
    assert matching["legacy"] is False
    assert matching["protocol_version"] == LIVE_SCENE_PROTOCOL_VERSION
    assert matching["warnings"] == []

    legacy = check_service_metadata(
        {"ok": True, "service": LIVE_SCENE_SERVICE_NAME}
    )
    assert legacy["legacy"] is True
    assert legacy["warnings"]
    with pytest.raises(DeploymentError, match="no protocol_version"):
        check_service_metadata(
            {"ok": True, "service": LIVE_SCENE_SERVICE_NAME},
            require_version=True,
        )


def test_protocol_name_and_deployed_code_mismatches_are_rejected():
    with pytest.raises(DeploymentError, match="not supported"):
        check_service_metadata(_payload(protocol_version=99))
    with pytest.raises(DeploymentError, match="service name"):
        check_service_metadata(_payload(service="other-service"))
    with pytest.raises(DeploymentError, match="invalid"):
        check_service_metadata(_payload(protocol_version="not-a-number"))
    with pytest.raises(DeploymentError, match="code differs"):
        check_service_metadata(
            _payload(code={"live_scene_server.py": "0" * 64,
                           "measure_scene.py": "0" * 64}),
            local_code=local_service_code(WORKSPACE),
        )
    with pytest.raises(DeploymentError, match="did not report its code hashes"):
        check_service_metadata(
            _payload(code=None), local_code=local_service_code(WORKSPACE)
        )
