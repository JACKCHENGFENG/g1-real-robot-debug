"""Identity/version handshake for the robot-side read-only camera service.

The live scene server is copied to the robot separately from the control
workspace.  A stale copy changes how the table/bottle measurement is produced
while the control PC still assumes the current pipeline.  The server now
publishes its protocol version and the hashes of its two source files; this
module verifies them on the control side.

Legacy servers that expose only ``{"ok": true, "service": "g1-live-scene"}``
remain accepted with a warning, so the handshake can be deployed in two steps
without blocking the currently running robot service.
"""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
from typing import Any, Optional

from .artifacts import file_sha256

LIVE_SCENE_SERVICE_NAME = "g1-live-scene"
LIVE_SCENE_PROTOCOL_VERSION = 2
LIVE_SCENE_SERVICE_VERSION = "2"
LIVE_SCENE_SERVICE_FILES = ("live_scene_server.py", "measure_scene.py")


class DeploymentError(ValueError):
    """The deployed robot-side service is not the one this workspace expects."""


def local_service_code(workspace_root: str | Path) -> dict[str, Optional[str]]:
    """Hash the control-side copies of the robot service source files."""
    tools = Path(workspace_root) / "tools"
    result: dict[str, Optional[str]] = {}
    for name in LIVE_SCENE_SERVICE_FILES:
        path = tools / name
        result[name] = file_sha256(path) if path.is_file() else None
    return result


def check_service_metadata(
    payload: Mapping[str, Any],
    *,
    local_code: Optional[Mapping[str, Optional[str]]] = None,
    require_version: bool = False,
) -> dict[str, Any]:
    """Validate a ``/health`` or ``/scene`` response.

    Returns ``{"legacy": bool, "protocol_version": ..., "warnings": [...]}``.
    A protocol mismatch always raises.  A response without protocol metadata
    is treated as legacy and accepted with a warning unless
    ``require_version`` is set.  When ``local_code`` is supplied, the deployed
    file hashes must match the control workspace.
    """
    if not isinstance(payload, Mapping):
        raise DeploymentError("robot-side service response is not a JSON object")
    service = payload.get("service")
    if service is not None and service != LIVE_SCENE_SERVICE_NAME:
        raise DeploymentError(
            f"robot-side service name is {service!r}, expected "
            f"{LIVE_SCENE_SERVICE_NAME!r}"
        )
    if "protocol_version" not in payload:
        warning = (
            "robot-side live scene service has no protocol_version "
            f"(expected {LIVE_SCENE_PROTOCOL_VERSION}); redeploy "
            "tools/live_scene_server.py and tools/measure_scene.py"
        )
        if require_version:
            raise DeploymentError(warning)
        return {
            "legacy": True,
            "protocol_version": None,
            "service_version": None,
            "warnings": [warning],
        }
    try:
        protocol = int(payload["protocol_version"])
    except (TypeError, ValueError) as exc:
        raise DeploymentError(
            f"invalid robot-side protocol_version {payload.get('protocol_version')!r}"
        ) from exc
    if protocol != LIVE_SCENE_PROTOCOL_VERSION:
        raise DeploymentError(
            f"robot-side live scene protocol {protocol} is not supported; "
            f"expected {LIVE_SCENE_PROTOCOL_VERSION}"
        )
    if local_code is not None:
        remote_code = payload.get("code")
        if not isinstance(remote_code, Mapping):
            raise DeploymentError(
                "versioned robot-side service did not report its code hashes"
            )
        mismatches = []
        for name, local_hash in local_code.items():
            remote_hash = remote_code.get(name)
            if remote_hash is None:
                mismatches.append(f"{name}: missing remote hash")
            elif remote_hash != local_hash:
                mismatches.append(
                    f"{name}: deployed {str(remote_hash)[:12]} != "
                    f"workspace {str(local_hash)[:12]}"
                )
        if mismatches:
            raise DeploymentError(
                "robot-side live scene service code differs from the "
                "workspace: " + "; ".join(mismatches)
            )
    return {
        "legacy": False,
        "protocol_version": protocol,
        "service_version": payload.get("service_version"),
        "warnings": [],
    }
