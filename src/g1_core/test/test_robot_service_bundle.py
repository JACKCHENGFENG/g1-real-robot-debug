"""The robot service bundle is complete, verifiable and tamper-evident."""

from __future__ import annotations

import json
import io
import sys
import tarfile
from pathlib import Path

import pytest

from g1_core.deployment import LIVE_SCENE_SERVICE_FILES

WORKSPACE = Path(__file__).resolve().parents[3]
TOOLS = WORKSPACE / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import robot_service_bundle as rsb  # noqa: E402


def test_build_and_verify_bundle(tmp_path):
    target = tmp_path / "service.tar.gz"
    built = rsb.build_bundle(WORKSPACE, target)
    assert built["manifest"]["protocol_version"] == 2
    assert set(built["manifest"]["files"]) == set(LIVE_SCENE_SERVICE_FILES)
    verified = rsb.verify_bundle(target, workspace_root=WORKSPACE)
    assert verified["verified"] is True
    assert verified["workspace_checked"] is True
    with tarfile.open(target, "r:gz") as tar:
        names = set(tar.getnames())
        assert set(LIVE_SCENE_SERVICE_FILES) <= names
        manifest = json.loads(tar.extractfile("manifest.json").read())
        assert manifest["service"] == "g1-live-scene"


def _tamper_member(source: Path, target: Path, name: str, suffix: bytes) -> None:
    with tarfile.open(source, "r:gz") as src, tarfile.open(target, "w:gz") as dst:
        for member in src.getmembers():
            data = src.extractfile(member).read()
            if member.name == name:
                data += suffix
            info = tarfile.TarInfo(member.name)
            info.size = len(data)
            info.mode = member.mode
            dst.addfile(info, io.BytesIO(data))


def test_tampered_member_is_rejected(tmp_path):
    original = tmp_path / "service.tar.gz"
    rsb.build_bundle(WORKSPACE, original)
    tampered = tmp_path / "tampered.tar.gz"
    _tamper_member(original, tampered, "measure_scene.py", b"\n# tamper\n")
    with pytest.raises(rsb.BundleError, match="hash does not match"):
        rsb.verify_bundle(tampered)
    with pytest.raises(rsb.BundleError):
        rsb.verify_bundle(original, workspace_root=tmp_path / "missing")
