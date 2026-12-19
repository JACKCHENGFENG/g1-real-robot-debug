#!/usr/bin/env python3
"""Build and verify the robot-side live scene service deployment bundle.

The service is two standalone files (``live_scene_server.py`` and
``measure_scene.py``) that must be deployed together.  A tar bundle with a
manifest makes that unit explicit and lets the control side verify the exact
bytes before and after deployment.  This tool never connects to the robot.

    python3 tools/robot_service_bundle.py build \
        --out log/robot_service_bundle.tar.gz
    python3 tools/robot_service_bundle.py verify \
        --bundle log/robot_service_bundle.tar.gz
"""

from __future__ import annotations

import argparse
import gzip
import hashlib
import io
import json
import sys
import tarfile
from pathlib import Path
from typing import Any

WS = Path(__file__).resolve().parent.parent
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))

from g1_core.deployment import (  # noqa: E402
    LIVE_SCENE_PROTOCOL_VERSION,
    LIVE_SCENE_SERVICE_FILES,
    LIVE_SCENE_SERVICE_NAME,
    LIVE_SCENE_SERVICE_VERSION,
    check_service_metadata,
    local_service_code,
)

MANIFEST_NAME = "manifest.json"
DEFAULT_OUT = WS / "log" / "robot_service_bundle.tar.gz"


class BundleError(ValueError):
    """The bundle is incomplete, malformed, or does not match the workspace."""


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _add_bytes(tar: tarfile.TarFile, name: str, data: bytes) -> None:
    info = tarfile.TarInfo(name=name)
    info.size = len(data)
    info.mode = 0o644
    info.mtime = 0
    info.uid = 0
    info.gid = 0
    tar.addfile(info, io.BytesIO(data))


def build_bundle(workspace_root: str | Path, out_path: str | Path) -> dict:
    """Write a deterministic tar.gz containing both files and a manifest."""
    root = Path(workspace_root).expanduser().resolve()
    tools = root / "tools"
    file_bytes: dict[str, bytes] = {}
    for name in LIVE_SCENE_SERVICE_FILES:
        path = tools / name
        if not path.is_file():
            raise BundleError(f"missing source file: {path}")
        file_bytes[name] = path.read_bytes()
    hashes = {name: _sha256_bytes(data) for name, data in file_bytes.items()}
    manifest = {
        "schema_version": 1,
        "kind": "robot_service_bundle",
        "service": LIVE_SCENE_SERVICE_NAME,
        "protocol_version": LIVE_SCENE_PROTOCOL_VERSION,
        "service_version": LIVE_SCENE_SERVICE_VERSION,
        "files": hashes,
    }
    manifest_bytes = (
        json.dumps(manifest, indent=1, sort_keys=True) + "\n"
    ).encode("utf-8")
    target = Path(out_path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    with open(target, "wb") as raw:
        with gzip.GzipFile(fileobj=raw, mode="wb", mtime=0) as compressed:
            with tarfile.open(fileobj=compressed, mode="w") as tar:
                _add_bytes(tar, MANIFEST_NAME, manifest_bytes)
                for name in LIVE_SCENE_SERVICE_FILES:
                    _add_bytes(tar, name, file_bytes[name])
    return {
        "bundle": str(target),
        "manifest": manifest,
        "sha256": hashlib.sha256(target.read_bytes()).hexdigest(),
    }


def verify_bundle(
    bundle_path: str | Path,
    *,
    workspace_root: str | Path | None = None,
) -> dict[str, Any]:
    """Check manifest metadata, member hashes and optional workspace match."""
    path = Path(bundle_path).expanduser()
    if not path.is_file():
        raise BundleError(f"bundle not found: {path}")
    try:
        with tarfile.open(path, "r:gz") as tar:
            members = {member.name: member for member in tar.getmembers()}
            required = {MANIFEST_NAME, *LIVE_SCENE_SERVICE_FILES}
            missing = sorted(required - set(members))
            if missing:
                raise BundleError(f"bundle is missing: {missing}")
            manifest_file = tar.extractfile(members[MANIFEST_NAME])
            if manifest_file is None:
                raise BundleError("manifest.json is not a regular file")
            manifest = json.loads(manifest_file.read().decode("utf-8"))
            if not isinstance(manifest, dict):
                raise BundleError("manifest must be a JSON object")
            check_service_metadata(
                {
                    "service": manifest.get("service"),
                    "protocol_version": manifest.get("protocol_version"),
                    "service_version": manifest.get("service_version"),
                },
                require_version=True,
            )
            if manifest.get("kind") != "robot_service_bundle":
                raise BundleError("manifest kind is not robot_service_bundle")
            hashes = manifest.get("files")
            if not isinstance(hashes, dict):
                raise BundleError("manifest has no files mapping")
            for name in LIVE_SCENE_SERVICE_FILES:
                member = tar.extractfile(members[name])
                if member is None:
                    raise BundleError(f"{name} is not a regular file")
                actual = _sha256_bytes(member.read())
                expected = hashes.get(name)
                if expected != actual:
                    raise BundleError(f"{name} hash does not match manifest")
    except (OSError, tarfile.TarError, json.JSONDecodeError) as exc:
        raise BundleError(f"cannot read bundle: {exc}") from exc

    if workspace_root is not None:
        local = local_service_code(workspace_root)
        mismatches = {
            name: (local.get(name), hashes.get(name))
            for name in LIVE_SCENE_SERVICE_FILES
            if local.get(name) != hashes.get(name)
        }
        if mismatches:
            raise BundleError(
                "bundle does not match the workspace source files: "
                + "; ".join(
                    f"{name}: workspace {ws} != bundle {bundle}"
                    for name, (ws, bundle) in mismatches.items()
                )
            )
    return {
        "bundle": str(path),
        "manifest": manifest,
        "verified": True,
        "workspace_checked": workspace_root is not None,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    sub = parser.add_subparsers(dest="command", required=True)
    build = sub.add_parser("build", help="build a deployment bundle")
    build.add_argument("--out", type=Path, default=DEFAULT_OUT)
    verify = sub.add_parser("verify", help="verify a deployment bundle")
    verify.add_argument("--bundle", type=Path, required=True)
    verify.add_argument(
        "--workspace-root", type=Path, default=None,
        help="also require the bundle bytes to match this checkout's tools/",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "build":
            result = build_bundle(WS, args.out)
            print(
                f"bundle: {result['bundle']}\n"
                f"sha256: {result['sha256']}\n"
                f"protocol: {result['manifest']['protocol_version']}"
            )
            return 0
        result = verify_bundle(args.bundle, workspace_root=args.workspace_root)
        print(
            f"bundle verified: {result['bundle']}\n"
            f"protocol: {result['manifest']['protocol_version']}\n"
            f"workspace_checked: {result['workspace_checked']}"
        )
        return 0
    except BundleError as exc:
        print(f"bundle error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
