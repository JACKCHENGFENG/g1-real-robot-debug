"""Offline tests for the project-wide robot SSH entry point."""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

WS = Path(__file__).resolve().parent.parent.parent
SCRIPT = WS / "scripts" / "robot_ssh.sh"


def _fake_ssh(tmp_path: Path):
    bindir = tmp_path / "bin"
    bindir.mkdir()
    capture = tmp_path / "ssh_args.txt"
    fake = bindir / "ssh"
    fake.write_text(
        "#!/usr/bin/env bash\n"
        'printf \'%s\\n\' "$@" > "$FAKE_SSH_ARGS"\n'
        "exit 0\n"
    )
    fake.chmod(0o755)
    return bindir, capture


def _run(tmp_path, args, *, home=None, key=None, env_extra=None):
    bindir, capture = _fake_ssh(tmp_path)
    env = os.environ.copy()
    for name in (
        "G1_ROBOT_HOST",
        "G1_ROBOT_USER",
        "G1_ROBOT_PORT",
        "G1_ROBOT_SSH_KEY",
    ):
        env.pop(name, None)
    env["PATH"] = f"{bindir}:{env.get('PATH', '')}"
    env["FAKE_SSH_ARGS"] = str(capture)
    if home is not None:
        env["HOME"] = str(home)
    if key is not None:
        env["G1_ROBOT_SSH_KEY"] = str(key)
    if env_extra:
        env.update(env_extra)
    proc = subprocess.run(
        [str(SCRIPT), *args],
        cwd=WS,
        env=env,
        text=True,
        capture_output=True,
        timeout=20,
        check=False,
    )
    return proc, capture


def _capture(capture: Path) -> list[str]:
    return capture.read_text().splitlines()


def test_missing_key_fails_with_setup_hint(tmp_path):
    missing = tmp_path / "missing-key"
    proc, capture = _run(tmp_path, ["echo hi"], key=missing)
    assert proc.returncode == 2
    assert str(missing) in proc.stderr
    assert "docs/robot-ssh.md" in proc.stderr
    assert not capture.exists()


def test_requires_a_remote_command(tmp_path):
    proc, _ = _run(tmp_path, [])
    assert proc.returncode == 2
    assert "usage:" in proc.stderr


def test_dispatch_uses_shared_key_and_safe_ssh_options(tmp_path):
    key = tmp_path / "robot-key"
    key.write_text("dummy")
    proc, capture = _run(
        tmp_path,
        ["echo hello"],
        key=key,
        env_extra={
            "G1_ROBOT_HOST": "192.0.2.10",
            "G1_ROBOT_USER": "robotuser",
            "G1_ROBOT_PORT": "2222",
        },
    )
    assert proc.returncode == 0, proc.stderr
    args = _capture(capture)
    assert args[args.index("-i") + 1] == str(key)
    assert args[args.index("-p") + 1] == "2222"
    for option in (
        "BatchMode=yes",
        "IdentitiesOnly=yes",
        "PreferredAuthentications=publickey",
        "PasswordAuthentication=no",
        "StrictHostKeyChecking=yes",
        "ConnectTimeout=5",
    ):
        assert option in args
    assert args[-2:] == ["robotuser@192.0.2.10", "echo hello"]


def test_default_host_and_key_path(tmp_path):
    home = tmp_path / "home"
    key = home / ".ssh" / "g1_robot_ed25519"
    key.parent.mkdir(parents=True)
    key.write_text("dummy")
    proc, capture = _run(tmp_path, ["echo default"], home=home)
    assert proc.returncode == 0, proc.stderr
    args = _capture(capture)
    assert args[args.index("-i") + 1] == str(key)
    assert args[-2:] == ["unitree@192.168.123.164", "echo default"]
