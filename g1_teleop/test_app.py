"""Tests for the teleop application loop.

These drive the real :class:`g1_teleop.app.TeleopApp` but wire it to a
``RecordingTransport`` instead of DDS, so the whole tick/publish/shutdown path
is covered without a robot or a simulator.
"""

from __future__ import annotations

import json
import time
import urllib.request

import numpy as np
import pytest

from g1_teleop import core
from g1_teleop.app import AppConfig, TeleopApp, build_parser, config_from_args
from g1_teleop.transport import RecordingTransport
from g1_teleop.viewer_server import ViewerServer, render_page


def _config(**overrides) -> AppConfig:
    base = dict(
        transport_kind="record",
        domain_id=1,
        interface="lo",
        rate_hz=500.0,
        soft_start_time=0.5,
        hold_time=0.5,
        lift_time=0.5,
        return_time=0.5,
        print_every=10.0,
        state_timeout=0.05,
    )
    base.update(overrides)
    return AppConfig(**base)


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def test_parser_defaults():
    args = build_parser().parse_args([])
    assert args.domain_id == 1
    assert args.interface == "lo"
    assert args.dof == 29
    assert args.dry_run is False


def test_config_from_args_maps_flags():
    cfg = config_from_args(["--dry-run", "--interface", "eth0", "--dof", "23", "--no-loop"])
    assert cfg.dry_run is True
    assert cfg.transport_kind == "null"
    assert cfg.interface == "eth0"
    assert cfg.dof == 23
    assert cfg.loop is False


def test_config_from_args_rejects_bad_dof():
    with pytest.raises(SystemExit):
        config_from_args(["--dof", "17"])


# --------------------------------------------------------------------------
# Setup
# --------------------------------------------------------------------------

def test_setup_builds_sequencer_with_soft_start():
    app = TeleopApp(_config())
    app.setup()
    try:
        names = [p.name for p in app.sequencer.phases]
        assert names[0] == "align"
        assert names[1:] == ["hold", "lift", "return"]
        assert isinstance(app.transport, RecordingTransport)
    finally:
        app.shutdown()


def test_setup_without_soft_start_starts_at_hold():
    app = TeleopApp(_config(soft_start_time=0.0))
    app.setup()
    try:
        assert app.sequencer.phases[0].name == "hold"
    finally:
        app.shutdown()


def test_dry_run_uses_null_transport():
    app = TeleopApp(_config(dry_run=True))
    app.setup()
    try:
        assert type(app.transport).__name__ == "NullTransport"
    finally:
        app.shutdown()


# --------------------------------------------------------------------------
# Stepping
# --------------------------------------------------------------------------

def test_step_publishes_a_command():
    app = TeleopApp(_config())
    app.setup()
    try:
        transport = app.transport
        result = app.step(0.0)
        assert transport.writes == 1
        assert result.q_cmd.shape == (core.NUM_G1_MOTORS,)
        assert result.phase == "align"
    finally:
        app.shutdown()


def test_step_output_is_always_within_joint_limits():
    app = TeleopApp(_config(soft_start_time=1.0, max_velocity=50.0))
    app.setup()
    try:
        for t in np.linspace(0.0, 4.0, 40):
            result = app.step(float(t))
            assert np.all(result.q_cmd >= core.LOWER_LIMITS - 1e-9)
            assert np.all(result.q_cmd <= core.UPPER_LIMITS + 1e-9)
    finally:
        app.shutdown()


def test_step_respects_the_slew_limit():
    app = TeleopApp(_config(soft_start_time=1.0, max_velocity=1.0, rate_hz=500.0))
    app.setup()
    try:
        previous = app._q_hold.copy()
        for t in np.linspace(0.0, 2.0, 60):
            app.step(float(t))
            step = np.max(np.abs(app._q_hold - previous))
            assert step <= 1.0 / 500.0 + 1e-9
            previous = app._q_hold.copy()
    finally:
        app.shutdown()


def test_step_requires_setup():
    app = TeleopApp(_config())
    with pytest.raises(RuntimeError):
        app.step(0.0)


# --------------------------------------------------------------------------
# Shutdown / release
# --------------------------------------------------------------------------

def test_shutdown_publishes_a_zero_gain_release():
    app = TeleopApp(_config())
    app.setup()
    transport = app.transport
    app.step(0.0)
    app.shutdown()
    last = transport.last()
    assert np.all(last.kp == 0.0)
    assert np.all(last.kd == 0.0)
    assert np.all(last.mode == core.MODE_RELEASE)


def test_shutdown_is_idempotent():
    app = TeleopApp(_config())
    app.setup()
    app.shutdown()
    app.shutdown()  # must not raise
    assert app.transport is None


# --------------------------------------------------------------------------
# Snapshot / viewer
# --------------------------------------------------------------------------

def test_snapshot_is_json_serialisable():
    app = TeleopApp(_config())
    app.setup()
    try:
        app.step(0.5)
        snap = app.snapshot()
        json.dumps(snap)  # must not raise
        assert snap["ticks"] == 1
        assert len(snap["joint_names"]) == core.NUM_G1_MOTORS
    finally:
        app.shutdown()


def test_render_page_embeds_the_joint_names():
    page = render_page(["a", "b"], {"lower": [-1, -2], "upper": [1, 2]})
    assert '"a"' in page
    assert "__NAMES__" not in page
    assert "__LIMITS__" not in page
    # The literal percent signs in the CSS/JS must survive.
    assert "100" in page


def test_viewer_serves_health_and_state():
    server = ViewerServer(port=0)
    server._httpd = None  # ensure a fresh bind below
    server.start()
    try:
        port = server._httpd.server_address[1]
        base = f"http://127.0.0.1:{port}"
        with urllib.request.urlopen(f"{base}/health", timeout=5) as r:
            assert json.loads(r.read()) == {"ok": True}
        server.update({"joint_names": ["j0"], "q_cmd": [0.1]})
        with urllib.request.urlopen(f"{base}/state", timeout=5) as r:
            assert json.loads(r.read())["q_cmd"] == [0.1]
        with urllib.request.urlopen(f"{base}/", timeout=5) as r:
            assert b"G1 TELEOP MONITOR" in r.read()
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(f"{base}/nope", timeout=5)
    finally:
        server.stop()


# --------------------------------------------------------------------------
# Full run
# --------------------------------------------------------------------------

def test_run_completes_after_the_requested_duration():
    app = TeleopApp(_config(duration=0.1, rate_hz=200.0))
    started = time.monotonic()
    assert app.run() == 0
    elapsed = time.monotonic() - started
    assert elapsed < 5.0
    assert app._ticks > 0


# --------------------------------------------------------------------------
# Hardware safety interlock
# --------------------------------------------------------------------------

def test_refuses_lowcmd_on_a_real_interface():
    """This app writes the legs; on hardware the loco controller owns /lowcmd."""
    app = TeleopApp(_config(transport_kind="dds", interface="eth0"))
    with pytest.raises(SystemExit) as excinfo:
        app._check_hardware_safety("dds")
    message = str(excinfo.value)
    assert "legs" in message
    assert "arm_sdk" in message


def test_loopback_passes_the_interlock():
    app = TeleopApp(_config(transport_kind="dds", interface="lo"))
    app._check_hardware_safety("dds")  # must not raise


def test_explicit_opt_in_bypasses_the_interlock():
    app = TeleopApp(_config(transport_kind="dds", interface="eth0", allow_real_robot=True))
    app._check_hardware_safety("dds")  # must not raise


@pytest.mark.parametrize("kind", ["null", "record"])
def test_non_dds_transports_pass_the_interlock(kind):
    app = TeleopApp(_config(transport_kind=kind, interface="eth0"))
    app._check_hardware_safety(kind)  # must not raise


def test_allow_real_robot_flag_parsed():
    assert config_from_args(["--allow-real-robot"]).allow_real_robot is True
    assert config_from_args([]).allow_real_robot is False
