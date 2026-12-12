"""Tests for the transport layer.

The DDS implementation is only exercised structurally (construction, and the
guard that refuses to write before ``open``); actually opening it would need a
running simulator or robot, which unit tests must not require.
"""

from __future__ import annotations

import time

import numpy as np
import pytest

from g1_teleop import core
from g1_teleop.transport import (
    LowStateSnapshot,
    NullTransport,
    RecordingTransport,
    TransportConfig,
    TransportError,
    UnitreeDdsTransport,
    make_transport,
    wait_for_state,
)


def _command(value: float = 0.1) -> core.MotorCommand:
    return core.MotorCommand(q=np.full(core.NUM_G1_MOTORS, value))


# --------------------------------------------------------------------------
# Config / snapshot
# --------------------------------------------------------------------------

def test_transport_config_defaults():
    cfg = TransportConfig()
    assert cfg.domain_id == 1
    assert cfg.interface == "lo"
    assert cfg.cmd_topic == "rt/lowcmd"
    assert cfg.state_topic == "rt/lowstate"
    assert cfg.dof == 29
    assert cfg.as_dict()["domain_id"] == 1


def test_snapshot_zero_and_age():
    snap = LowStateSnapshot.zero()
    assert snap.q.shape == (core.NUM_G1_MOTORS,)
    assert snap.age() >= 0.0
    assert snap.age(now=snap.stamp + 2.0) == pytest.approx(2.0)


# --------------------------------------------------------------------------
# NullTransport
# --------------------------------------------------------------------------

def test_null_transport_lifecycle():
    t = NullTransport()
    assert not t.is_open
    t.open()
    assert t.is_open
    t.write(_command())
    assert t.writes == 1
    assert t.read_state() is not None
    t.close()
    assert not t.is_open


def test_write_before_open_is_rejected():
    with pytest.raises(TransportError):
        NullTransport().write(_command())


def test_null_transport_state_injection():
    t = NullTransport()
    t.open()
    snap = LowStateSnapshot.zero()
    snap.q[:] = 0.5
    t.set_state(snap)
    assert t.read_state() is snap


# --------------------------------------------------------------------------
# RecordingTransport
# --------------------------------------------------------------------------

def test_recording_transport_captures_commands():
    t = RecordingTransport()
    t.open()
    t.write(_command(0.1), mode_machine=5)
    t.write(_command(0.2), mode_machine=5)
    assert len(t.commands) == 2
    assert t.writes == 2
    assert t.mode_machines == [5, 5]
    assert np.allclose(t.last().q, 0.2)
    assert t.as_array().shape == (2, core.NUM_G1_MOTORS)


def test_recording_transport_snapshots_are_independent():
    """Mutating the caller's array afterwards must not rewrite history."""
    t = RecordingTransport()
    t.open()
    cmd = _command(0.1)
    t.write(cmd)
    cmd.q[:] = 9.9
    assert np.allclose(t.commands[0].q, 0.1)


def test_recording_transport_honours_keep_limit():
    t = RecordingTransport(keep=3)
    t.open()
    for i in range(10):
        t.write(_command(i * 0.01))
    assert len(t.commands) == 3
    assert t.writes == 10


def test_recording_transport_last_on_empty_raises():
    with pytest.raises(LookupError):
        RecordingTransport().last()


def test_recording_transport_empty_array_shape():
    assert RecordingTransport().as_array().shape == (0, core.NUM_G1_MOTORS)


# --------------------------------------------------------------------------
# Factory
# --------------------------------------------------------------------------

@pytest.mark.parametrize(
    "kind,expected",
    [("null", NullTransport), ("record", RecordingTransport), ("dds", UnitreeDdsTransport)],
)
def test_make_transport_kinds(kind, expected):
    assert isinstance(make_transport(kind), expected)


def test_make_transport_is_case_insensitive():
    assert isinstance(make_transport("NULL"), NullTransport)


def test_make_transport_rejects_unknown():
    with pytest.raises(ValueError):
        make_transport("carrier-pigeon")


# --------------------------------------------------------------------------
# DDS transport guards
# --------------------------------------------------------------------------

def test_dds_write_before_open_is_rejected():
    with pytest.raises(TransportError):
        UnitreeDdsTransport().write(_command())


def test_dds_starts_closed_and_idle():
    t = UnitreeDdsTransport(TransportConfig(domain_id=1, interface="lo"))
    assert not t.is_open
    assert t.read_state() is None
    assert t.stats == {"tx": 0, "rx": 0}


# --------------------------------------------------------------------------
# wait_for_state
# --------------------------------------------------------------------------

class _SilentTransport(NullTransport):
    def read_state(self):
        return None


def test_wait_for_state_returns_injected_sample():
    t = NullTransport()
    t.open()
    snap = wait_for_state(t, timeout=1.0, poll=0.01)
    assert snap is not None


def test_wait_for_state_times_out():
    t = _SilentTransport()
    t.open()
    started = time.monotonic()
    assert wait_for_state(t, timeout=0.15, poll=0.01) is None
    assert time.monotonic() - started >= 0.15
