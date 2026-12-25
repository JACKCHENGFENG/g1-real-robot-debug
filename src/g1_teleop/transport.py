"""Transport layer for the G1 teleoperation stack.

Everything that actually touches the robot lives here, so the rest of the
package can be unit-tested without hardware. Three implementations exist:

``UnitreeDdsTransport``
    Real CycloneDDS link through ``unitree_sdk2py`` (robot or MuJoCo bridge).
``NullTransport``
    Accepts commands, discards them. Used for ``--dry-run`` and in tests.
``RecordingTransport``
    Wraps another transport and keeps every command in memory, which is how
    test_transport.py checks the exact wire content.

The SDK is imported lazily inside :meth:`UnitreeDdsTransport.open` so that
``import g1_teleop.transport`` keeps working on a machine without the SDK.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Protocol, Tuple

import numpy as np

from . import core

LOGGER = logging.getLogger(__name__)

# DDS topic names. Python-side names ("/lowcmd") are the ROS 2 aliases; the
# actual DDS topics carry the "rt/" prefix. Both land on the same samples.
TOPIC_LOWCMD = "rt/lowcmd"
TOPIC_LOWSTATE = "rt/lowstate"
TOPIC_ARM_SDK = "rt/arm_sdk"

KNOWN_TOPICS = (TOPIC_LOWCMD, TOPIC_LOWSTATE, TOPIC_ARM_SDK)


@dataclass
class TransportConfig:
    """Where and how to reach the robot."""

    domain_id: int = 1
    interface: str = "lo"
    cmd_topic: str = TOPIC_LOWCMD
    state_topic: str = TOPIC_LOWSTATE
    # For a 23-DoF G1 the two wrist pitch/yaw pairs and the waist roll/pitch
    # do not exist; those slots are then left out of the command.
    dof: int = 29

    def as_dict(self) -> Dict[str, object]:
        return {
            "domain_id": self.domain_id,
            "interface": self.interface,
            "cmd_topic": self.cmd_topic,
            "state_topic": self.state_topic,
            "dof": self.dof,
        }


@dataclass
class LowStateSnapshot:
    """Decoded, dependency-free view of one ``unitree_hg/LowState`` sample."""

    stamp: float
    tick: int = 0
    mode_machine: int = 0
    mode_pr: int = 0
    q: np.ndarray = field(default_factory=lambda: np.zeros(core.NUM_G1_MOTORS))
    dq: np.ndarray = field(default_factory=lambda: np.zeros(core.NUM_G1_MOTORS))
    tau_est: np.ndarray = field(default_factory=lambda: np.zeros(core.NUM_G1_MOTORS))
    quaternion: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    @classmethod
    def zero(cls) -> "LowStateSnapshot":
        return cls(stamp=time.time())

    def age(self, now: Optional[float] = None) -> float:
        """Seconds since this sample was captured."""
        return (time.time() if now is None else now) - self.stamp


class Transport(Protocol):
    """Minimal contract shared by every transport implementation."""

    def open(self) -> None:
        ...

    def close(self) -> None:
        ...

    def write(self, command: core.MotorCommand, mode_machine: int = 0) -> None:
        ...

    def read_state(self) -> Optional[LowStateSnapshot]:
        ...

    @property
    def is_open(self) -> bool:
        ...


class TransportError(RuntimeError):
    """Raised when the DDS link cannot be established or breaks."""


# --------------------------------------------------------------------------
# Null / recording transports
# --------------------------------------------------------------------------

class NullTransport:
    """Accepts and discards commands; useful for ``--dry-run`` and tests."""

    def __init__(self, config: Optional[TransportConfig] = None) -> None:
        self.config = config or TransportConfig()
        self.writes: int = 0
        self._open = False
        self._state = LowStateSnapshot.zero()

    def open(self) -> None:
        self._open = True
        LOGGER.info("NullTransport opened (no robot will be commanded)")

    def close(self) -> None:
        self._open = False

    def write(self, command: core.MotorCommand, mode_machine: int = 0) -> None:
        if not self._open:
            raise TransportError("write() before open()")
        self.writes += 1

    def read_state(self) -> Optional[LowStateSnapshot]:
        return self._state

    def set_state(self, state: LowStateSnapshot) -> None:
        """Inject a state snapshot (simulation / tests)."""
        self._state = state

    @property
    def is_open(self) -> bool:
        return self._open


class RecordingTransport(NullTransport):
    """Keeps a copy of every command it is given, for assertions and replay."""

    def __init__(
        self,
        config: Optional[TransportConfig] = None,
        keep: int = 10_000,
    ) -> None:
        super().__init__(config)
        self.keep = keep
        self.commands: List[core.MotorCommand] = []
        self.mode_machines: List[int] = []

    def write(self, command: core.MotorCommand, mode_machine: int = 0) -> None:
        super().write(command, mode_machine)
        if len(self.commands) < self.keep:
            self.commands.append(
                core.MotorCommand(
                    q=command.q.copy(),
                    dq=None if command.dq is None else command.dq.copy(),
                    kp=None if command.kp is None else command.kp.copy(),
                    kd=None if command.kd is None else command.kd.copy(),
                    tau=None if command.tau is None else command.tau.copy(),
                    mode=None if command.mode is None else command.mode.copy(),
                )
            )
            self.mode_machines.append(int(mode_machine))

    def last(self) -> core.MotorCommand:
        if not self.commands:
            raise LookupError("no command recorded yet")
        return self.commands[-1]

    def as_array(self) -> np.ndarray:
        """All recorded targets as an ``(n, 29)`` array."""
        if not self.commands:
            return np.zeros((0, core.NUM_G1_MOTORS))
        return np.stack([c.q for c in self.commands])


# --------------------------------------------------------------------------
# Real DDS transport
# --------------------------------------------------------------------------

class UnitreeDdsTransport:
    """CycloneDDS link to a G1 through ``unitree_sdk2py``.

    The SDK objects are created in :meth:`open` and torn down in :meth:`close`;
    a receive thread turns incoming ``LowState`` samples into
    :class:`LowStateSnapshot` values so callers never touch message structs.
    """

    def __init__(self, config: Optional[TransportConfig] = None) -> None:
        self.config = config or TransportConfig()
        self._open = False
        self._lock = threading.Lock()
        self._latest: Optional[LowStateSnapshot] = None
        self._rx_count = 0
        self._tx_count = 0

        self._publisher = None
        self._subscriber = None
        self._cmd_msg = None
        self._crc = None
        self._msg_type = None

    # -- lifecycle ---------------------------------------------------------

    def open(self) -> None:
        if self._open:
            return
        try:
            from unitree_sdk2py.core.channel import (
                ChannelFactoryInitialize,
                ChannelPublisher,
                ChannelSubscriber,
            )
            from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
            from unitree_sdk2py.utils.crc import CRC
        except ImportError as exc:  # pragma: no cover - depends on host
            raise TransportError(
                "unitree_sdk2py is not importable. Install it, or add "
                "third_party/unitree/unitree_sdk2_python to PYTHONPATH, or run "
                "with --dry-run."
            ) from exc

        ChannelFactoryInitialize(self.config.domain_id, self.config.interface)

        self._msg_type = LowCmd_
        self._crc = CRC()
        self._cmd_msg = unitree_hg_msg_dds__LowCmd_()
        cmd = self._cmd_msg
        if hasattr(cmd, "mode_machine"):
            cmd.mode_machine = 0
        for i in range(core.MOTOR_ARRAY_SIZE):
            cmd.motor_cmd[i].mode = core.MODE_RELEASE
            cmd.motor_cmd[i].q = 0.0
            cmd.motor_cmd[i].dq = 0.0
            cmd.motor_cmd[i].kp = 0.0
            cmd.motor_cmd[i].kd = 0.0
            cmd.motor_cmd[i].tau = 0.0

        self._publisher = ChannelPublisher(self.config.cmd_topic, LowCmd_)
        self._publisher.Init()

        self._subscriber = ChannelSubscriber(self.config.state_topic, LowState_)
        self._subscriber.Init(self._on_state, 10)

        self._open = True
        LOGGER.info(
            "UnitreeDdsTransport open: domain=%s iface=%s cmd=%s state=%s",
            self.config.domain_id,
            self.config.interface,
            self.config.cmd_topic,
            self.config.state_topic,
        )

    def close(self) -> None:
        if not self._open:
            return
        self._open = False
        try:
            if self._subscriber is not None:
                self._subscriber.Close()
        except Exception:  # pragma: no cover - SDK teardown is best effort
            LOGGER.debug("subscriber close failed", exc_info=True)
        try:
            if self._publisher is not None:
                self._publisher.Close()
        except Exception:  # pragma: no cover
            LOGGER.debug("publisher close failed", exc_info=True)
        self._subscriber = None
        self._publisher = None
        LOGGER.info("UnitreeDdsTransport closed (%d tx, %d rx)", self._tx_count, self._rx_count)

    # -- receive path ------------------------------------------------------

    def _on_state(self, msg) -> None:  # pragma: no cover - needs DDS
        n = core.NUM_G1_MOTORS
        q = np.zeros(n)
        dq = np.zeros(n)
        tau = np.zeros(n)
        motors = msg.motor_state
        for i in range(n):
            q[i] = float(motors[i].q)
            dq[i] = float(motors[i].dq)
            tau[i] = float(motors[i].tau_est)
        imu = msg.imu_state
        snap = LowStateSnapshot(
            stamp=time.time(),
            tick=int(getattr(msg, "tick", 0)),
            mode_machine=int(getattr(msg, "mode_machine", 0)),
            mode_pr=int(getattr(msg, "mode_pr", 0)),
            q=q,
            dq=dq,
            tau_est=tau,
            quaternion=tuple(float(v) for v in getattr(imu, "quaternion", (1, 0, 0, 0))),
            rpy=tuple(float(v) for v in getattr(imu, "rpy", (0, 0, 0))),
        )
        with self._lock:
            self._latest = snap
            self._rx_count += 1

    def read_state(self) -> Optional[LowStateSnapshot]:
        with self._lock:
            return self._latest

    # -- transmit path -----------------------------------------------------

    def write(self, command: core.MotorCommand, mode_machine: int = 0) -> None:
        if not self._open:
            raise TransportError("write() before open()")
        cmd = self._cmd_msg
        if hasattr(cmd, "mode_machine"):
            cmd.mode_machine = int(mode_machine)
        for i in range(core.NUM_G1_MOTORS):
            motor = cmd.motor_cmd[i]
            motor.mode = int(command.mode[i])
            motor.q = float(command.q[i])
            motor.dq = float(command.dq[i])
            motor.tau = float(command.tau[i])
            motor.kp = float(command.kp[i])
            motor.kd = float(command.kd[i])
        if hasattr(cmd, "crc"):
            cmd.crc = self._crc.Crc(cmd)
        self._publisher.Write(cmd)
        with self._lock:
            self._tx_count += 1

    @property
    def is_open(self) -> bool:
        return self._open

    @property
    def stats(self) -> Dict[str, int]:
        with self._lock:
            return {"tx": self._tx_count, "rx": self._rx_count}


# --------------------------------------------------------------------------
# Factory
# --------------------------------------------------------------------------

TRANSPORT_KINDS = ("dds", "null", "record")


def make_transport(kind: str = "dds", config: Optional[TransportConfig] = None) -> Transport:
    """Build a transport by name. ``dds`` talks to the real robot/simulator."""
    kind = kind.lower()
    if kind == "dds":
        return UnitreeDdsTransport(config)
    if kind == "null":
        return NullTransport(config)
    if kind == "record":
        return RecordingTransport(config)
    raise ValueError(f"unknown transport {kind!r}; choose from {TRANSPORT_KINDS}")


def wait_for_state(
    transport: Transport,
    timeout: float = 5.0,
    poll: float = 0.05,
) -> Optional[LowStateSnapshot]:
    """Block until the first state sample arrives, or ``timeout`` elapses."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        snap = transport.read_state()
        if snap is not None:
            return snap
        time.sleep(poll)
    return None
