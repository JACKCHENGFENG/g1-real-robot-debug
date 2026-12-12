"""Entry point for the G1 teleoperation demo.

Ties the pure logic in :mod:`g1_teleop.core` to a :mod:`g1_teleop.transport`
and drives it at a fixed rate. Run it as::

    python3 -m g1_teleop.app --dry-run
    python3 -m g1_teleop.app --interface lo --domain-id 1       # MuJoCo
    python3 -m g1_teleop.app --interface eth0 --dof 23          # real robot

Safety behaviour worth knowing about:

* the first phase ramps from the *measured* pose to the stand pose, so a robot
  that is not standing exactly where we expect is never commanded to jump;
* every target passes through :class:`g1_teleop.core.SafetyLimiter`;
* on exit (Ctrl-C, error, or ``--duration`` elapsing) a release command with
  zero gains is published, handing the joints back to the loco policy.
"""

from __future__ import annotations

import argparse
import contextlib
import logging
import signal
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import numpy as np

from . import core
from .transport import (
    LowStateSnapshot,
    RecordingTransport,
    Transport,
    TransportConfig,
    TransportError,
    make_transport,
    wait_for_state,
)

LOGGER = logging.getLogger("g1_teleop")

DEFAULT_RATE_HZ = 500.0  # matches the SDK's low-level control period of 2 ms


@dataclass
class AppConfig:
    """Everything the app needs to know, in one place."""

    transport_kind: str = "dds"
    domain_id: int = 1
    interface: str = "lo"
    cmd_topic: str = "rt/lowcmd"
    state_topic: str = "rt/lowstate"
    dof: int = core.NUM_G1_MOTORS
    rate_hz: float = DEFAULT_RATE_HZ
    duration: Optional[float] = None
    dry_run: bool = False
    loop: bool = True
    hold_time: float = 3.0
    lift_time: float = 2.0
    return_time: float = 2.0
    soft_start_time: float = 2.0
    max_velocity: float = 2.0
    state_timeout: float = 1.0
    viewer: bool = False
    viewer_port: int = 8765
    print_every: float = 1.0
    # This app writes ALL 29 motors to /lowcmd, legs included. On a real G1 the
    # locomotion controller is already publishing /lowcmd at ~1 kHz, so a second
    # publisher fights it for the legs and the robot would very likely fall.
    # Hardware arm control belongs on /arm_sdk (moveit2/g1_trajectory.py). The
    # opt-in below is deliberately explicit.
    allow_real_robot: bool = False

    def transport_config(self) -> TransportConfig:
        return TransportConfig(
            domain_id=self.domain_id,
            interface=self.interface,
            cmd_topic=self.cmd_topic,
            state_topic=self.state_topic,
            dof=self.dof,
        )


@dataclass
class StepResult:
    """What one control tick produced, for logging and for the viewer."""

    t: float
    phase: str
    q_cmd: np.ndarray
    q_meas: Optional[np.ndarray]
    max_abs_error: float
    state_age: float


class TeleopApp:
    """Fixed-rate publisher of a keyframe pose sequence."""

    def __init__(self, config: Optional[AppConfig] = None) -> None:
        self.config = config or AppConfig()
        self.dt = 1.0 / float(self.config.rate_hz)
        self.transport: Optional[Transport] = None
        self.sequencer: Optional[core.PoseSequencer] = None
        self.limiter = core.SafetyLimiter(
            max_velocity=self.config.max_velocity, dt=self.dt
        )
        self._q_hold = core.stand_pose()
        self._mode_machine = 0
        self._running = False
        self._ticks = 0
        self._viewer = None
        self._start_time = 0.0
        self._last_result: Optional[StepResult] = None

    # -- setup -------------------------------------------------------------

    def _build_sequencer(self, start_q: np.ndarray) -> core.PoseSequencer:
        stand = core.clamp_to_limits(core.stand_pose())
        up = core.clamp_to_limits(core.arms_raised_pose(stand))
        phases: List[core.Phase] = []
        if self.config.soft_start_time > 0.0:
            phases.append(
                core.Phase("align", np.asarray(start_q, dtype=float), stand,
                           self.config.soft_start_time)
            )
        phases.extend(
            [
                core.Phase("hold", stand, stand, self.config.hold_time),
                core.Phase("lift", stand, up, self.config.lift_time),
                core.Phase("return", up, stand, self.config.return_time),
            ]
        )
        return core.PoseSequencer(phases, loop=self.config.loop)

    def _check_hardware_safety(self, kind: str) -> None:
        """Refuse to command legs on real hardware unless explicitly forced."""
        if kind != "dds" or self.config.allow_real_robot:
            return
        if self.config.interface == "lo":
            return  # loopback: the simulator
        raise SystemExit(
            "refusing to start: this app publishes all 29 motors (legs included) "
            f"to /lowcmd over {self.config.interface!r}.\n"
            "On a real G1 the locomotion controller owns /lowcmd, so writing it "
            "would fight for the legs and could make the robot fall.\n"
            "For hardware arm control use: ros2 launch moveit2/g1_moveit.launch.py "
            "(/arm_sdk).\n"
            "If you really mean to take over the whole robot, pass --allow-real-robot."
        )

    def setup(self) -> None:
        cfg = self.config
        kind = "null" if cfg.dry_run else cfg.transport_kind
        self._check_hardware_safety(kind)
        self.transport = make_transport(kind, cfg.transport_config())
        self.transport.open()

        start_q = core.stand_pose()
        state = wait_for_state(self.transport, timeout=min(cfg.state_timeout, 2.0))
        if state is not None:
            start_q = state.q
            self._q_hold = state.q.copy()
            self._mode_machine = state.mode_machine
            LOGGER.info(
                "using measured pose as start (mode_machine=%d, tick=%d)",
                state.mode_machine,
                state.tick,
            )
        else:
            LOGGER.warning(
                "no low state received within %.1fs; starting from the nominal "
                "stand pose. Use --dry-run if no simulator/robot is running.",
                min(cfg.state_timeout, 2.0),
            )

        self.sequencer = self._build_sequencer(start_q)

        if cfg.viewer:
            from .viewer_server import ViewerServer

            self._viewer = ViewerServer(port=cfg.viewer_port, source=self.snapshot)
            self._viewer.start()
            LOGGER.info("viewer listening on http://127.0.0.1:%d", cfg.viewer_port)

    # -- per-tick logic ----------------------------------------------------

    def step(self, t: float) -> StepResult:
        """Advance the sequence to time ``t`` and publish one command."""
        if self.transport is None or self.sequencer is None:
            raise RuntimeError("setup() must be called before step()")

        phase_name, target = self.sequencer.sample(t)
        state = self.transport.read_state()
        if state is not None:
            # mode_machine has to echo whatever the robot reports, otherwise
            # the firmware rejects the frame.
            self._mode_machine = state.mode_machine

        # The slew limit is applied against the previous *command*, not the
        # measured pose: if it were measured, a robot that is not tracking
        # (still sitting, or being held) would freeze the target forever.
        projected = self.limiter.project(target, self._q_hold)
        command = core.MotorCommand(q=projected)
        self.transport.write(command, mode_machine=self._mode_machine)
        self._ticks += 1
        self._q_hold = projected

        err = 0.0
        if state is not None:
            err = core.tracking_report(projected, state.q)["max_abs"]  # type: ignore[assignment]

        result = StepResult(
            t=t,
            phase=phase_name,
            q_cmd=projected,
            q_meas=None if state is None else state.q,
            max_abs_error=float(err),
            state_age=float("inf") if state is None else state.age(),
        )
        self._last_result = result

        if self._viewer is not None:
            self._viewer.update(self.snapshot())
        return result

    def snapshot(self) -> Dict[str, object]:
        """JSON-safe view of the running state, used by the viewer."""
        res = self._last_result
        snap: Dict[str, object] = {
            "running": self._running,
            "ticks": self._ticks,
            "rate_hz": self.config.rate_hz,
            "dof": self.config.dof,
            "transport": self.config.transport_kind if not self.config.dry_run else "null",
            "domain_id": self.config.domain_id,
            "interface": self.config.interface,
            "joint_names": list(core.JOINT_NAMES),
            "limits": {"lower": core.LOWER_LIMITS.tolist(), "upper": core.UPPER_LIMITS.tolist()},
        }
        if res is not None:
            snap.update(
                {
                    "t": res.t,
                    "phase": res.phase,
                    "q_cmd": res.q_cmd.tolist(),
                    "q_meas": None if res.q_meas is None else res.q_meas.tolist(),
                    "max_abs_error": res.max_abs_error,
                    "state_age": res.state_age,
                }
            )
        return snap

    # -- run loop ----------------------------------------------------------

    def run(self) -> int:
        self.setup()
        self._running = True
        self._start_time = time.perf_counter()
        loop_period = self.dt
        next_tick = self._start_time
        next_print = self._start_time
        exit_code = 0
        try:
            while True:
                now = time.perf_counter()
                if self.config.duration is not None and now - self._start_time >= self.config.duration:
                    LOGGER.info("duration %.2fs reached", self.config.duration)
                    break
                t = now - self._start_time
                result = self.step(t)
                if now >= next_print:
                    self._log_status(result)
                    next_print = now + self.config.print_every
                next_tick += loop_period
                sleep_for = next_tick - time.perf_counter()
                if sleep_for > 0.0:
                    time.sleep(sleep_for)
                else:
                    # We are behind schedule: resynchronise instead of
                    # accumulating debt and then spinning.
                    next_tick = time.perf_counter()
        except KeyboardInterrupt:
            LOGGER.info("interrupted")
        except TransportError as exc:
            LOGGER.error("transport failure: %s", exc)
            exit_code = 1
        finally:
            self._running = False
            self.shutdown()
        return exit_code

    def _log_status(self, result: StepResult) -> None:
        arms = core.group_indices("arms")
        meas = "n/a" if result.q_meas is None else f"{result.max_abs_error:.3f}rad"
        LOGGER.info(
            "t=%6.2fs phase=%-6s ticks=%d max_err=%s age=%.2fs",
            result.t,
            result.phase,
            self._ticks,
            meas,
            result.state_age,
        )
        LOGGER.debug("target(arms)=%s", np.round(result.q_cmd[arms], 3).tolist())

    # -- teardown ----------------------------------------------------------

    def shutdown(self) -> None:
        """Publish a zero-gain release, then close the link."""
        if self._viewer is not None:
            with contextlib.suppress(Exception):
                self._viewer.stop()
            self._viewer = None
        if self.transport is None:
            return
        try:
            if self.transport.is_open:
                release = core.MotorCommand(
                    q=self._q_hold,
                    kp=np.zeros(core.NUM_G1_MOTORS),
                    kd=np.zeros(core.NUM_G1_MOTORS),
                    tau=np.zeros(core.NUM_G1_MOTORS),
                    mode=np.full(core.NUM_G1_MOTORS, core.MODE_RELEASE, dtype=np.uint8),
                )
                self.transport.write(release, mode_machine=self._mode_machine)
                LOGGER.info("release command published")
        except Exception:
            LOGGER.debug("could not publish release command", exc_info=True)
        finally:
            with contextlib.suppress(Exception):
                self.transport.close()
            self.transport = None


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="g1_teleop",
        description="Keyframe teleoperation demo for a Unitree G1 (29 or 23 DoF).",
    )
    p.add_argument("--dry-run", action="store_true", help="do not open the DDS link")
    p.add_argument("--domain-id", type=int, default=1, help="DDS domain id (default 1)")
    p.add_argument("--interface", default="lo", help="DDS network interface (default lo)")
    p.add_argument("--dof", type=int, choices=(23, 29), default=29)
    p.add_argument("--rate-hz", type=float, default=DEFAULT_RATE_HZ)
    p.add_argument("--duration", type=float, default=None, help="stop after N seconds")
    p.add_argument("--hold-time", type=float, default=3.0)
    p.add_argument("--lift-time", type=float, default=2.0)
    p.add_argument("--return-time", type=float, default=2.0)
    p.add_argument("--soft-start", type=float, default=2.0, help="align time in seconds")
    p.add_argument("--max-velocity", type=float, default=2.0, help="rad/s target slew limit")
    p.add_argument("--no-loop", action="store_true", help="play the sequence once")
    p.add_argument("--viewer", action="store_true", help="serve a JSON/HTML monitor")
    p.add_argument("--viewer-port", type=int, default=8765)
    p.add_argument(
        "--allow-real-robot",
        action="store_true",
        help="permit /lowcmd on a non-loopback interface (commands the LEGS; "
        "the locomotion controller also owns this topic)",
    )
    p.add_argument("--log-file", default=None)
    p.add_argument("-v", "--verbose", action="store_true")
    return p


def config_from_args(argv: Optional[List[str]] = None) -> AppConfig:
    args = build_parser().parse_args(argv)
    return AppConfig(
        transport_kind="null" if args.dry_run else "dds",
        domain_id=args.domain_id,
        interface=args.interface,
        dof=args.dof,
        rate_hz=args.rate_hz,
        duration=args.duration,
        dry_run=args.dry_run,
        loop=not args.no_loop,
        hold_time=args.hold_time,
        lift_time=args.lift_time,
        return_time=args.return_time,
        soft_start_time=args.soft_start,
        max_velocity=args.max_velocity,
        viewer=args.viewer,
        viewer_port=args.viewer_port,
        allow_real_robot=args.allow_real_robot,
    )


def configure_logging(verbose: bool = False, log_file: Optional[str] = None) -> None:
    level = logging.DEBUG if verbose else logging.INFO
    handlers: List[logging.Handler] = [logging.StreamHandler(sys.stdout)]
    if log_file:
        handlers.append(logging.FileHandler(log_file, encoding="utf-8"))
    logging.basicConfig(
        level=level,
        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
        handlers=handlers,
        force=True,
    )


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    configure_logging(args.verbose, args.log_file)
    config = config_from_args(argv)
    app = TeleopApp(config)

    def _handle_signal(signum, _frame):
        LOGGER.info("signal %s received, shutting down", signum)
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _handle_signal)
    return app.run()


if __name__ == "__main__":
    raise SystemExit(main())
