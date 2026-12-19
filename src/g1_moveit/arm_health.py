"""Pure arm thermal/mode health and non-rest hold watchdog (no ROS imports).

This is the code counterpart to hard rules 12 and 13 and incident I-26: on
2026-12-18 the right arm was held at checkpoint 2 for about 13 minutes while a
planner problem was diagnosed.  Right shoulder roll (``j23``) reached 73-75 C
and ``motorstate=512``; the arm motors then dropped to ``mode=0`` (disabled)
and the arm fell to the hip.  After the stack was stopped the motors
re-enabled themselves and ``j23`` read 77/111 C.

Everything here is pure Python so it can be tested without ROS, DDS or a real
robot.  ``tools/arm_health.py`` is the read-only ``/lowstate`` CLI and
``tools/failure_recovery.py`` is the failure-cleanup worker that uses it.

Facts used by this module:

* ``LowState.motor_state`` slots 15..21 are the left arm and 22..28 the right
  arm (``g1_core.robot_model.URDF_JOINT_NAMES``).
* A healthy arm motor has ``mode == 1`` and ``motorstate == 0``.  Any other
  value for either field is an immediate fault; there is no debounce.
* ``temperature`` is ``int16[2]``; the motor temperature is
  ``max(temperature[0], temperature[1])``.
* A motor at or above ``stop_temperature_c`` (default 85 C) is an immediate
  fault; at or above ``warn_temperature_c`` (default 70 C) it is a warning.
  This follows the official Unitree G1 protection thresholds: the SDK's
  ``g1::motor_casing_overheat`` / ``motor_winding_overheat`` use 85 C for the
  casing (``temperature[0]``) and 120 C for the winding
  (``temperature[1]``) (unitree_sdk2 ``g1/common/terminations.hpp``, commit
  ``6b72f4e``, 2025-08-08).  Because this module compares the higher of the
  two readings against one threshold, 85 C keeps both channels at or below
  the official casing limit and keeps the winding far below 120 C.
* The right arm (22..28) must not dwell away from ``HANDOVER_REST_Q``:
  no progress for more than ``hold_timeout_s`` (default 60 s) faults, and any
  non-rest dwell beyond ``absolute_timeout_s`` (default 180 s) faults.
  ``ArmHealthGuard.record_progress()`` resets only the no-progress timer;
  returning within ``rest_tolerance_rad`` (default 0.10 rad) clears both.

The thresholds are deliberately hard-capped in :func:`validate_thresholds`:
weakening them (stop above the official 85 C casing limit, a weaker rest
tolerance, a hold timeout above 180 s) is rejected instead of silently
accepted.  ``execute`` uses a lower soft stop (80 C) below this hard stop so
failure recovery can still return the arm to rest first.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

from g1_core.robot_model import (
    BOTH_ARMS,
    HANDOVER_REST_Q,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    URDF_JOINT_NAMES,
)

#: Default thresholds.  Do not weaken these: see validate_thresholds().
#: 85 C is the official G1 casing termination limit (unitree_sdk2
#: ``g1::motor_casing_overheat``); winding overheat is 120 C.  This guard uses
#: max(casing, winding), so 85 C is conservative on the winding channel.
DEFAULT_STOP_TEMPERATURE_C = 85.0
DEFAULT_WARN_TEMPERATURE_C = 70.0
#: Official-aligned per-channel hard limits (I-42): casing >85 C, winding
#: >120 C in the G1 SDK; we cap casing at 85 and winding at 120.  The optional
#: per-channel mode is enabled by passing all four channel thresholds; the
#: legacy single stop/warn pair remains the default for backwards
#: compatibility.  The execute soft defaults are lower (see grasp_session.py).
DEFAULT_CASING_STOP_TEMPERATURE_C = 85.0
DEFAULT_CASING_WARN_TEMPERATURE_C = 70.0
DEFAULT_WINDING_STOP_TEMPERATURE_C = 115.0
DEFAULT_WINDING_WARN_TEMPERATURE_C = 85.0
DEFAULT_HOLD_TIMEOUT_S = 60.0
DEFAULT_ABSOLUTE_TIMEOUT_S = 180.0
DEFAULT_REST_TOLERANCE_RAD = 0.10
DEFAULT_LOWSTATE_TIMEOUT_S = 1.0

#: Descriptive aliases used in prose/tests (the canonical names are above).
DEFAULT_HOLD_NO_PROGRESS_TIMEOUT_S = DEFAULT_HOLD_TIMEOUT_S
DEFAULT_HOLD_ABSOLUTE_TIMEOUT_S = DEFAULT_ABSOLUTE_TIMEOUT_S

#: Hard caps.  Weakening any of these is rejected.  The 85 C stop cap is the
#: official G1 casing protection limit; raising it would exceed the official
#: threshold on at least one channel.
MAX_STOP_TEMPERATURE_C = 85.0
MAX_CASING_STOP_TEMPERATURE_C = 85.0
MAX_WINDING_STOP_TEMPERATURE_C = 120.0
MAX_HOLD_TIMEOUT_S = 180.0
MAX_REST_TOLERANCE_RAD = 0.10
#: lowstate_timeout_s only has to be finite and positive; no default is
#: given by the incident, so no upper cap is imposed (default 1.0 s matches
#: the existing MotionGuard timeout).
DEFAULT_TOPIC = "/lowstate"


class ArmHealthError(ValueError):
    """Base class for arm-health configuration and parsing errors."""


class ArmHealthConfigError(ArmHealthError):
    """A threshold or watchdog configuration is invalid or too weak."""


class ArmHealthParseError(ArmHealthError):
    """A LowState-like object or mapping could not be parsed."""


def _finite_number(value: Any, label: str, error: type = ArmHealthConfigError) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise error(f"{label} must be a number, got {value!r}")
    number = float(value)
    if not math.isfinite(number):
        raise error(f"{label} must be finite, got {value!r}")
    return number


def _int_value(value: Any, label: str) -> int:
    if isinstance(value, bool):
        raise ArmHealthParseError(f"{label} must be an integer, got {value!r}")
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise ArmHealthParseError(f"{label} is not an integer: {value!r}") from exc


def _float_value(value: Any, label: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ArmHealthParseError(f"{label} is not a number: {value!r}") from exc
    if not math.isfinite(number):
        raise ArmHealthParseError(f"{label} is not finite: {value!r}")
    return number


# ---------------------------------------------------------------------------
# Thresholds
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ArmHealthThresholds:
    """Validated thresholds shared by the guard, status and CLI tools."""

    stop_temperature_c: float = DEFAULT_STOP_TEMPERATURE_C
    warn_temperature_c: float = DEFAULT_WARN_TEMPERATURE_C
    #: Optional per-channel limits (I-42).  When all four are set, casing
    #: (temperature[0]) and winding (temperature[1]) are checked independently
    #: and the legacy stop/warn pair is ignored for temperature faults.
    casing_stop_temperature_c: Optional[float] = None
    casing_warn_temperature_c: Optional[float] = None
    winding_stop_temperature_c: Optional[float] = None
    winding_warn_temperature_c: Optional[float] = None
    hold_timeout_s: float = DEFAULT_HOLD_TIMEOUT_S
    absolute_timeout_s: float = DEFAULT_ABSOLUTE_TIMEOUT_S
    rest_tolerance_rad: float = DEFAULT_REST_TOLERANCE_RAD
    lowstate_timeout_s: float = DEFAULT_LOWSTATE_TIMEOUT_S

    #: Readable aliases for the two hold timers.
    @property
    def hold_no_progress_timeout_s(self) -> float:
        return self.hold_timeout_s

    @property
    def hold_absolute_timeout_s(self) -> float:
        return self.absolute_timeout_s

    @property
    def non_rest_absolute_timeout_s(self) -> float:
        return self.absolute_timeout_s

    @property
    def per_channel(self) -> bool:
        return all(
            value is not None
            for value in (
                self.casing_stop_temperature_c,
                self.casing_warn_temperature_c,
                self.winding_stop_temperature_c,
                self.winding_warn_temperature_c,
            )
        )

    def validate(self) -> "ArmHealthThresholds":
        stop = _finite_number(self.stop_temperature_c, "stop_temperature_c")
        warn = _finite_number(self.warn_temperature_c, "warn_temperature_c")
        hold = _finite_number(self.hold_timeout_s, "hold_timeout_s")
        absolute = _finite_number(self.absolute_timeout_s, "absolute_timeout_s")
        rest = _finite_number(self.rest_tolerance_rad, "rest_tolerance_rad")
        lowstate = _finite_number(self.lowstate_timeout_s, "lowstate_timeout_s")

        if not (0.0 <= warn < stop):
            raise ArmHealthConfigError(
                "warn_temperature_c must be >= 0 and strictly below "
                f"stop_temperature_c (warn={warn:g}, stop={stop:g})"
            )
        if stop > MAX_STOP_TEMPERATURE_C + 1e-9:
            raise ArmHealthConfigError(
                f"stop_temperature_c must be <= {MAX_STOP_TEMPERATURE_C:g} C "
                f"(got {stop:g} C); weakening the thermal stop is not allowed"
            )
        channel_values = (
            self.casing_stop_temperature_c,
            self.casing_warn_temperature_c,
            self.winding_stop_temperature_c,
            self.winding_warn_temperature_c,
        )
        if any(value is not None for value in channel_values):
            if not all(value is not None for value in channel_values):
                raise ArmHealthConfigError(
                    "per-channel temperature limits require all four of "
                    "casing_stop/casing_warn/winding_stop/winding_warn"
                )
            casing_stop = _finite_number(
                self.casing_stop_temperature_c, "casing_stop_temperature_c"
            )
            casing_warn = _finite_number(
                self.casing_warn_temperature_c, "casing_warn_temperature_c"
            )
            winding_stop = _finite_number(
                self.winding_stop_temperature_c, "winding_stop_temperature_c"
            )
            winding_warn = _finite_number(
                self.winding_warn_temperature_c, "winding_warn_temperature_c"
            )
            for label, warn_v, stop_v, cap in (
                ("casing", casing_warn, casing_stop,
                 MAX_CASING_STOP_TEMPERATURE_C),
                ("winding", winding_warn, winding_stop,
                 MAX_WINDING_STOP_TEMPERATURE_C),
            ):
                if not (0.0 <= warn_v < stop_v):
                    raise ArmHealthConfigError(
                        f"{label} warn must be >= 0 and strictly below its "
                        f"stop (warn={warn_v:g}, stop={stop_v:g})"
                    )
                if stop_v > cap + 1e-9:
                    raise ArmHealthConfigError(
                        f"{label} stop must be <= {cap:g} C (got {stop_v:g} C); "
                        "weakening the official thermal limit is not allowed"
                    )
        if not (0.0 < hold <= MAX_HOLD_TIMEOUT_S + 1e-9):
            raise ArmHealthConfigError(
                f"hold_timeout_s must be in (0, {MAX_HOLD_TIMEOUT_S:g}] s "
                f"(got {hold:g} s)"
            )
        if not (hold <= absolute <= MAX_HOLD_TIMEOUT_S + 1e-9):
            raise ArmHealthConfigError(
                "absolute_timeout_s must be >= hold_timeout_s and <= "
                f"{MAX_HOLD_TIMEOUT_S:g} s (hold={hold:g}, absolute={absolute:g})"
            )
        if not (0.0 < rest <= MAX_REST_TOLERANCE_RAD + 1e-9):
            raise ArmHealthConfigError(
                f"rest_tolerance_rad must be in (0, {MAX_REST_TOLERANCE_RAD:g}] "
                f"rad (got {rest:g} rad)"
            )
        if lowstate <= 0.0:
            raise ArmHealthConfigError(
                f"lowstate_timeout_s must be > 0 (got {lowstate:g} s)"
            )
        return ArmHealthThresholds(
            stop_temperature_c=stop,
            warn_temperature_c=warn,
            casing_stop_temperature_c=self.casing_stop_temperature_c,
            casing_warn_temperature_c=self.casing_warn_temperature_c,
            winding_stop_temperature_c=self.winding_stop_temperature_c,
            winding_warn_temperature_c=self.winding_warn_temperature_c,
            hold_timeout_s=hold,
            absolute_timeout_s=absolute,
            rest_tolerance_rad=rest,
            lowstate_timeout_s=lowstate,
        )

    def as_dict(self) -> Dict[str, float]:
        result = {
            "stop_temperature_c": self.stop_temperature_c,
            "warn_temperature_c": self.warn_temperature_c,
            "hold_timeout_s": self.hold_timeout_s,
            "absolute_timeout_s": self.absolute_timeout_s,
            "rest_tolerance_rad": self.rest_tolerance_rad,
            "lowstate_timeout_s": self.lowstate_timeout_s,
        }
        if self.per_channel:
            result.update({
                "casing_stop_temperature_c": self.casing_stop_temperature_c,
                "casing_warn_temperature_c": self.casing_warn_temperature_c,
                "winding_stop_temperature_c": self.winding_stop_temperature_c,
                "winding_warn_temperature_c": self.winding_warn_temperature_c,
            })
        return result


def validate_thresholds(
    *,
    stop_temperature_c: float = DEFAULT_STOP_TEMPERATURE_C,
    warn_temperature_c: float = DEFAULT_WARN_TEMPERATURE_C,
    casing_stop_temperature_c: Optional[float] = None,
    casing_warn_temperature_c: Optional[float] = None,
    winding_stop_temperature_c: Optional[float] = None,
    winding_warn_temperature_c: Optional[float] = None,
    hold_timeout_s: float = DEFAULT_HOLD_TIMEOUT_S,
    absolute_timeout_s: float = DEFAULT_ABSOLUTE_TIMEOUT_S,
    rest_tolerance_rad: float = DEFAULT_REST_TOLERANCE_RAD,
    lowstate_timeout_s: float = DEFAULT_LOWSTATE_TIMEOUT_S,
) -> ArmHealthThresholds:
    """Validate and return thresholds; refuse weaker-than-allowed values."""
    return ArmHealthThresholds(
        stop_temperature_c=stop_temperature_c,
        warn_temperature_c=warn_temperature_c,
        casing_stop_temperature_c=casing_stop_temperature_c,
        casing_warn_temperature_c=casing_warn_temperature_c,
        winding_stop_temperature_c=winding_stop_temperature_c,
        winding_warn_temperature_c=winding_warn_temperature_c,
        hold_timeout_s=hold_timeout_s,
        absolute_timeout_s=absolute_timeout_s,
        rest_tolerance_rad=rest_tolerance_rad,
        lowstate_timeout_s=lowstate_timeout_s,
    ).validate()


DEFAULT_THRESHOLDS = validate_thresholds()


# ---------------------------------------------------------------------------
# Parsed samples and status records
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ArmHealthFault:
    """A single immediate fault, styled after runtime_guard.GuardFault."""

    kind: str
    message: str
    joint: Optional[str] = None
    joint_index: Optional[int] = None
    value: Optional[float] = None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "kind": self.kind,
            "message": self.message,
            "joint": self.joint,
            "joint_index": self.joint_index,
            "value": self.value,
        }


@dataclass(frozen=True)
class ArmMotorHealth:
    """Health fields for one arm motor from a LowState sample."""

    index: int
    name: str
    mode: int
    q: float
    temperature_sensors_c: Tuple[float, ...]
    temperature_c: float
    motorstate: int

    def to_dict(self) -> Dict[str, Any]:
        return {
            "index": self.index,
            "name": self.name,
            "mode": self.mode,
            "q": self.q,
            "temperature_c": self.temperature_c,
            "temperature_sensors_c": list(self.temperature_sensors_c),
            "motorstate": self.motorstate,
        }


@dataclass(frozen=True)
class ArmHealthSample:
    """Arm motor health parsed from one LowState message.

    ``captured_at`` is on the same clock as :class:`ArmHealthGuard` (normally
    ``time.monotonic()``).  ``observed_at`` is an optional wall-clock ISO
    string for JSON/human reports.
    """

    captured_at: float
    motors: Mapping[int, ArmMotorHealth]
    source: str = DEFAULT_TOPIC
    observed_at: Optional[str] = None

    def motor(self, index: int) -> Optional[ArmMotorHealth]:
        return self.motors.get(int(index))

    def to_dict(self) -> Dict[str, Any]:
        return {
            "captured_at": self.captured_at,
            "observed_at": self.observed_at,
            "source": self.source,
            "motors": [
                self.motors[index].to_dict() for index in sorted(self.motors)
            ],
        }


@dataclass(frozen=True)
class ArmSideHealth:
    """Per-side health summary for the left or right arm."""

    side: str
    healthy: bool
    motors: Tuple[ArmMotorHealth, ...]
    rest_deviation_rad: float
    rest_deviation_joint: Optional[str]
    rest_deviation_index: Optional[int]
    at_rest: bool
    max_temperature_c: Optional[float]
    max_temperature_joint: Optional[str]
    max_temperature_index: Optional[int]
    missing_joints: Tuple[int, ...]
    faults: Tuple[ArmHealthFault, ...]
    warnings: Tuple[str, ...]

    def to_dict(self) -> Dict[str, Any]:
        fault_indices = {fault.joint_index for fault in self.faults}
        motors = []
        for motor in self.motors:
            entry = motor.to_dict()
            entry["healthy"] = motor.index not in fault_indices
            motors.append(entry)
        return {
            "side": self.side,
            "healthy": self.healthy,
            "at_rest": self.at_rest,
            "rest_deviation_rad": self.rest_deviation_rad,
            "rest_deviation_joint": self.rest_deviation_joint,
            "rest_deviation_index": self.rest_deviation_index,
            "max_temperature_c": self.max_temperature_c,
            "max_temperature_joint": self.max_temperature_joint,
            "max_temperature_index": self.max_temperature_index,
            "missing_joints": list(self.missing_joints),
            "faults": [fault.to_dict() for fault in self.faults],
            "warnings": list(self.warnings),
            "motors": motors,
        }


@dataclass(frozen=True)
class ArmHealthStatus:
    """Health verdict for one sample (both arms)."""

    healthy: bool
    lowstate_available: bool
    faults: Tuple[ArmHealthFault, ...]
    warnings: Tuple[str, ...]
    thresholds: ArmHealthThresholds
    left: Optional[ArmSideHealth]
    right: Optional[ArmSideHealth]
    observed_at: Optional[str] = None
    error: Optional[str] = None

    @property
    def right_at_rest(self) -> bool:
        return bool(self.right is not None and self.right.at_rest)

    @property
    def right_rest_deviation_rad(self) -> Optional[float]:
        return self.right.rest_deviation_rad if self.right is not None else None

    @property
    def right_rest_deviation_joint(self) -> Optional[str]:
        return self.right.rest_deviation_joint if self.right is not None else None

    @property
    def right_rest_deviation_index(self) -> Optional[int]:
        return self.right.rest_deviation_index if self.right is not None else None

    @property
    def hold_watchdog_applicable(self) -> bool:
        """Whether the right arm is currently away from handover rest."""
        return self.right is not None and not self.right.at_rest

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema_version": 1,
            "healthy": self.healthy,
            "lowstate_available": self.lowstate_available,
            "observed_at": self.observed_at,
            "thresholds": self.thresholds.as_dict(),
            "faults": [fault.to_dict() for fault in self.faults],
            "warnings": list(self.warnings),
            "left": self.left.to_dict() if self.left is not None else None,
            "right": self.right.to_dict() if self.right is not None else None,
            "right_at_rest": self.right_at_rest,
            "right_rest_deviation_rad": self.right_rest_deviation_rad,
            "right_rest_deviation_joint": self.right_rest_deviation_joint,
            "right_rest_deviation_index": self.right_rest_deviation_index,
            "error": self.error,
        }


# ---------------------------------------------------------------------------
# LowState parsing
# ---------------------------------------------------------------------------


def _validate_joint_indices(
    joints: Sequence[int], *, allow_empty: bool = False
) -> Tuple[int, ...]:
    if isinstance(joints, (str, bytes)) or not isinstance(joints, Sequence):
        raise ArmHealthConfigError(f"joints must be a sequence of indices, got {joints!r}")
    result: List[int] = []
    for value in joints:
        if isinstance(value, bool) or not isinstance(value, int):
            try:
                value = int(value)
            except (TypeError, ValueError) as exc:
                raise ArmHealthConfigError(
                    f"joint index is not an integer: {value!r}"
                ) from exc
        if not (0 <= value < len(URDF_JOINT_NAMES)):
            raise ArmHealthConfigError(
                f"joint index {value} is outside 0..{len(URDF_JOINT_NAMES) - 1}"
            )
        if value not in result:
            result.append(value)
    if not result and not allow_empty:
        raise ArmHealthConfigError("joints must not be empty")
    return tuple(result)


def _entry_for_joint(msg: Any, index: int) -> Any:
    if hasattr(msg, "motor_state"):
        entries = msg.motor_state
    elif isinstance(msg, Mapping):
        if "motor_state" in msg:
            entries = msg["motor_state"]
        else:
            entries = msg
    elif isinstance(msg, (list, tuple)):
        entries = msg
    else:
        raise ArmHealthParseError(
            f"LowState-like object has no motor_state: {type(msg).__name__}"
        )

    name = URDF_JOINT_NAMES[index]
    if isinstance(entries, Mapping):
        for key in (index, str(index), name):
            if key in entries:
                return entries[key]
        raise ArmHealthParseError(
            f"motor_state mapping has no entry for arm motor {index} ({name})"
        )
    if isinstance(entries, (str, bytes)):
        raise ArmHealthParseError("motor_state must be a sequence or mapping, not text")
    try:
        length = len(entries)
    except TypeError as exc:
        raise ArmHealthParseError(
            f"motor_state is not indexable: {type(entries).__name__}"
        ) from exc
    if index >= length:
        raise ArmHealthParseError(
            f"motor_state has {length} entries, need index {index} ({name})"
        )
    try:
        return entries[index]
    except Exception as exc:  # noqa: BLE001 - ROS/numpy arrays can raise odd errors
        raise ArmHealthParseError(
            f"could not read motor_state[{index}] ({name}): {exc}"
        ) from exc


def _field(entry: Any, name: str, index: int) -> Any:
    if isinstance(entry, Mapping):
        if name in entry:
            return entry[name]
        raise ArmHealthParseError(
            f"motor {index} ({URDF_JOINT_NAMES[index]}) is missing field {name!r}"
        )
    try:
        return getattr(entry, name)
    except AttributeError as exc:
        raise ArmHealthParseError(
            f"motor {index} ({URDF_JOINT_NAMES[index]}) is missing field {name!r}"
        ) from exc


def _parse_temperature(entry: Any, index: int) -> Tuple[float, ...]:
    raw = _field(entry, "temperature", index)
    label = f"motor {index} ({URDF_JOINT_NAMES[index]}) temperature"
    if isinstance(raw, bool):
        raise ArmHealthParseError(f"{label} is not a number: {raw!r}")
    if isinstance(raw, (int, float)):
        return (_finite_number(raw, label, ArmHealthParseError),)
    try:
        values = tuple(raw)
    except TypeError as exc:
        raise ArmHealthParseError(f"{label} is not a sequence: {raw!r}") from exc
    if not values:
        raise ArmHealthParseError(f"{label} is empty: {raw!r}")
    return tuple(_float_value(value, label) for value in values)


def from_lowstate(
    msg: Any,
    *,
    joints: Sequence[int] = BOTH_ARMS,
    captured_at: Optional[float] = None,
    observed_at: Optional[str] = None,
    source: str = DEFAULT_TOPIC,
) -> ArmHealthSample:
    """Parse arm motor health from a ``unitree_hg`` LowState-like object.

    ``msg`` may be a real ``LowState`` message (or any object with a
    ``motor_state`` attribute), a mapping with a ``motor_state`` list (as
    produced by ``message_to_dict``), a plain sequence of motor entries, or a
    mapping keyed by motor index / joint name.  Each motor entry may be an
    object or a plain mapping with ``mode``, ``q``, ``temperature`` (2-element
    sequence or scalar) and ``motorstate``.

    Raised :class:`ArmHealthParseError` if any requested motor is missing or
    malformed; callers must treat that as no usable health data, never as
    healthy.
    """
    joint_indices = _validate_joint_indices(joints)
    timestamp = (
        time.monotonic()
        if captured_at is None
        else _finite_number(captured_at, "captured_at", ArmHealthError)
    )
    motors: Dict[int, ArmMotorHealth] = {}
    for index in joint_indices:
        entry = _entry_for_joint(msg, index)
        name = URDF_JOINT_NAMES[index]
        mode = _int_value(_field(entry, "mode", index), f"motor {index} ({name}) mode")
        q = _float_value(_field(entry, "q", index), f"motor {index} ({name}) q")
        motorstate = _int_value(
            _field(entry, "motorstate", index), f"motor {index} ({name}) motorstate"
        )
        sensors = _parse_temperature(entry, index)
        motors[index] = ArmMotorHealth(
            index=index,
            name=name,
            mode=mode,
            q=q,
            temperature_sensors_c=sensors,
            temperature_c=max(sensors),
            motorstate=motorstate,
        )
    return ArmHealthSample(
        captured_at=timestamp,
        motors=motors,
        source=str(source),
        observed_at=observed_at,
    )


def parse_lowstate(
    msg: Any,
    *,
    joints: Sequence[int] = BOTH_ARMS,
    captured_at: Optional[float] = None,
    observed_at: Optional[str] = None,
    source: str = DEFAULT_TOPIC,
) -> ArmHealthSample:
    """Alias for :func:`from_lowstate` (explicit verb form)."""
    return from_lowstate(
        msg,
        joints=joints,
        captured_at=captured_at,
        observed_at=observed_at,
        source=source,
    )


# ---------------------------------------------------------------------------
# Rest deviation
# ---------------------------------------------------------------------------


def rest_deviation(
    sample: ArmHealthSample,
    *,
    joints: Sequence[int] = RIGHT_ARM_JOINTS,
    rest_q: Optional[Mapping[int, float]] = None,
) -> Tuple[Optional[int], float]:
    """Worst absolute deviation from ``HANDOVER_REST_Q`` over ``joints``.

    Returns ``(worst_joint_index, worst_deviation_rad)``.  ``(None, 0.0)``
    means no requested joint was present in the sample.  Missing entries in
    ``rest_q`` are ignored so the helper also works for a 23-DoF subset.
    """
    rest = HANDOVER_REST_Q if rest_q is None else rest_q
    worst_index: Optional[int] = None
    worst = 0.0
    for index in joints:
        index = int(index)
        motor = sample.motors.get(index)
        if motor is None or index not in rest:
            continue
        deviation = abs(float(motor.q) - float(rest[index]))
        if not math.isfinite(deviation):
            raise ArmHealthParseError(
                f"motor {index} ({URDF_JOINT_NAMES[index]}) q or rest value is not finite"
            )
        if worst_index is None or deviation > worst:
            worst_index = index
            worst = deviation
    return worst_index, worst


def right_arm_rest_deviation(
    sample: ArmHealthSample,
    *,
    rest_q: Optional[Mapping[int, float]] = None,
) -> Tuple[Optional[int], float]:
    return rest_deviation(sample, joints=RIGHT_ARM_JOINTS, rest_q=rest_q)


def left_arm_rest_deviation(
    sample: ArmHealthSample,
    *,
    rest_q: Optional[Mapping[int, float]] = None,
) -> Tuple[Optional[int], float]:
    return rest_deviation(sample, joints=LEFT_ARM_JOINTS, rest_q=rest_q)


# ---------------------------------------------------------------------------
# Status
# ---------------------------------------------------------------------------


def _joint_name(index: Optional[int]) -> Optional[str]:
    if index is None:
        return None
    if 0 <= index < len(URDF_JOINT_NAMES):
        return URDF_JOINT_NAMES[index]
    return None


def _per_channel_temperature(
    motor: ArmMotorHealth, thresholds: ArmHealthThresholds
) -> Optional[Tuple[str, Optional[str], str]]:
    """Classify casing/winding temperatures when per-channel limits are on.

    Returns ``(status, detail, sensors_text)`` with status ``"stop"``,
    ``"warn"`` or ``"ok"``; returns ``None`` to fall back to the legacy
    single-threshold max check when per-channel limits are off or the sample
    does not carry two sensors.
    """
    if not thresholds.per_channel or len(motor.temperature_sensors_c) < 2:
        return None
    sensors = motor.temperature_sensors_c
    channels = (
        ("casing", sensors[0], thresholds.casing_stop_temperature_c,
         thresholds.casing_warn_temperature_c),
        ("winding", sensors[1], thresholds.winding_stop_temperature_c,
         thresholds.winding_warn_temperature_c),
    )
    stop_parts: List[str] = []
    warn_parts: List[str] = []
    for name, value, stop_limit, warn_limit in channels:
        value = float(value)
        if value >= float(stop_limit):
            stop_parts.append(
                f"{name} temperature {value:g} C >= {name} stop "
                f"{float(stop_limit):g} C"
            )
        elif value >= float(warn_limit):
            warn_parts.append(
                f"{name} temperature {value:g} C >= {name} warn "
                f"{float(warn_limit):g} C"
            )
    sensors_text = "/".join(f"{float(v):g}" for v in sensors)
    if stop_parts:
        return "stop", "; ".join(stop_parts), sensors_text
    if warn_parts:
        return "warn", "; ".join(warn_parts), sensors_text
    return "ok", None, sensors_text


def _side_health(
    side: str,
    joints: Sequence[int],
    sample: ArmHealthSample,
    thresholds: ArmHealthThresholds,
    rest_q: Mapping[int, float],
) -> ArmSideHealth:
    faults: List[ArmHealthFault] = []
    warnings: List[str] = []
    motors: List[ArmMotorHealth] = []
    missing: List[int] = []

    for index in joints:
        motor = sample.motors.get(index)
        if motor is None:
            missing.append(index)
            faults.append(
                ArmHealthFault(
                    kind="missing",
                    message=(
                        f"missing motor health for {URDF_JOINT_NAMES[index]} "
                        f"(index {index})"
                    ),
                    joint=URDF_JOINT_NAMES[index],
                    joint_index=index,
                )
            )
            continue
        motors.append(motor)
        # Re-validate the parsed values defensively for hand-built samples.
        try:
            q = _float_value(motor.q, f"motor {index} q")
            temp = _float_value(motor.temperature_c, f"motor {index} temperature")
            int(motor.mode)
            int(motor.motorstate)
        except ArmHealthParseError as exc:
            faults.append(
                ArmHealthFault(
                    kind="invalid",
                    message=str(exc),
                    joint=motor.name,
                    joint_index=index,
                )
            )
            continue
        del q  # only validated here; motion/rest checks use motor.q
        if int(motor.mode) != 1:
            faults.append(
                ArmHealthFault(
                    kind="mode",
                    message=(
                        f"{motor.name} (index {index}) mode={int(motor.mode)} "
                        "(expected 1: arm motor enabled)"
                    ),
                    joint=motor.name,
                    joint_index=index,
                    value=float(motor.mode),
                )
            )
        if int(motor.motorstate) != 0:
            faults.append(
                ArmHealthFault(
                    kind="motorstate",
                    message=(
                        f"{motor.name} (index {index}) motorstate="
                        f"{int(motor.motorstate)} (expected 0)"
                    ),
                    joint=motor.name,
                    joint_index=index,
                    value=float(motor.motorstate),
                )
            )
        channel = _per_channel_temperature(motor, thresholds)
        if channel is not None:
            status, detail, sensors_text = channel
            if status == "stop":
                faults.append(
                    ArmHealthFault(
                        kind="temperature",
                        message=(
                            f"{motor.name} (index {index}) {detail} "
                            f"(sensors {sensors_text})"
                        ),
                        joint=motor.name,
                        joint_index=index,
                        value=temp,
                    )
                )
            elif status == "warn":
                warnings.append(
                    f"{motor.name} (index {index}) {detail} "
                    f"(sensors {sensors_text})"
                )
        elif temp >= thresholds.stop_temperature_c:
            sensors = "/".join(f"{value:g}" for value in motor.temperature_sensors_c)
            faults.append(
                ArmHealthFault(
                    kind="temperature",
                    message=(
                        f"{motor.name} (index {index}) temperature {temp:g} C "
                        f"(sensors {sensors}) >= stop "
                        f"{thresholds.stop_temperature_c:g} C"
                    ),
                    joint=motor.name,
                    joint_index=index,
                    value=temp,
                )
            )
        elif temp >= thresholds.warn_temperature_c:
            warnings.append(
                f"{motor.name} (index {index}) temperature {temp:g} C >= warn "
                f"{thresholds.warn_temperature_c:g} C"
            )

    deviation_index, deviation = rest_deviation(
        sample, joints=joints, rest_q=rest_q
    )
    deviation_joint = _joint_name(deviation_index)
    at_rest = not missing and deviation <= thresholds.rest_tolerance_rad

    max_motor: Optional[ArmMotorHealth] = None
    for motor in motors:
        if max_motor is None or motor.temperature_c > max_motor.temperature_c:
            max_motor = motor

    return ArmSideHealth(
        side=side,
        healthy=not faults,
        motors=tuple(motors),
        rest_deviation_rad=float(deviation),
        rest_deviation_joint=deviation_joint,
        rest_deviation_index=deviation_index,
        at_rest=bool(at_rest),
        max_temperature_c=(max_motor.temperature_c if max_motor else None),
        max_temperature_joint=(max_motor.name if max_motor else None),
        max_temperature_index=(max_motor.index if max_motor else None),
        missing_joints=tuple(missing),
        faults=tuple(faults),
        warnings=tuple(warnings),
    )


def arm_health_status(
    sample: Any,
    *,
    thresholds: Optional[ArmHealthThresholds] = None,
    stop_temperature_c: Optional[float] = None,
    warn_temperature_c: Optional[float] = None,
    rest_tolerance_rad: Optional[float] = None,
    rest_q: Optional[Mapping[int, float]] = None,
) -> ArmHealthStatus:
    """Classify one sample into an :class:`ArmHealthStatus`.

    ``sample`` may be an :class:`ArmHealthSample`, a raw LowState-like object
    or mapping, or ``None`` when no state is available.  ``None`` (or an
    unparseable sample) yields ``healthy=False`` with a ``no_lowstate`` /
    ``lowstate`` fault.

    Either pass ``thresholds=`` or individual threshold arguments, not both.
    """
    overrides = {
        "stop_temperature_c": stop_temperature_c,
        "warn_temperature_c": warn_temperature_c,
        "rest_tolerance_rad": rest_tolerance_rad,
    }
    explicitly_set = {key for key, value in overrides.items() if value is not None}
    if thresholds is not None:
        if explicitly_set:
            raise ArmHealthConfigError(
                "pass either thresholds or individual threshold arguments, not both"
            )
        active = thresholds.validate()
    else:
        active = validate_thresholds(
            stop_temperature_c=(
                DEFAULT_STOP_TEMPERATURE_C
                if stop_temperature_c is None
                else stop_temperature_c
            ),
            warn_temperature_c=(
                DEFAULT_WARN_TEMPERATURE_C
                if warn_temperature_c is None
                else warn_temperature_c
            ),
            rest_tolerance_rad=(
                DEFAULT_REST_TOLERANCE_RAD
                if rest_tolerance_rad is None
                else rest_tolerance_rad
            ),
        )
    rest = HANDOVER_REST_Q if rest_q is None else rest_q

    if sample is None:
        fault = ArmHealthFault(
            kind="no_lowstate", message="no /lowstate sample available"
        )
        return ArmHealthStatus(
            healthy=False,
            lowstate_available=False,
            faults=(fault,),
            warnings=(),
            thresholds=active,
            left=None,
            right=None,
            observed_at=None,
            error=fault.message,
        )
    if not isinstance(sample, ArmHealthSample):
        try:
            sample = from_lowstate(sample, captured_at=time.monotonic())
        except ArmHealthError as exc:
            fault = ArmHealthFault(
                kind="lowstate", message=f"could not parse /lowstate: {exc}"
            )
            return ArmHealthStatus(
                healthy=False,
                lowstate_available=False,
                faults=(fault,),
                warnings=(),
                thresholds=active,
                left=None,
                right=None,
                observed_at=None,
                error=fault.message,
            )

    left = _side_health("left", LEFT_ARM_JOINTS, sample, active, rest)
    right = _side_health("right", RIGHT_ARM_JOINTS, sample, active, rest)
    faults = left.faults + right.faults
    warnings = left.warnings + right.warnings
    healthy = not faults
    error = (
        "; ".join(fault.message for fault in faults) if faults else None
    )
    return ArmHealthStatus(
        healthy=healthy,
        lowstate_available=True,
        faults=faults,
        warnings=warnings,
        thresholds=active,
        left=left,
        right=right,
        observed_at=sample.observed_at,
        error=error,
    )


# ---------------------------------------------------------------------------
# Guard
# ---------------------------------------------------------------------------


class ArmHealthGuard:
    """Observe arm health samples and raise immediate/sticky watchdog faults.

    Typical streaming use::

        guard = ArmHealthGuard()
        while running:
            guard.observe(sample)               # also checks mode/temp + hold
            guard.record_progress()             # after each completed motion step
            faults = guard.poll()               # stale / no-progress / absolute
            if faults:
                stop_motion(faults[0])

    Faults are sticky: once a fault is recorded, later healthy samples do not
    clear it.  Hold timers are cleared only by observing the right arm back
    within ``rest_tolerance_rad`` of ``HANDOVER_REST_Q``.  ``record_progress``
    resets only the no-progress timer; the absolute non-rest ceiling keeps
    running from the first observed non-rest sample.

    Time handling: ``observe(sample, now=None)`` uses ``sample.captured_at``
    when ``now`` is omitted (so parsed samples keep their own clock);
    ``poll``/``record_progress`` use the injected ``clock`` when ``now`` is
    omitted.  Pass explicit ``now`` values for deterministic tests.
    """

    def __init__(
        self,
        *,
        thresholds: Optional[ArmHealthThresholds] = None,
        stop_temperature_c: Optional[float] = None,
        warn_temperature_c: Optional[float] = None,
        hold_timeout_s: Optional[float] = None,
        absolute_timeout_s: Optional[float] = None,
        rest_tolerance_rad: Optional[float] = None,
        lowstate_timeout_s: Optional[float] = None,
        rest_q: Optional[Mapping[int, float]] = None,
        monitored_joints: Optional[Sequence[int]] = None,
        hold_joints: Optional[Sequence[int]] = None,
        clock: Callable[[], float] = time.monotonic,
        started_at: Optional[float] = None,
    ) -> None:
        base = ArmHealthThresholds() if thresholds is None else thresholds.validate()
        overrides = {
            "stop_temperature_c": stop_temperature_c,
            "warn_temperature_c": warn_temperature_c,
            "hold_timeout_s": hold_timeout_s,
            "absolute_timeout_s": absolute_timeout_s,
            "rest_tolerance_rad": rest_tolerance_rad,
            "lowstate_timeout_s": lowstate_timeout_s,
        }
        active_overrides = {k: v for k, v in overrides.items() if v is not None}
        if active_overrides:
            self.thresholds = validate_thresholds(
                **{**base.as_dict(), **active_overrides}
            )
        else:
            self.thresholds = base

        self.monitored_joints = _validate_joint_indices(
            BOTH_ARMS if monitored_joints is None else monitored_joints
        )
        self.hold_joints = _validate_joint_indices(
            RIGHT_ARM_JOINTS if hold_joints is None else hold_joints,
            allow_empty=True,
        )
        if not set(self.hold_joints).issubset(set(self.monitored_joints)):
            raise ArmHealthConfigError(
                "hold_joints must be a subset of monitored_joints; right-arm "
                f"hold joints {self.hold_joints} are not all monitored"
            )
        self.rest_q: Dict[int, float] = {
            int(index): _finite_number(value, f"rest_q[{index}]", ArmHealthError)
            for index, value in (HANDOVER_REST_Q if rest_q is None else rest_q).items()
        }
        if not callable(clock):
            raise ArmHealthConfigError("clock must be callable")
        self._clock = clock
        started = clock() if started_at is None else started_at
        self.started_at = _finite_number(started, "started_at", ArmHealthError)

        self.faults: List[ArmHealthFault] = []
        self.warnings: Tuple[str, ...] = ()
        self.last_sample_at: Optional[float] = None
        self.last_sample: Optional[ArmHealthSample] = None
        self._non_rest_since: Optional[float] = None
        self._last_progress_at: Optional[float] = None
        self._rest_deviation_rad: float = 0.0
        self._rest_deviation_index: Optional[int] = None

    # -- helpers -----------------------------------------------------------

    def _now(self, now: Optional[float]) -> float:
        value = self._clock() if now is None else now
        return _finite_number(value, "now", ArmHealthError)

    @property
    def fault(self) -> Optional[ArmHealthFault]:
        return self.faults[0] if self.faults else None

    @property
    def faulted(self) -> bool:
        return bool(self.faults)

    def _record(self, fault: ArmHealthFault) -> None:
        key = (fault.kind, fault.joint_index)
        for existing in self.faults:
            if (existing.kind, existing.joint_index) == key:
                return
        self.faults.append(fault)

    def _check_motor_faults(self, sample: ArmHealthSample, detected_at: float) -> None:
        thresholds = self.thresholds
        warnings: List[str] = []
        for index in self.monitored_joints:
            name = URDF_JOINT_NAMES[index]
            motor = sample.motors.get(index)
            if motor is None:
                self._record(
                    ArmHealthFault(
                        kind="missing",
                        message=f"missing motor health for {name} (index {index})",
                        joint=name,
                        joint_index=index,
                    )
                )
                continue
            try:
                mode = _int_value(motor.mode, f"motor {index} mode")
                motorstate = _int_value(
                    motor.motorstate, f"motor {index} motorstate"
                )
                temp = _float_value(
                    motor.temperature_c, f"motor {index} temperature"
                )
                _float_value(motor.q, f"motor {index} q")
            except ArmHealthParseError as exc:
                self._record(
                    ArmHealthFault(
                        kind="invalid",
                        message=str(exc),
                        joint=name,
                        joint_index=index,
                    )
                )
                continue
            if mode != 1:
                self._record(
                    ArmHealthFault(
                        kind="mode",
                        message=(
                            f"{name} (index {index}) mode={mode} "
                            "(expected 1: arm motor enabled)"
                        ),
                        joint=name,
                        joint_index=index,
                        value=float(mode),
                    )
                )
            if motorstate != 0:
                self._record(
                    ArmHealthFault(
                        kind="motorstate",
                        message=(
                            f"{name} (index {index}) motorstate={motorstate} "
                            "(expected 0)"
                        ),
                        joint=name,
                        joint_index=index,
                        value=float(motorstate),
                    )
                )
            channel = _per_channel_temperature(motor, thresholds)
            if channel is not None:
                status, detail, sensors_text = channel
                if status == "stop":
                    self._record(
                        ArmHealthFault(
                            kind="temperature",
                            message=(
                                f"{name} (index {index}) {detail} "
                                f"(sensors {sensors_text})"
                            ),
                            joint=name,
                            joint_index=index,
                            value=temp,
                        )
                    )
                elif status == "warn":
                    warnings.append(
                        f"{name} (index {index}) {detail} "
                        f"(sensors {sensors_text})"
                    )
            elif temp >= thresholds.stop_temperature_c:
                self._record(
                    ArmHealthFault(
                        kind="temperature",
                        message=(
                            f"{name} (index {index}) temperature {temp:g} C >= "
                            f"stop {thresholds.stop_temperature_c:g} C"
                        ),
                        joint=name,
                        joint_index=index,
                        value=temp,
                    )
                )
            elif temp >= thresholds.warn_temperature_c:
                warnings.append(
                    f"{name} (index {index}) temperature {temp:g} C >= warn "
                    f"{thresholds.warn_temperature_c:g} C"
                )
        self.warnings = tuple(warnings)
        del detected_at

    def _update_hold(self, sample: ArmHealthSample, now: float) -> None:
        if not self.hold_joints:
            self._clear_hold()
            return
        if any(index not in sample.motors for index in self.hold_joints):
            # Missing data is already a fault; do not guess rest or timers.
            return
        index, deviation = rest_deviation(
            sample, joints=self.hold_joints, rest_q=self.rest_q
        )
        self._rest_deviation_rad = float(deviation)
        self._rest_deviation_index = index
        if deviation <= self.thresholds.rest_tolerance_rad:
            self._clear_hold()
            return
        if self._non_rest_since is None or now < self._non_rest_since:
            self._non_rest_since = now
            self._last_progress_at = now
        self._check_hold(now)

    def _clear_hold(self) -> None:
        self._non_rest_since = None
        self._last_progress_at = None

    def _check_hold(self, now: float) -> None:
        if self._non_rest_since is None:
            return
        started = self._non_rest_since
        progress_at = self._last_progress_at if self._last_progress_at is not None else started
        non_rest_elapsed = max(0.0, now - started)
        no_progress_elapsed = max(0.0, now - progress_at)
        thresholds = self.thresholds
        joint_index = self._rest_deviation_index
        joint_name = _joint_name(joint_index)
        deviation = self._rest_deviation_rad

        if no_progress_elapsed >= thresholds.hold_timeout_s:
            self._record(
                ArmHealthFault(
                    kind="hold_no_progress",
                    message=(
                        f"right arm away from handover rest ({deviation:.3f} rad "
                        f"at {joint_name or 'right arm'}) for "
                        f"{non_rest_elapsed:.1f} s with no progress for "
                        f"{no_progress_elapsed:.1f} s (limit "
                        f"{thresholds.hold_timeout_s:g} s); call record_progress() "
                        "only after a completed motion step"
                    ),
                    joint=joint_name,
                    joint_index=joint_index,
                    value=no_progress_elapsed,
                )
            )
        if non_rest_elapsed >= thresholds.absolute_timeout_s:
            self._record(
                ArmHealthFault(
                    kind="hold_absolute",
                    message=(
                        f"right arm away from handover rest ({deviation:.3f} rad "
                        f"at {joint_name or 'right arm'}) for "
                        f"{non_rest_elapsed:.1f} s >= absolute ceiling "
                        f"{thresholds.absolute_timeout_s:g} s; return to handover "
                        "rest before diagnosing or continuing"
                    ),
                    joint=joint_name,
                    joint_index=joint_index,
                    value=non_rest_elapsed,
                )
            )

    # -- public API ---------------------------------------------------------

    def observe(
        self, sample: Any, now: Optional[float] = None
    ) -> Tuple[ArmHealthFault, ...]:
        """Observe a sample, check motor faults and update hold timers."""
        if not isinstance(sample, ArmHealthSample):
            observed_at = self._now(now)
            try:
                sample = from_lowstate(
                    sample, joints=self.monitored_joints, captured_at=observed_at
                )
            except ArmHealthError as exc:
                self._record(
                    ArmHealthFault(
                        kind="parse",
                        message=f"could not parse /lowstate: {exc}",
                    )
                )
                return tuple(self.faults)
        else:
            observed_at = (
                self._now(now)
                if now is not None
                else _finite_number(
                    sample.captured_at, "sample.captured_at", ArmHealthError
                )
            )

        self.last_sample_at = observed_at
        self.last_sample = sample
        self._check_motor_faults(sample, observed_at)
        self._update_hold(sample, observed_at)
        return tuple(self.faults)

    def record_progress(self, now: Optional[float] = None) -> None:
        """Reset the no-progress timer while the right arm is non-rest.

        The absolute non-rest ceiling is intentionally not reset.  Calling
        this while the arm is at rest (or before any non-rest sample) is a
        no-op.  Once a fault is recorded it stays on the guard.
        """
        if self._non_rest_since is None:
            return
        timestamp = self._now(now)
        self._last_progress_at = max(timestamp, self._non_rest_since)

    def poll(self, now: Optional[float] = None) -> Tuple[ArmHealthFault, ...]:
        """Check stale ``/lowstate`` and non-rest hold timers."""
        timestamp = self._now(now)
        limit = self.thresholds.lowstate_timeout_s
        if self.last_sample_at is None:
            elapsed = timestamp - self.started_at
            if elapsed > limit:
                self._record(
                    ArmHealthFault(
                        kind="stale",
                        message=(
                            f"no /lowstate observed within {limit:g} s "
                            f"(waited {elapsed:.2f} s)"
                        ),
                        value=elapsed,
                    )
                )
        else:
            elapsed = timestamp - self.last_sample_at
            if elapsed > limit:
                self._record(
                    ArmHealthFault(
                        kind="stale",
                        message=(
                            f"no /lowstate for {elapsed:.2f} s "
                            f"(limit {limit:g} s)"
                        ),
                        value=elapsed,
                    )
                )
        if self._non_rest_since is not None:
            self._check_hold(timestamp)
        return tuple(self.faults)

    def hold_state(self, now: Optional[float] = None) -> Dict[str, Any]:
        """Current hold timers and rest deviation (for diagnostics/tests)."""
        timestamp = self._now(now)
        non_rest = self._non_rest_since is not None
        non_rest_elapsed: Optional[float] = None
        no_progress_elapsed: Optional[float] = None
        if non_rest:
            non_rest_elapsed = max(0.0, timestamp - self._non_rest_since)
            if self._last_progress_at is not None:
                no_progress_elapsed = max(0.0, timestamp - self._last_progress_at)
        return {
            "non_rest": non_rest,
            "non_rest_since": self._non_rest_since,
            "non_rest_elapsed_s": non_rest_elapsed,
            "last_progress_at": self._last_progress_at,
            "no_progress_elapsed_s": no_progress_elapsed,
            "rest_deviation_rad": self._rest_deviation_rad,
            "rest_deviation_index": self._rest_deviation_index,
            "rest_deviation_joint": _joint_name(self._rest_deviation_index),
            "thresholds": self.thresholds.as_dict(),
        }
