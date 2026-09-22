"""Thread-safe IMU attitude state and bounded body-posture compensation.

The Arduino owns MPU6050 sampling and estimation.  This module keeps only the
latest accepted roll/pitch sample and converts it into a deliberately small,
slew-limited correction for the shared gait/IK path.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
import threading
import time
from collections.abc import Mapping, Sequence
from numbers import Real


UINT32_MAX = 0xFFFFFFFF
UINT32_HALF_RANGE = 0x80000000
HARD_MAX_CORRECTION_DEG = 3.0
HARD_MAX_SLEW_DEG_S = 8.0


def _finite_number(value) -> float | None:
    if isinstance(value, bool) or not isinstance(value, Real):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def _uint32(value) -> int | None:
    if isinstance(value, bool) or not isinstance(value, int):
        return None
    return value if 0 <= value <= UINT32_MAX else None


def _is_newer_uint32(candidate: int, previous: int) -> bool:
    difference = (candidate - previous) & UINT32_MAX
    return 0 < difference < UINT32_HALF_RANGE


@dataclass(frozen=True)
class AttitudeSnapshot:
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    sequence: int | None = None
    sensor_millis: int | None = None
    received_at: float | None = None
    valid: bool = False
    age_sec: float = math.inf

    def is_fresh(self, max_age_sec: float) -> bool:
        return self.valid and self.age_sec <= max_age_sec


class AttitudeState:
    """Keep the latest valid, forward-moving uint32 IMU sample."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._snapshot = AttitudeSnapshot()

    def reset(self) -> None:
        """Forget sequence history after a confirmed Arduino reconnect."""
        with self._lock:
            self._snapshot = AttitudeSnapshot()

    def update(self, payload: Mapping, received_at: float | None = None) -> bool:
        if not isinstance(payload, Mapping):
            return False

        sequence = _uint32(payload.get("seq"))
        sensor_millis = _uint32(payload.get("millis"))
        roll_deg = _finite_number(payload.get("roll"))
        pitch_deg = _finite_number(payload.get("pitch"))
        valid = payload.get("valid", True)
        receive_time = time.monotonic() if received_at is None else _finite_number(received_at)
        if (sequence is None or sensor_millis is None or roll_deg is None
                or pitch_deg is None or not isinstance(valid, bool)
                or receive_time is None):
            return False

        with self._lock:
            previous = self._snapshot
            if (previous.sequence is not None
                    and not _is_newer_uint32(sequence, previous.sequence)):
                return False
            if (previous.received_at is not None
                    and receive_time < previous.received_at):
                return False
            self._snapshot = AttitudeSnapshot(
                roll_deg=roll_deg,
                pitch_deg=pitch_deg,
                sequence=sequence,
                sensor_millis=sensor_millis,
                received_at=receive_time,
                valid=valid,
                age_sec=0.0,
            )
        return True

    def accepts_invalid_duplicate(self, payload: Mapping) -> bool:
        """Recognize a well-formed stale diagnostic for the latest sample.

        Arduino may report a changed failure state before it has a new sensor
        sample. Such a record intentionally retains seq/millis and must keep
        the protocol watchdog alive without replacing the latest attitude.
        """
        if not isinstance(payload, Mapping) or payload.get("valid") is not False:
            return False
        sequence = _uint32(payload.get("seq"))
        sensor_millis = _uint32(payload.get("millis"))
        roll_deg = _finite_number(payload.get("roll"))
        pitch_deg = _finite_number(payload.get("pitch"))
        if (sequence is None or sensor_millis is None or roll_deg is None
                or pitch_deg is None):
            return False
        with self._lock:
            previous = self._snapshot
            return (previous.sequence == sequence
                    and previous.sensor_millis == sensor_millis)

    def snapshot(self, now: float | None = None) -> AttitudeSnapshot:
        current_time = time.monotonic() if now is None else _finite_number(now)
        if current_time is None:
            raise ValueError("snapshot now must be a finite monotonic time")
        with self._lock:
            value = self._snapshot
        age = (math.inf if value.received_at is None
               else max(0.0, current_time - value.received_at))
        return AttitudeSnapshot(
            roll_deg=value.roll_deg,
            pitch_deg=value.pitch_deg,
            sequence=value.sequence,
            sensor_millis=value.sensor_millis,
            received_at=value.received_at,
            valid=value.valid,
            age_sec=age,
        )


attitude_state = AttitudeState()


def _env_bool(name: str, default: bool) -> bool:
    value = os.getenv(name)
    if value is None:
        return default
    normalized = value.strip().lower()
    if normalized in ("1", "true", "yes", "on"):
        return True
    if normalized in ("0", "false", "no", "off"):
        return False
    raise ValueError(f"{name} must be true or false")


def _env_float(name: str, default: float) -> float:
    value = os.getenv(name)
    if value is None:
        return default
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


@dataclass(frozen=True)
class PostureConfig:
    enabled: bool = True
    roll_sign: float = 1.0
    pitch_sign: float = 1.0
    roll_gain: float = 0.5
    pitch_gain: float = 0.5
    deadband_deg: float = 0.75
    max_correction_deg: float = HARD_MAX_CORRECTION_DEG
    slew_deg_s: float = HARD_MAX_SLEW_DEG_S
    stale_timeout_sec: float = 0.2

    def __post_init__(self) -> None:
        values = (
            self.roll_sign, self.pitch_sign, self.roll_gain, self.pitch_gain,
            self.deadband_deg, self.max_correction_deg, self.slew_deg_s,
            self.stale_timeout_sec,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("posture configuration must be finite")
        if self.roll_sign not in (-1.0, 1.0) or self.pitch_sign not in (-1.0, 1.0):
            raise ValueError("posture axis signs must be +1 or -1")
        if self.roll_gain < 0.0 or self.pitch_gain < 0.0:
            raise ValueError("posture gains cannot be negative")
        if self.deadband_deg < 0.0:
            raise ValueError("posture deadband cannot be negative")
        if not 0.0 < self.max_correction_deg <= HARD_MAX_CORRECTION_DEG:
            raise ValueError("posture correction must be in (0, 3] degrees")
        if not 0.0 < self.slew_deg_s <= HARD_MAX_SLEW_DEG_S:
            raise ValueError("posture slew must be in (0, 8] degrees/second")
        if self.stale_timeout_sec <= 0.0:
            raise ValueError("posture stale timeout must be positive")

    @classmethod
    def from_env(cls) -> "PostureConfig":
        return cls(
            enabled=_env_bool("ARES_POSTURE_ENABLED", True),
            roll_sign=_env_float("ARES_POSTURE_ROLL_SIGN", 1.0),
            pitch_sign=_env_float("ARES_POSTURE_PITCH_SIGN", 1.0),
            roll_gain=_env_float("ARES_POSTURE_ROLL_GAIN", 0.5),
            pitch_gain=_env_float("ARES_POSTURE_PITCH_GAIN", 0.5),
            deadband_deg=_env_float("ARES_POSTURE_DEADBAND_DEG", 0.75),
            max_correction_deg=_env_float(
                "ARES_POSTURE_MAX_CORRECTION_DEG", HARD_MAX_CORRECTION_DEG),
            slew_deg_s=_env_float(
                "ARES_POSTURE_SLEW_DEG_S", HARD_MAX_SLEW_DEG_S),
            stale_timeout_sec=_env_float("ARES_POSTURE_STALE_SEC", 0.2),
        )


@dataclass(frozen=True)
class PostureCorrection:
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    state: str = "DISABLED"
    sample_age_sec: float = math.inf
    sequence: int | None = None

    def scaled(self, scale: float) -> "PostureCorrection":
        return PostureCorrection(
            roll_deg=self.roll_deg * scale,
            pitch_deg=self.pitch_deg * scale,
            state=self.state,
            sample_age_sec=self.sample_age_sec,
            sequence=self.sequence,
        )


POSTURE_DIAGNOSTIC_STATES = frozenset(
    ("DISABLED", "ACTIVE", "STALE", "INVALID", "DEGRADED")
)


@dataclass(frozen=True)
class PostureDiagnosticSnapshot:
    """One internally consistent view of the compensation actually applied."""

    enabled: bool = False
    state: str = "DISABLED"
    scale: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0


class PostureDiagnostics:
    """Thread-safe handoff from the gait worker to telemetry readers."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._snapshot = PostureDiagnosticSnapshot()

    def record(self, *, enabled: bool, state: str, scale: float,
               roll_deg: float, pitch_deg: float) -> None:
        numeric = tuple(_finite_number(value) for value in (
            scale, roll_deg, pitch_deg))
        if (not isinstance(enabled, bool) or state not in POSTURE_DIAGNOSTIC_STATES
                or any(value is None for value in numeric)):
            raise ValueError("invalid posture diagnostic snapshot")
        scale_value, roll_value, pitch_value = numeric
        if not 0.0 <= scale_value <= 1.0:
            raise ValueError("posture diagnostic scale must be in [0, 1]")
        if not enabled and (state != "DISABLED" or scale_value != 0.0
                            or roll_value != 0.0 or pitch_value != 0.0):
            raise ValueError("disabled posture diagnostics must be zero")
        if enabled and state == "DISABLED":
            raise ValueError("enabled posture diagnostics cannot be DISABLED")
        value = PostureDiagnosticSnapshot(
            enabled=enabled,
            state=state,
            scale=scale_value,
            roll_deg=roll_value,
            pitch_deg=pitch_value,
        )
        with self._lock:
            self._snapshot = value

    def snapshot(self) -> PostureDiagnosticSnapshot:
        with self._lock:
            return self._snapshot


posture_diagnostics = PostureDiagnostics()


def _deadband(value: float, width: float) -> float:
    magnitude = abs(value)
    if magnitude <= width:
        return 0.0
    return math.copysign(magnitude - width, value)


def _move_toward(current: float, target: float, maximum_delta: float) -> float:
    return current + max(-maximum_delta, min(maximum_delta, target - current))


class PostureCompensator:
    """Convert fresh attitude into bounded inverse body rotation."""

    def __init__(self, state: AttitudeState = attitude_state,
                 config: PostureConfig | None = None) -> None:
        self.state = state
        self.config = config if config is not None else PostureConfig.from_env()
        self._lock = threading.Lock()
        self._last_update_at: float | None = None
        self._roll_deg = 0.0
        self._pitch_deg = 0.0

    @property
    def enabled(self) -> bool:
        return self.config.enabled

    def next_correction(self, now: float | None = None) -> PostureCorrection:
        current_time = time.monotonic() if now is None else _finite_number(now)
        if current_time is None:
            raise ValueError("correction time must be finite")
        snapshot = self.state.snapshot(current_time)

        if not self.config.enabled:
            with self._lock:
                self._last_update_at = current_time
                self._roll_deg = self._pitch_deg = 0.0
            return PostureCorrection(sequence=snapshot.sequence)

        fresh = snapshot.is_fresh(self.config.stale_timeout_sec)
        if fresh:
            roll_target = _deadband(
                snapshot.roll_deg * self.config.roll_sign,
                self.config.deadband_deg,
            ) * self.config.roll_gain
            pitch_target = _deadband(
                snapshot.pitch_deg * self.config.pitch_sign,
                self.config.deadband_deg,
            ) * self.config.pitch_gain
            limit = self.config.max_correction_deg
            roll_target = max(-limit, min(limit, roll_target))
            pitch_target = max(-limit, min(limit, pitch_target))
            source_state = "ACTIVE"
        else:
            roll_target = pitch_target = 0.0
            source_state = "INVALID" if not snapshot.valid else "STALE"

        with self._lock:
            if self._last_update_at is None:
                delta_time = 0.0
            else:
                delta_time = max(0.0, current_time - self._last_update_at)
            maximum_delta = self.config.slew_deg_s * delta_time
            self._roll_deg = _move_toward(
                self._roll_deg, roll_target, maximum_delta)
            self._pitch_deg = _move_toward(
                self._pitch_deg, pitch_target, maximum_delta)
            self._last_update_at = current_time
            roll_deg = self._roll_deg
            pitch_deg = self._pitch_deg

        return PostureCorrection(
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            state=source_state,
            sample_age_sec=snapshot.age_sec,
            sequence=snapshot.sequence,
        )

    @staticmethod
    def apply(foot_positions: Sequence[Sequence[float]], leg_config: Sequence,
              correction: PostureCorrection) -> list[tuple[float, float, float]]:
        if len(foot_positions) != len(leg_config):
            raise ValueError("foot positions and leg configuration differ")
        if correction.roll_deg == 0.0 and correction.pitch_deg == 0.0:
            return [tuple(position) for position in foot_positions]

        roll = math.radians(correction.roll_deg)
        pitch = math.radians(correction.pitch_deg)
        cos_roll, sin_roll = math.cos(roll), math.sin(roll)
        cos_pitch, sin_pitch = math.cos(pitch), math.sin(pitch)

        # Body-to-world uses Ry(pitch) Rx(roll), so keeping nominal world foot
        # points fixed requires its inverse: Rx(-roll) Ry(-pitch).
        rotation = (
            (cos_pitch, 0.0, -sin_pitch),
            (sin_roll * sin_pitch, cos_roll, sin_roll * cos_pitch),
            (cos_roll * sin_pitch, -sin_roll, cos_roll * cos_pitch),
        )
        compensated = []
        for position, leg in zip(foot_positions, leg_config):
            if len(position) != 3 or len(leg) < 4:
                raise ValueError("invalid foot position or leg configuration")
            body_x, body_y = float(leg[2]), float(leg[3])
            absolute = (
                body_x + float(position[0]),
                body_y + float(position[1]),
                float(position[2]),
            )
            rotated = tuple(
                sum(rotation[row][column] * absolute[column]
                    for column in range(3))
                for row in range(3)
            )
            compensated.append((
                rotated[0] - body_x,
                rotated[1] - body_y,
                rotated[2],
            ))
        return compensated
