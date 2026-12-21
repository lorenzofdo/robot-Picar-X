"""Avance supervisado desde la terminal con parada por operador, obstáculo o tiempo.

La lógica no importa ``robot_hat``: recibe un lector de ultrasonido y un puerto
de movimiento inyectados. Cada ejecución termina llamando a ``backend.stop()``
(velocidad cero), también si falla el sensor o la actuación. Es una parada
lógica: si Python se congela o pierde la alimentación de control, la HAT puede
mantener la última orden. La parada física sigue siendo el interruptor de la
HAT, accesible para la persona que supervisa.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
from datetime import timedelta
from enum import Enum
from math import isfinite

from robotica.contracts import ObservationQuality, SensorReader
from robotica.guarded_motion import ForwardMotionBackend
from robotica.sensor_ids import ULTRASONIC_FRONT

MIN_SPEED_FRACTION = 0.20
MAX_SPEED_FRACTION = 0.30
MAX_DURATION = timedelta(seconds=15)
# Prueba de potencia para la rampa (--potencia-rampa): más potencia, como mucho 3 s por fase.
RAMP_SPEED_FRACTIONS = (0.40, 0.45, 0.50)
RAMP_MAX_DURATION = timedelta(seconds=3)
MAX_CONSECUTIVE_INVALID = 3
MAX_BLIND_S = 0.6


class TerminalDriveOutcome(str, Enum):
    OPERATOR_STOP = "OPERATOR_STOP"
    TIME_LIMIT = "TIME_LIMIT"
    OBSTACLE = "OBSTACLE"
    SENSOR_INVALID = "SENSOR_INVALID"
    BLOCKED_AT_START = "BLOCKED_AT_START"
    ACTUATION_ERROR = "ACTUATION_ERROR"
    STOP_ERROR = "STOP_ERROR"


@dataclass(frozen=True)
class TerminalDriveLimits:
    """Límites de software del ensayo; no son garantías físicas medidas."""

    speed_fraction: float
    max_duration: timedelta
    obstacle_cm: float
    poll_interval_s: float = 0.1
    max_consecutive_invalid: int = MAX_CONSECUTIVE_INVALID
    max_blind_s: float = MAX_BLIND_S
    ramp_test: bool = False  # prueba de potencia de rampa: 0,40-0,50 y máximo 3 s

    def __post_init__(self) -> None:
        if self.ramp_test is not False and self.ramp_test is not True:
            raise ValueError("ramp_test debe ser bool")
        if self.ramp_test:
            if self.speed_fraction not in RAMP_SPEED_FRACTIONS:
                raise ValueError(f"en la prueba de rampa speed_fraction debe ser una de {RAMP_SPEED_FRACTIONS}")
            if not isinstance(self.max_duration, timedelta) or self.max_duration > RAMP_MAX_DURATION:
                raise ValueError("en la prueba de rampa max_duration no puede pasar de 3 s")
        elif not _finite_number(self.speed_fraction) or not (
            MIN_SPEED_FRACTION <= self.speed_fraction <= MAX_SPEED_FRACTION
        ):
            raise ValueError(f"speed_fraction debe estar entre {MIN_SPEED_FRACTION} y {MAX_SPEED_FRACTION}")
        if not isinstance(self.max_duration, timedelta) or not timedelta(0) < self.max_duration <= MAX_DURATION:
            raise ValueError("max_duration debe estar entre 0 y 15 s")
        if not _finite_number(self.obstacle_cm) or self.obstacle_cm <= 0:
            raise ValueError("obstacle_cm debe ser positivo y finito")
        if not _finite_number(self.poll_interval_s) or not 0 < self.poll_interval_s <= 0.5:
            raise ValueError("poll_interval_s debe estar en (0, 0.5]")
        if isinstance(self.max_consecutive_invalid, bool) or not isinstance(self.max_consecutive_invalid, int):
            raise ValueError("max_consecutive_invalid debe ser entero")
        if self.max_consecutive_invalid < 1:
            raise ValueError("max_consecutive_invalid debe ser al menos 1")
        if not _finite_number(self.max_blind_s) or not 0 < self.max_blind_s <= 1.0:
            raise ValueError("max_blind_s debe estar en (0, 1]")


@dataclass(frozen=True)
class DistanceSample:
    elapsed_s: float
    distance_cm: float | None
    quality: str
    reason: str | None


@dataclass(frozen=True)
class TerminalDriveResult:
    outcome: TerminalDriveOutcome
    reason: str
    driven_s: float
    last_distance_cm: float | None


def execute_terminal_drive(
    *,
    reader: SensorReader,
    backend: ForwardMotionBackend,
    limits: TerminalDriveLimits,
    monotonic: Callable[[], float],
    wait: Callable[[float], None],
    stop_requested: Callable[[], bool],
    report: Callable[[DistanceSample], None],
) -> TerminalDriveResult:
    """Avanza hasta parada del operador, obstáculo, sensor inválido o tiempo; siempre para."""
    run = _DriveRun(reader, backend, limits, monotonic, wait, stop_requested, report)
    try:
        result = run.execute()
    except Exception:
        result = TerminalDriveResult(
            TerminalDriveOutcome.ACTUATION_ERROR, "ACTUATION_ERROR", run.driven_s(), run.last_distance_cm,
        )
    except BaseException:
        _stop_quietly(backend)
        raise
    try:
        backend.stop()
    except Exception:
        return replace(result, outcome=TerminalDriveOutcome.STOP_ERROR, reason="STOP_ERROR")
    return result


class _DriveRun:
    def __init__(self, reader, backend, limits, monotonic, wait, stop_requested, report) -> None:
        self._reader = reader
        self._backend = backend
        self._limits = limits
        self._monotonic = monotonic
        self._wait = wait
        self._stop_requested = stop_requested
        self._report = report
        self._drive_started: float | None = None
        self.last_distance_cm: float | None = None

    def driven_s(self) -> float:
        if self._drive_started is None:
            return 0.0
        return max(0.0, self._monotonic() - self._drive_started)

    def execute(self) -> TerminalDriveResult:
        first = self._sample()
        if self._stop_requested():
            return self._result(TerminalDriveOutcome.OPERATOR_STOP, "STOP_BEFORE_START")
        if first.distance_cm is None:
            return self._result(TerminalDriveOutcome.BLOCKED_AT_START, first.reason or "SENSOR_INVALID")
        if first.distance_cm <= self._limits.obstacle_cm:
            return self._result(TerminalDriveOutcome.BLOCKED_AT_START, "OBSTACLE_AT_START")
        self._drive_started = self._monotonic()
        self._backend.drive_forward(self._limits.speed_fraction)
        return self._supervise()

    def _supervise(self) -> TerminalDriveResult:
        invalid_streak = 0
        last_valid_s = 0.0
        max_s = self._limits.max_duration.total_seconds()
        while True:
            ended = self._ended(max_s)
            if ended is not None:
                return ended
            self._wait(self._limits.poll_interval_s)
            ended = self._ended(max_s)  # sin leer de nuevo tras vencer el tiempo
            if ended is not None:
                return ended
            sample = self._sample()
            if sample.distance_cm is None:
                invalid_streak += 1
                blind_s = sample.elapsed_s - last_valid_s
                if invalid_streak >= self._limits.max_consecutive_invalid or blind_s > self._limits.max_blind_s:
                    return self._result(TerminalDriveOutcome.SENSOR_INVALID, sample.reason or "SENSOR_INVALID")
                continue
            invalid_streak = 0
            last_valid_s = sample.elapsed_s
            if sample.distance_cm <= self._limits.obstacle_cm:
                return self._result(TerminalDriveOutcome.OBSTACLE, "OBSTACLE_WITHIN_THRESHOLD")

    def _ended(self, max_s: float) -> TerminalDriveResult | None:
        if self._stop_requested():
            return self._result(TerminalDriveOutcome.OPERATOR_STOP, "OPERATOR_STOP")
        if self.driven_s() >= max_s:
            return self._result(TerminalDriveOutcome.TIME_LIMIT, "MAX_DURATION")
        return None

    def _sample(self) -> DistanceSample:
        observation = self._reader.read(ULTRASONIC_FRONT)
        valid = observation.quality is ObservationQuality.VALID and observation.value is not None
        distance = float(observation.value) if valid else None
        if distance is not None:
            self.last_distance_cm = distance
        sample = DistanceSample(self.driven_s(), distance, observation.quality.value, observation.reason)
        self._report(sample)
        return sample

    def _result(self, outcome: TerminalDriveOutcome, reason: str) -> TerminalDriveResult:
        return TerminalDriveResult(outcome, reason, self.driven_s(), self.last_distance_cm)


def _stop_quietly(backend: ForwardMotionBackend) -> None:
    try:
        backend.stop()
    except Exception:
        pass


def _finite_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value))
