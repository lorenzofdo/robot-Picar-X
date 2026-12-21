"""Avance supervisado contra una referencia plana; no es odometría ni D6 cerrado."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from datetime import datetime, timedelta
from enum import Enum
from math import isfinite

from robotica.contracts import ObservationQuality, SensorReader
from robotica.guarded_motion import ForwardMotionBackend
from robotica.sensor_ids import ULTRASONIC_FRONT


class SupervisedAdvanceOutcome(str, Enum):
    PRECHECK_BLOCKED = "PRECHECK_BLOCKED"
    TARGET_REACHED = "TARGET_REACHED"
    OBSTACLE_STOP = "OBSTACLE_STOP"
    SENSOR_BLOCKED = "SENSOR_BLOCKED"
    TIMEOUT = "TIMEOUT"
    ACTUATION_ERROR = "ACTUATION_ERROR"
    STOP_ERROR = "STOP_ERROR"


@dataclass(frozen=True)
class SupervisedAdvanceLimits:
    speed_fraction: float
    target_progress_cm: float
    minimum_obstacle_cm: float
    initial_clearance_margin_cm: float
    max_duration: timedelta
    poll_interval_s: float

    def __post_init__(self) -> None:
        numbers = (self.speed_fraction, self.target_progress_cm, self.minimum_obstacle_cm,
                   self.initial_clearance_margin_cm, self.poll_interval_s)
        if not all(isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value)) and value > 0 for value in numbers):
            raise ValueError("los límites deben ser números finitos positivos")
        if self.speed_fraction > 0.30 or not 10.0 <= self.target_progress_cm <= 20.0:
            raise ValueError("el ensayo admite como máximo 30 % y un objetivo entre 10 y 20 cm")
        if not isinstance(self.max_duration, timedelta) or not timedelta(0) < self.max_duration <= timedelta(seconds=4):
            raise ValueError("duración máxima debe estar entre 0 y 4 s")


@dataclass(frozen=True)
class SupervisedAdvanceResult:
    outcome: SupervisedAdvanceOutcome
    reason: str
    initial_distance_cm: float | None
    final_distance_cm: float | None
    estimated_progress_cm: float | None


def _distance(reader: SensorReader, now: datetime, *, previous_sequence: int | None) -> tuple[float, int] | None:
    observation = reader.read(ULTRASONIC_FRONT)
    # La lectura se crea dentro de esta función: puede ser unos milisegundos
    # posterior a ``now``. Se acepta únicamente dentro de la ventana de
    # antigüedad, igual que el pulso protegido; un salto grande sigue fallando.
    evaluation_now = now
    if observation.observed_at > now:
        if observation.observed_at - now > timedelta(seconds=1):
            return None
        evaluation_now = observation.observed_at
    if (observation.sensor_id != ULTRASONIC_FRONT or observation.unit != "cm" or
            observation.quality is not ObservationQuality.VALID or observation.value is None or
            not isfinite(float(observation.value)) or float(observation.value) <= 0 or
            not observation.is_fresh(max_age=timedelta(seconds=1), now=evaluation_now) or
            not isinstance(observation.sequence, int) or observation.sequence <= 0 or
            (previous_sequence is not None and observation.sequence <= previous_sequence)):
        return None
    return float(observation.value), observation.sequence


def execute_supervised_advance(
    *, reader: SensorReader, backend: ForwardMotionBackend, limits: SupervisedAdvanceLimits,
    now: Callable[[], datetime], monotonic: Callable[[], float], wait: Callable[[float], None],
) -> SupervisedAdvanceResult:
    """Avanza contra una referencia plana y solicita parada en toda salida.

    ``estimated_progress_cm`` es la reducción del rango ultrasónico, no una
    medida de odometría. La función no reanuda ni sustituye el interruptor humano.
    """
    initial = final = None
    try:
        initial_reading = _distance(reader, now(), previous_sequence=None)
        initial = initial_reading[0] if initial_reading is not None else None
        required = limits.minimum_obstacle_cm + limits.target_progress_cm + limits.initial_clearance_margin_cm
        if initial is None or initial <= required:
            return SupervisedAdvanceResult(SupervisedAdvanceOutcome.PRECHECK_BLOCKED, "INITIAL_REFERENCE_UNSAFE", initial, None, None)
        previous_sequence = initial_reading[1]
        start = monotonic()
        backend.drive_forward(limits.speed_fraction)
        while monotonic() - start < limits.max_duration.total_seconds():
            wait(limits.poll_interval_s)
            reading = _distance(reader, now(), previous_sequence=previous_sequence)
            if reading is None:
                return SupervisedAdvanceResult(SupervisedAdvanceOutcome.SENSOR_BLOCKED, "ULTRASONIC_INVALID", initial, None, None)
            final, previous_sequence = reading
            progress = initial - final
            if final <= limits.minimum_obstacle_cm:
                return SupervisedAdvanceResult(SupervisedAdvanceOutcome.OBSTACLE_STOP, "OBSTACLE_THRESHOLD", initial, final, progress)
            if progress >= limits.target_progress_cm:
                return SupervisedAdvanceResult(SupervisedAdvanceOutcome.TARGET_REACHED, "REFERENCE_PROGRESS_REACHED", initial, final, progress)
        return SupervisedAdvanceResult(SupervisedAdvanceOutcome.TIMEOUT, "MAX_DURATION", initial, final, None if final is None else initial - final)
    except Exception:
        return SupervisedAdvanceResult(SupervisedAdvanceOutcome.ACTUATION_ERROR, "ACTUATION_OR_SENSOR_ERROR", initial, final, None if initial is None or final is None else initial - final)
    finally:
        try:
            backend.stop()
        except Exception:
            return SupervisedAdvanceResult(SupervisedAdvanceOutcome.STOP_ERROR, "STOP_ERROR", initial, final, None if initial is None or final is None else initial - final)
