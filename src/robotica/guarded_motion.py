"""Pulso de avance protegido, explícito y sin acoplarse al SDK de la HAT.

Este módulo une una lectura de ultrasonido con la regla lógica existente y un
puerto de actuación inyectado. No instancia ni importa ``robot_hat`` y no se
ejecuta al importar. Un resultado ``COMPLETED`` solo informa de que el pulso
software terminó y se solicitó ``stop()``; no acredita corte físico, watchdog,
inmovilidad ni autorización de una misión autónoma.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from datetime import datetime, timedelta
from enum import Enum
from math import isfinite
from typing import Protocol

from robotica.contracts import SensorReader
from robotica.safety import movement_allowed, ultrasonic_inputs_from_observation


class GuardedMotionOutcome(str, Enum):
    BLOCKED = "BLOCKED"
    COMPLETED = "COMPLETED"
    ERROR = "ERROR"


class ForwardMotionBackend(Protocol):
    """Puerto de movimiento explícito; la polaridad queda en su adaptador."""

    def drive_forward(self, speed_fraction: float) -> None:
        """Solicita avance; no se llama si la guardia bloquea."""

    def stop(self) -> None:
        """Solicita velocidad cero en todos los canales disponibles."""


@dataclass(frozen=True)
class GuardedMotionLimits:
    """Límites de software de un pulso, no garantías físicas certificadas."""

    max_speed_fraction: float
    max_duration: timedelta

    def __post_init__(self) -> None:
        if not _valid_fraction(self.max_speed_fraction):
            raise ValueError("max_speed_fraction debe estar en (0, 1]")
        if not isinstance(self.max_duration, timedelta) or self.max_duration <= timedelta(0):
            raise ValueError("max_duration debe ser un timedelta positivo")


@dataclass(frozen=True)
class GuardedMotionResult:
    outcome: GuardedMotionOutcome
    reason: str
    recorded_at: datetime


def _valid_fraction(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value)) and 0 < float(value) <= 1


def _result(outcome: GuardedMotionOutcome, reason: str, now: datetime) -> GuardedMotionResult:
    return GuardedMotionResult(outcome, reason, now)


def execute_guarded_forward_pulse(
    *,
    reader: SensorReader,
    backend: ForwardMotionBackend,
    limits: GuardedMotionLimits,
    speed_fraction: float,
    duration: timedelta,
    now: datetime,
    max_observation_age: timedelta,
    previous_ultrasonic_sequence: int | None,
    emergency_stop: bool,
    network_connected: bool,
    minimum_obstacle_cm: float,
    max_obstacle_age_s: float,
    wait: Callable[[float], None],
) -> GuardedMotionResult:
    """Ejecuta, como máximo, un pulso tras una guardia fail-closed.

    Toda salida intenta ``backend.stop()`` incluso cuando la lectura, la regla,
    el backend o la espera falla. Esta llamada no puede cubrir una muerte del
    proceso, un bloqueo del kernel o la pérdida de alimentación.
    """
    actuation_attempted = False
    try:
        if not callable(getattr(backend, "drive_forward", None)) or not callable(getattr(backend, "stop", None)):
            return _result(GuardedMotionOutcome.BLOCKED, "INVALID_BACKEND", now)
        if not isinstance(limits, GuardedMotionLimits):
            return _result(GuardedMotionOutcome.BLOCKED, "INVALID_LIMITS", now)
        if not _valid_fraction(speed_fraction) or not isinstance(duration, timedelta) or duration <= timedelta(0):
            return _result(GuardedMotionOutcome.BLOCKED, "INVALID_REQUEST", now)
        if speed_fraction > limits.max_speed_fraction or duration > limits.max_duration:
            return _result(GuardedMotionOutcome.BLOCKED, "LIMIT_EXCEEDED", now)
        if not callable(wait):
            return _result(GuardedMotionOutcome.BLOCKED, "INVALID_WAIT", now)

        observation = reader.read("ultrasonic_front")
        # ``now`` se captura antes de ``reader.read`` por la API original. En
        # hardware, la observación puede llevar unos milisegundos posteriores;
        # evaluarla contra aquella hora previa la convertiría falsamente en
        # futura. Solo se adelanta la referencia hasta la propia observación
        # dentro de la misma ventana de antigüedad; un salto grande conserva el
        # bloqueo fail-closed.
        evaluation_now = now
        if observation.observed_at > now:
            if observation.observed_at - now > max_observation_age:
                return _result(GuardedMotionOutcome.BLOCKED, "SAFETY_BLOCKED", now)
            evaluation_now = observation.observed_at
        obstacle_cm, obstacle_age_s = ultrasonic_inputs_from_observation(
            observation,
            now=evaluation_now,
            max_age=max_observation_age,
            previous_sequence=previous_ultrasonic_sequence,
        )
        allowed = movement_allowed(
            emergency_stop=emergency_stop,
            network_connected=network_connected,
            obstacle_cm=obstacle_cm,
            obstacle_age_s=obstacle_age_s,
            minimum_obstacle_cm=minimum_obstacle_cm,
            max_obstacle_age_s=max_obstacle_age_s,
        )
        if not allowed:
            return _result(GuardedMotionOutcome.BLOCKED, "SAFETY_BLOCKED", now)
        actuation_attempted = True
        backend.drive_forward(float(speed_fraction))
        wait(duration.total_seconds())
        result = _result(GuardedMotionOutcome.COMPLETED, "COMPLETED", now)
    except Exception:
        outcome = GuardedMotionOutcome.ERROR if actuation_attempted else GuardedMotionOutcome.BLOCKED
        reason = "ACTUATION_ERROR" if actuation_attempted else "SAFETY_BLOCKED_ERROR"
        result = _result(outcome, reason, now)
    finally:
        try:
            backend.stop()
        except Exception:
            return _result(GuardedMotionOutcome.ERROR, "STOP_ERROR", now)

    return result
