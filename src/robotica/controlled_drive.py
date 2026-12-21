"""Ensayo de avance con parada solicitada desde otra terminal y watchdog."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from datetime import timedelta
from enum import Enum
from math import isfinite

from robotica.guarded_motion import ForwardMotionBackend


class ControlledDriveOutcome(str, Enum):
    OPERATOR_STOP = "OPERATOR_STOP"
    WATCHDOG_STOP = "WATCHDOG_STOP"
    ACTUATION_ERROR = "ACTUATION_ERROR"
    STOP_ERROR = "STOP_ERROR"


@dataclass(frozen=True)
class ControlledDriveLimits:
    speed_fraction: float
    max_duration: timedelta
    poll_interval_s: float

    def __post_init__(self) -> None:
        values = (self.speed_fraction, self.poll_interval_s)
        if not all(isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value)) and value > 0 for value in values):
            raise ValueError("speed_fraction y poll_interval_s deben ser positivos y finitos")
        if self.speed_fraction > 0.15:
            raise ValueError("speed_fraction no puede superar 0.15")
        if not isinstance(self.max_duration, timedelta) or not timedelta(0) < self.max_duration <= timedelta(seconds=5):
            raise ValueError("max_duration debe estar entre 0 y 5 s")


@dataclass(frozen=True)
class ControlledDriveResult:
    outcome: ControlledDriveOutcome
    reason: str


def execute_controlled_drive(
    *, backend: ForwardMotionBackend, limits: ControlledDriveLimits,
    monotonic: Callable[[], float], wait: Callable[[float], None], stop_requested: Callable[[], bool],
) -> ControlledDriveResult:
    """Avanza solo hasta una orden de parada o el watchdog; siempre llama a stop."""
    try:
        start = monotonic()
        backend.drive_forward(limits.speed_fraction)
        while monotonic() - start < limits.max_duration.total_seconds():
            if stop_requested():
                return ControlledDriveResult(ControlledDriveOutcome.OPERATOR_STOP, "STOP_REQUEST_FILE")
            wait(limits.poll_interval_s)
        return ControlledDriveResult(ControlledDriveOutcome.WATCHDOG_STOP, "MAX_DURATION")
    except Exception:
        return ControlledDriveResult(ControlledDriveOutcome.ACTUATION_ERROR, "ACTUATION_ERROR")
    finally:
        try:
            backend.stop()
        except Exception:
            return ControlledDriveResult(ControlledDriveOutcome.STOP_ERROR, "STOP_ERROR")

