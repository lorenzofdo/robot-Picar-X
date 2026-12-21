"""Pulso diferencial de calibración supervisado; no esquiva obstáculos solo."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from datetime import timedelta
from enum import Enum
from math import isfinite
from typing import Protocol


class TurnBackend(Protocol):
    def drive_turn(self, direction: str, speed_fraction: float) -> None: ...

    def stop(self) -> None: ...


class SupervisedTurnOutcome(str, Enum):
    COMPLETED = "COMPLETED"
    ACTUATION_ERROR = "ACTUATION_ERROR"
    STOP_ERROR = "STOP_ERROR"


@dataclass(frozen=True)
class SupervisedTurnLimits:
    speed_fraction: float
    duration: timedelta

    def __post_init__(self) -> None:
        if (not isinstance(self.speed_fraction, (int, float)) or isinstance(self.speed_fraction, bool)
                or not isfinite(float(self.speed_fraction)) or not 0 < self.speed_fraction <= 0.15):
            raise ValueError("speed_fraction debe estar entre 0 y 0.15")
        if not isinstance(self.duration, timedelta) or not timedelta(0) < self.duration <= timedelta(seconds=1):
            raise ValueError("duration debe estar entre 0 y 1000 ms")


@dataclass(frozen=True)
class SupervisedTurnResult:
    outcome: SupervisedTurnOutcome
    reason: str
    direction: str


def execute_supervised_turn(
    *, backend: TurnBackend, direction: str, limits: SupervisedTurnLimits, wait: Callable[[float], None],
) -> SupervisedTurnResult:
    """Ejecuta un único pulso de giro y siempre solicita parada al terminar."""
    if direction not in {"LEFT", "RIGHT"}:
        raise ValueError("direction debe ser LEFT o RIGHT")
    try:
        backend.drive_turn(direction, limits.speed_fraction)
        wait(limits.duration.total_seconds())
        return SupervisedTurnResult(SupervisedTurnOutcome.COMPLETED, "PULSE_COMPLETED", direction)
    except Exception:
        return SupervisedTurnResult(SupervisedTurnOutcome.ACTUATION_ERROR, "ACTUATION_ERROR", direction)
    finally:
        try:
            backend.stop()
        except Exception:
            return SupervisedTurnResult(SupervisedTurnOutcome.STOP_ERROR, "STOP_ERROR", direction)

