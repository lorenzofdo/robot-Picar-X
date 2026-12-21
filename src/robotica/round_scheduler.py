"""Decide si una ronda programada puede proponerse; no inicia motores."""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime


@dataclass(frozen=True)
class RoundSchedule:
    hour: int
    minute: int
    weekdays: tuple[int, ...]


@dataclass(frozen=True)
class StartDecision:
    should_start: bool
    reason: str


def should_start(schedule: RoundSchedule, now: datetime, *, preflight_ok: bool,
                 battery_ok: bool, operator_present: bool) -> StartDecision:
    """Solo acepta la franja exacta y todas las condiciones de seguridad."""
    if not (0 <= schedule.hour < 24 and 0 <= schedule.minute < 60):
        raise ValueError("hora de ronda inválida")
    if not preflight_ok:
        return StartDecision(False, "PREFLIGHT_FAILED")
    if not battery_ok:
        return StartDecision(False, "BATTERY_UNSAFE")
    if not operator_present:
        return StartDecision(False, "OPERATOR_REQUIRED")
    due = now.weekday() in schedule.weekdays and (now.hour, now.minute) == (schedule.hour, schedule.minute)
    return StartDecision(due, "SCHEDULE_DUE" if due else "OUTSIDE_SCHEDULE")
