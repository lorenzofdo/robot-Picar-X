"""Contrato de actuación de banco para H2, completamente simulado.

Este módulo no importa controladores, SDK, GPIO ni ejecuta E/S.  Sirve para
probar el protocolo de autorización y parada antes de que exista una prueba
física aprobada; sus límites son parámetros de una simulación, no límites de
seguridad certificados para el robot.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from datetime import datetime, timedelta
from enum import Enum
from math import isfinite


class ActuationDirection(str, Enum):
    """Único sentido expuesto por la solicitud simulada."""

    FORWARD = "FORWARD"


class BankActuationPhase(str, Enum):
    """Estados lógicos del simulador, no del hardware."""

    INHIBITED = "INHIBITED"
    READY_FOR_SIMULATION = "READY_FOR_SIMULATION"
    ACTIVE_SIMULATION = "ACTIVE_SIMULATION"
    STOPPED = "STOPPED"


class BankActuationOperation(str, Enum):
    ENABLE_SIMULATION = "ENABLE_SIMULATION"
    REQUEST_MOTION = "REQUEST_MOTION"
    EXPIRE = "EXPIRE"
    STOP = "STOP"


def _require_text(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} debe ser texto no vacío")
    return value


def _require_positive_duration(value: object, name: str) -> timedelta:
    if not isinstance(value, timedelta) or value <= timedelta(0):
        raise ValueError(f"{name} debe ser timedelta positivo")
    return value


def _require_speed(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} debe ser numérico finito")
    numeric = float(value)
    if not isfinite(numeric) or not 0 < numeric <= 1:
        raise ValueError(f"{name} debe estar en (0, 1]")
    return numeric


def _require_aware(value: object, name: str) -> datetime:
    if not isinstance(value, datetime) or value.tzinfo is None or value.utcoffset() is None:
        raise ValueError(f"{name} debe tener zona horaria")
    return value


@dataclass(frozen=True)
class BankActuationLimits:
    """Límites elegidos por la prueba simulada que usa esta instancia."""

    max_speed_fraction: float
    max_duration: timedelta

    def __post_init__(self) -> None:
        object.__setattr__(self, "max_speed_fraction", _require_speed(self.max_speed_fraction, "max_speed_fraction"))
        _require_positive_duration(self.max_duration, "max_duration")


@dataclass(frozen=True)
class BankMotionRequest:
    """Solicitud declarativa: nunca acciona un motor desde este módulo."""

    request_id: str
    direction: ActuationDirection
    speed_fraction: float
    duration: timedelta

    def __post_init__(self) -> None:
        _require_text(self.request_id, "request_id")
        if not isinstance(self.direction, ActuationDirection):
            raise ValueError("direction debe ser ActuationDirection")
        object.__setattr__(self, "speed_fraction", _require_speed(self.speed_fraction, "speed_fraction"))
        _require_positive_duration(self.duration, "duration")


@dataclass(frozen=True)
class BankActuationEvent:
    operation: BankActuationOperation
    request_id: str | None
    accepted: bool
    reason: str
    recorded_at: datetime
    already_stopped: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.operation, BankActuationOperation):
            raise ValueError("operation debe ser BankActuationOperation")
        if self.request_id is not None:
            _require_text(self.request_id, "request_id")
        if not isinstance(self.accepted, bool) or not isinstance(self.already_stopped, bool):
            raise ValueError("accepted y already_stopped deben ser booleanos")
        _require_text(self.reason, "reason")
        _require_aware(self.recorded_at, "recorded_at")


@dataclass(frozen=True)
class BankActuationStatus:
    phase: BankActuationPhase
    active_request: BankMotionRequest | None
    observed_at: datetime

    def __post_init__(self) -> None:
        if not isinstance(self.phase, BankActuationPhase):
            raise ValueError("phase debe ser BankActuationPhase")
        if self.phase is BankActuationPhase.ACTIVE_SIMULATION and self.active_request is None:
            raise ValueError("ACTIVE_SIMULATION requiere solicitud activa")
        if self.phase is not BankActuationPhase.ACTIVE_SIMULATION and self.active_request is not None:
            raise ValueError("solo ACTIVE_SIMULATION puede tener solicitud activa")
        _require_aware(self.observed_at, "observed_at")


class SimulatedBankActuator:
    """Máquina de estados de banco; deliberadamente incapaz de actuar hardware."""

    def __init__(self, *, limits: BankActuationLimits, clock: Callable[[], datetime]) -> None:
        if not isinstance(limits, BankActuationLimits):
            raise ValueError("limits debe ser BankActuationLimits")
        if not callable(clock):
            raise ValueError("clock debe ser invocable")
        self._limits = limits
        self._clock = clock
        self._phase = BankActuationPhase.INHIBITED
        self._active_request: BankMotionRequest | None = None
        self._active_started_at: datetime | None = None
        self._active_until: datetime | None = None
        self._history: list[BankActuationEvent] = []
        self._now()

    @property
    def history(self) -> tuple[BankActuationEvent, ...]:
        """Instantánea inmutable del registro lógico."""
        return tuple(self._history)

    def get_status(self) -> BankActuationStatus:
        now = self._now()
        self._expire_active_motion(now)
        return BankActuationStatus(self._phase, self._active_request, now)

    def enable_for_simulation(self, *, reason: str) -> BankActuationEvent:
        """Autoriza solo la transición lógica a simulación, nunca hardware."""
        _require_text(reason, "reason")
        now = self._now()
        if self._phase is BankActuationPhase.STOPPED:
            return self._record(BankActuationOperation.ENABLE_SIMULATION, None, False, "STOPPED", now)
        if self._phase is not BankActuationPhase.INHIBITED:
            return self._record(BankActuationOperation.ENABLE_SIMULATION, None, False, "SIMULATION_ALREADY_ENABLED", now)
        self._phase = BankActuationPhase.READY_FOR_SIMULATION
        return self._record(BankActuationOperation.ENABLE_SIMULATION, None, True, reason, now)

    def request_motion(self, request: BankMotionRequest) -> BankActuationEvent:
        if not isinstance(request, BankMotionRequest):
            raise ValueError("request debe ser BankMotionRequest")
        now = self._now()
        self._expire_active_motion(now)
        if self._phase is BankActuationPhase.STOPPED:
            return self._record(BankActuationOperation.REQUEST_MOTION, request.request_id, False, "STOPPED", now)
        if self._phase is BankActuationPhase.INHIBITED:
            return self._record(BankActuationOperation.REQUEST_MOTION, request.request_id, False, "INHIBITED", now)
        if self._phase is BankActuationPhase.ACTIVE_SIMULATION:
            return self._record(BankActuationOperation.REQUEST_MOTION, request.request_id, False, "MOTION_ACTIVE", now)
        if request.speed_fraction > self._limits.max_speed_fraction:
            return self._record(BankActuationOperation.REQUEST_MOTION, request.request_id, False, "SPEED_LIMIT_EXCEEDED", now)
        if request.duration > self._limits.max_duration:
            return self._record(BankActuationOperation.REQUEST_MOTION, request.request_id, False, "DURATION_LIMIT_EXCEEDED", now)
        self._active_request = request
        self._active_started_at = now
        self._active_until = now + request.duration
        self._phase = BankActuationPhase.ACTIVE_SIMULATION
        return self._record(BankActuationOperation.REQUEST_MOTION, request.request_id, True, "SIMULATED", now)

    def stop(self, *, reason: str = "STOP_REQUESTED") -> BankActuationEvent:
        """Enclava STOP antes de validar o registrar datos que puedan fallar."""
        already_stopped = self._phase is BankActuationPhase.STOPPED
        self._active_request = None
        self._active_started_at = None
        self._active_until = None
        self._phase = BankActuationPhase.STOPPED
        _require_text(reason, "reason")
        now = self._now()
        return self._record(BankActuationOperation.STOP, None, True, reason, now, already_stopped)

    def _expire_active_motion(self, now: datetime) -> None:
        if self._phase is not BankActuationPhase.ACTIVE_SIMULATION:
            return
        if self._active_request is None or self._active_started_at is None or self._active_until is None:
            raise RuntimeError("ACTIVE_SIMULATION sin vencimiento")
        clock_rolled_back = now < self._active_started_at
        if not clock_rolled_back and now < self._active_until:
            return
        request_id = self._active_request.request_id
        self._active_request = None
        self._active_started_at = None
        self._active_until = None
        self._phase = BankActuationPhase.READY_FOR_SIMULATION
        reason = "CLOCK_ROLLBACK" if clock_rolled_back else "DURATION_EXPIRED"
        self._record(BankActuationOperation.EXPIRE, request_id, False, reason, now)

    def _now(self) -> datetime:
        return _require_aware(self._clock(), "clock")

    def _record(
        self,
        operation: BankActuationOperation,
        request_id: str | None,
        accepted: bool,
        reason: str,
        recorded_at: datetime,
        already_stopped: bool = False,
    ) -> BankActuationEvent:
        event = BankActuationEvent(operation, request_id, accepted, reason, recorded_at, already_stopped)
        self._history.append(event)
        return event
