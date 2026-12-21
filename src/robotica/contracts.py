"""Contratos puros para la simulación de H2, sin SDK ni acceso a la HAT.

Estos tipos describen datos y solicitudes lógicas entre la futura misión y el
adaptador. No autorizan movimiento, no acreditan una parada física y no
implementan la caducidad física independiente pendiente de D5.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timedelta
from enum import Enum
import math
from typing import Protocol


class ObservationQuality(str, Enum):
    """Calidad declarada de una lectura; solo ``VALID`` aporta un valor usable."""

    VALID = "VALID"
    INVALID = "INVALID"
    UNKNOWN = "UNKNOWN"


class CommandOperation(str, Enum):
    """Operación lógica a la que corresponde un resultado."""

    REQUEST_ROUND = "REQUEST_ROUND"
    CANCEL_ROUND = "CANCEL_ROUND"
    STOP = "STOP"


class ControllerPhase(str, Enum):
    """Fases observables del controlador lógico simulado.

    No son estados de misión ni describen corte físico, inmovilidad o HAT.
    """

    IDLE = "IDLE"
    ACTIVE = "ACTIVE"
    INHIBITED = "INHIBITED"
    EXPIRED = "EXPIRED"
    STOPPED = "STOPPED"


def _require_text(name: str, value: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} debe ser texto no vacío")


def _require_aware_time(name: str, value: datetime) -> None:
    if not isinstance(value, datetime) or value.tzinfo is None or value.utcoffset() is None:
        raise ValueError(f"{name} debe incluir zona horaria")


def _finite_float(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if math.isfinite(number) else None


@dataclass(frozen=True)
class SensorObservation:
    """Lectura con procedencia temporal y calidad explícita.

    La validez de la unidad concreta y de los límites del sensor corresponde al
    lector/adaptador futuro. Una lectura no válida o desconocida no conserva un
    valor que otro módulo pueda interpretar como permiso de movimiento.
    """

    sensor_id: str
    value: float | None
    unit: str
    observed_at: datetime
    quality: ObservationQuality
    reason: str | None = None
    sequence: int = 0

    def __post_init__(self) -> None:
        _require_text("sensor_id", self.sensor_id)
        _require_text("unit", self.unit)
        _require_aware_time("observed_at", self.observed_at)
        if not isinstance(self.quality, ObservationQuality):
            raise ValueError("quality debe ser ObservationQuality")
        if isinstance(self.sequence, bool) or not isinstance(self.sequence, int) or self.sequence < 0:
            raise ValueError("sequence debe ser un entero no negativo")

        if self.quality is ObservationQuality.VALID:
            if _finite_float(self.value) is None:
                raise ValueError("una observación válida requiere un valor finito")
            if self.reason is not None:
                raise ValueError("una observación válida no lleva motivo de error")
        else:
            if self.value is not None:
                raise ValueError("una observación no válida no conserva un valor")
            _require_text("reason", self.reason or "")

    def is_fresh(self, *, max_age: timedelta, now: datetime) -> bool:
        """Indica si la observación válida no está caducada según un límite externo.

        Un reloj futuro, una calidad no válida o un límite no positivo bloquean la
        lectura. El límite no se fija aquí porque depende de ensayos reales.
        """
        _require_aware_time("now", now)
        if not isinstance(max_age, timedelta) or max_age <= timedelta(0):
            raise ValueError("max_age debe ser un timedelta positivo")
        age = now - self.observed_at
        return self.quality is ObservationQuality.VALID and timedelta(0) <= age <= max_age


@dataclass(frozen=True)
class RoundRequest:
    """Solicitud lógica de ronda con TTL; no contiene PWM ni velocidad.

    El controlador futuro inicia el temporizador cuando recibe la solicitud. El
    TTL es una caducidad lógica del mensaje, no la caducidad física de D5.
    """

    request_id: str
    route_version: str
    ttl: timedelta

    def __post_init__(self) -> None:
        _require_text("request_id", self.request_id)
        _require_text("route_version", self.route_version)
        if not isinstance(self.ttl, timedelta) or self.ttl <= timedelta(0):
            raise ValueError("ttl debe ser un timedelta positivo")


@dataclass(frozen=True)
class CommandResult:
    """Resultado observable de una solicitud lógica al futuro adaptador.

    ``correlation_id`` solo puede ser ``None`` para un STOP lógico global: una
    solicitud de parada no depende de que exista una ronda activa. Las demás
    operaciones conservan el identificador de la ronda a la que responden.
    """

    operation: CommandOperation
    correlation_id: str | None
    accepted: bool
    reason: str
    recorded_at: datetime

    def __post_init__(self) -> None:
        if not isinstance(self.operation, CommandOperation):
            raise ValueError("operation debe ser CommandOperation")
        if self.operation is CommandOperation.STOP:
            if self.correlation_id is not None:
                raise ValueError("STOP no lleva correlation_id")
        else:
            _require_text("correlation_id", self.correlation_id)
        if not isinstance(self.accepted, bool):
            raise ValueError("accepted debe ser booleano")
        if self.operation is CommandOperation.STOP and not self.accepted:
            raise ValueError("STOP lógico siempre se confirma")
        _require_text("reason", self.reason)
        _require_aware_time("recorded_at", self.recorded_at)


@dataclass(frozen=True)
class ControllerStatus:
    """Estado lógico observable del controlador, sin afirmar ningún hecho físico."""

    active_request_id: str | None
    logical_stop_requested: bool
    phase: ControllerPhase
    observed_at: datetime

    def __post_init__(self) -> None:
        if not isinstance(self.phase, ControllerPhase):
            raise ValueError("phase debe ser ControllerPhase")
        if self.phase is ControllerPhase.ACTIVE:
            _require_text("active_request_id", self.active_request_id)
        elif self.active_request_id is not None:
            raise ValueError("solo ACTIVE lleva active_request_id")
        if not isinstance(self.logical_stop_requested, bool):
            raise ValueError("logical_stop_requested debe ser booleano")
        if self.logical_stop_requested is not (self.phase is ControllerPhase.STOPPED):
            raise ValueError("logical_stop_requested debe coincidir con STOPPED")
        _require_aware_time("observed_at", self.observed_at)


class SensorReader(Protocol):
    """Fuente de observaciones; los simuladores y adaptadores futuros la implementan."""

    def read(self, sensor_id: str) -> SensorObservation:
        """Devuelve una observación explícita, incluso ante fallo."""


class RoundController(Protocol):
    """Puerto lógico hacia el control; no es una interfaz de hardware ni de parada física."""

    def request_round(self, request: RoundRequest) -> CommandResult:
        """Registra o rechaza una solicitud de ronda caducable correlacionada."""

    def cancel_round(self, *, request_id: str, reason: str) -> CommandResult:
        """Cancela una ronda de forma lógica y correlacionada."""

    def get_status(self) -> ControllerStatus:
        """Devuelve estado lógico; no acredita actuación inhibida ni inmovilidad."""

    def stop(self, *, reason: str | None = None) -> CommandResult:
        """Solicita STOP lógico global, idempotente y prioritario.

        La implementación futura devuelve una confirmación lógica incluso sin
        ronda activa. No acredita corte físico ni inmovilidad.
        """
