"""Puente de solo lectura entre el contrato H2 y un backend de sensores.

Este módulo no importa ``picarx``, ``robot_hat`` ni GPIO, y no crea PWM,
servos o motores. El backend concreto se inyecta explícitamente desde una
integración posterior, tras verificar el montaje, el SDK y las condiciones
físicas. Así el contrato se prueba sin una Raspberry.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass
from datetime import datetime
import math
from typing import Protocol

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.sensor_ids import SUPPORTED_SENSOR_IDS, ULTRASONIC_FRONT


def _require_text(name: str, value: object) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} debe ser texto no vacío")
    return value


def _is_aware(value: object) -> bool:
    return isinstance(value, datetime) and value.tzinfo is not None and value.utcoffset() is not None


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if math.isfinite(number) else None


@dataclass(frozen=True)
class SensorBinding:
    """Configuración declarativa de un canal físico ya identificado.

    ``physically_verified`` debe ser ``True`` solo después de comprobar en el
    robot qué cable y orientación pertenecen a ``backend_key``. Mientras sea
    falso, el lector ni siquiera llama al backend.
    """

    sensor_id: str
    backend_key: str
    unit: str
    physically_verified: bool = False

    def __post_init__(self) -> None:
        if self.sensor_id not in SUPPORTED_SENSOR_IDS:
            raise ValueError("sensor_id no está soportado")
        _require_text("backend_key", self.backend_key)
        _require_text("unit", self.unit)
        if not isinstance(self.physically_verified, bool):
            raise ValueError("physically_verified debe ser booleano")


@dataclass(frozen=True)
class RawSensorReading:
    """Lectura cruda del backend, con hora y secuencia originales."""

    value: object | None
    observed_at: datetime
    sequence: int


class ReadOnlySensorBackend(Protocol):
    """Backend inyectable que únicamente puede aportar una lectura."""

    def read(self, binding: SensorBinding) -> RawSensorReading | None:
        """Lee un canal configurado sin ordenar movimiento alguno."""


class ReadOnlyHardwareSensorReader:
    """Implementa ``SensorReader`` sin asumir SDK, pines ni orientación.

    Ningún error de configuración, ausencia de dato o fallo del backend se
    transforma en una medición favorable. La secuencia se conserva con la
    semántica del backend: solo permite detectar un flujo repetido si el
    backend aporta una secuencia con esa propiedad. En
    ``RobotHatV4ReadOnlyBackend`` cuenta llamadas locales, por lo que no
    demuestra que el sensor físico se haya congelado.
    """

    def __init__(
        self,
        backend: ReadOnlySensorBackend,
        bindings: Iterable[SensorBinding],
        *,
        clock: Callable[[], datetime],
    ) -> None:
        if not callable(getattr(backend, "read", None)):
            raise ValueError("backend debe exponer read(binding)")
        if not callable(clock):
            raise ValueError("clock debe ser invocable")
        configured: dict[str, SensorBinding] = {}
        for binding in bindings:
            if not isinstance(binding, SensorBinding):
                raise ValueError("bindings solo admite SensorBinding")
            if binding.sensor_id in configured:
                raise ValueError("no puede haber dos bindings para el mismo sensor")
            configured[binding.sensor_id] = binding
        self._backend = backend
        self._bindings = configured
        self._clock = clock

    def read(self, sensor_id: str) -> SensorObservation:
        """Devuelve una observación explícita y conservadora para ``sensor_id``."""
        binding = self._bindings.get(sensor_id)
        if sensor_id not in SUPPORTED_SENSOR_IDS or binding is None:
            return self._unknown(sensor_id, "unknown", "SENSOR_NOT_CONFIGURED")
        if not binding.physically_verified:
            return self._unknown(sensor_id, binding.unit, "PHYSICAL_CONFIGURATION_UNVERIFIED")
        try:
            raw = self._backend.read(binding)
        except Exception:
            return self._unknown(sensor_id, binding.unit, "BACKEND_READ_ERROR")
        if raw is None:
            return self._unknown(sensor_id, binding.unit, "NO_READING")
        return self._normalize(binding, raw)

    def _unknown(self, sensor_id: str, unit: str, reason: str) -> SensorObservation:
        return SensorObservation(sensor_id, None, unit, self._clock(), ObservationQuality.UNKNOWN, reason, 0)

    def _normalize(self, binding: SensorBinding, raw: object) -> SensorObservation:
        if not isinstance(raw, RawSensorReading):
            return self._invalid(binding, "MALFORMED_BACKEND_READING")
        if not _is_aware(raw.observed_at):
            return self._invalid(binding, "INVALID_TIMESTAMP")
        if isinstance(raw.sequence, bool) or not isinstance(raw.sequence, int) or raw.sequence < 0:
            return self._invalid(binding, "INVALID_SEQUENCE")
        value = _finite_number(raw.value)
        if value is None:
            return self._invalid(binding, "INVALID_VALUE")
        if binding.sensor_id == ULTRASONIC_FRONT and value <= 0:
            return self._invalid(binding, "NON_POSITIVE_DISTANCE")
        return SensorObservation(binding.sensor_id, value, binding.unit, raw.observed_at, ObservationQuality.VALID, sequence=raw.sequence)

    def _invalid(self, binding: SensorBinding, reason: str) -> SensorObservation:
        return SensorObservation(binding.sensor_id, None, binding.unit, self._clock(), ObservationQuality.INVALID, reason, 0)
