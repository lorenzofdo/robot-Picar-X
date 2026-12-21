"""Lectores de sensores simulados para H2, sin SDK, GPIO ni acceso a la HAT.

El módulo permite reproducir secuencias de lecturas durante pruebas de la
lógica. Sus resultados no prueban que haya un sensor conectado ni autorizan
movimiento alguno.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.sensor_ids import (
    GRAYSCALE_CENTER,
    GRAYSCALE_LEFT,
    GRAYSCALE_RIGHT,
    ULTRASONIC_FRONT,
)

_SENSOR_UNITS = {
    ULTRASONIC_FRONT: "cm",
    GRAYSCALE_LEFT: "normalized",
    GRAYSCALE_CENTER: "normalized",
    GRAYSCALE_RIGHT: "normalized",
}


@dataclass(frozen=True)
class SensorSample:
    """Entrada cruda y reproducible para un guion de simulación.

    ``sequence`` la aporta el guion deliberadamente: dos muestras con el mismo
    contador permiten probar cómo una política superior detecta una lectura
    congelada. Este lector no decide por sí mismo qué hacer ante ese caso.
    """

    value: float | None
    observed_at: datetime
    sequence: int
    quality: ObservationQuality = ObservationQuality.VALID
    reason: str | None = None
    unit: str | None = None


class ScriptedSensorReader:
    """Implementación determinista de ``SensorReader`` basada en guiones.

    Cada llamada consume la siguiente muestra del sensor solicitado. Si no hay
    una muestra disponible, devuelve una observación ``UNKNOWN`` explícita en
    lugar de inventar una lectura. El reloj inyectado solo se usa para esa
    respuesta de guion agotado, por lo que las pruebas no dependen del reloj
    del sistema.
    """

    def __init__(
        self,
        scripts: Mapping[str, Sequence[SensorSample]],
        *,
        clock: Callable[[], datetime],
    ) -> None:
        self._scripts = {sensor_id: tuple(samples) for sensor_id, samples in scripts.items()}
        self._positions = {sensor_id: 0 for sensor_id in self._scripts}
        self._clock = clock

    def read(self, sensor_id: str) -> SensorObservation:
        """Devuelve la siguiente observación normalizada para ``sensor_id``."""
        samples = self._scripts.get(sensor_id, ())
        position = self._positions.get(sensor_id, 0)
        if position >= len(samples):
            return SensorObservation(
                sensor_id=sensor_id,
                value=None,
                unit=_SENSOR_UNITS.get(sensor_id, "unknown"),
                observed_at=self._clock(),
                quality=ObservationQuality.UNKNOWN,
                reason="SCRIPT_EXHAUSTED",
                sequence=position,
            )

        self._positions[sensor_id] = position + 1
        return self._normalize(sensor_id, samples[position])

    @staticmethod
    def _normalize(sensor_id: str, sample: SensorSample) -> SensorObservation:
        unit = sample.unit or _SENSOR_UNITS.get(sensor_id, "unknown")
        if sample.value is None:
            quality = (
                ObservationQuality.UNKNOWN
                if sample.quality is ObservationQuality.UNKNOWN
                else ObservationQuality.INVALID
            )
            return SensorObservation(
                sensor_id=sensor_id,
                value=None,
                unit=unit,
                observed_at=sample.observed_at,
                quality=quality,
                reason=sample.reason or "ABSENT_READING",
                sequence=sample.sequence,
            )
        if sensor_id == ULTRASONIC_FRONT and sample.value <= 0:
            return SensorObservation(
                sensor_id=sensor_id,
                value=None,
                unit=unit,
                observed_at=sample.observed_at,
                quality=ObservationQuality.INVALID,
                reason=sample.reason or "NON_POSITIVE_DISTANCE",
                sequence=sample.sequence,
            )
        if sample.quality is ObservationQuality.VALID:
            return SensorObservation(
                sensor_id=sensor_id,
                value=sample.value,
                unit=unit,
                observed_at=sample.observed_at,
                quality=ObservationQuality.VALID,
                sequence=sample.sequence,
            )
        return SensorObservation(
            sensor_id=sensor_id,
            value=None,
            unit=unit,
            observed_at=sample.observed_at,
            quality=sample.quality,
            reason=sample.reason or "SCRIPTED_NON_VALID_READING",
            sequence=sample.sequence,
        )
