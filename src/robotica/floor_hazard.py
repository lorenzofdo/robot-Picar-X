"""Peligros del suelo: hueco/precipicio por escala de grises y suelo oscuro por imagen.

- ``CliffDetector``: STOP solo si los TRES canales caen por debajo de
  ``max(suelo_mínimo*0.5, mínimo absoluto)`` en al menos 2 lecturas seguidas. Una
  línea negra (1-2 canales) o una marca (valores altos) nunca disparan STOP. Si la
  calibración no separa suelo, línea/marca y hueco, el detector no se construye: el
  umbral se compara con el MÍNIMO medido de cada superficie (no con su media) y debe
  dejar un margen de al menos ``MIN_CLIFF_MARGIN`` (20 %) por debajo de ese mínimo.
  Es inmutable: ``update`` devuelve (nuevo detector, veredicto).
- ``floor_visual_verdict``: la imagen solo puede dar NONE o WARN (sombras, línea,
  poca luz); nunca STOP.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from enum import Enum
from typing import Sequence

from robotica.camera_grabber import Frame
from robotica.grayscale_calibration import GrayscaleCalibration
from robotica.image_brightness import DEFAULT_DARK_THRESHOLD, REASON_DARK_IMAGE

MIN_ABSOLUTE_HOLE_LEVEL = 80.0  # cuentas ADC: nada por encima de esto es un hueco
HOLE_FRACTION_OF_FLOOR_MIN = 0.5
MIN_CLIFF_MARGIN = 0.2  # el umbral debe quedar >= 20 % por debajo del mínimo de suelo, línea y marca
CONSECUTIVE_FOR_STOP = 2
DARK_PIXEL_LEVEL = 40.0  # luminancia 0-255 bajo la cual un píxel es "oscuro"
DARK_RATIO_WARN = 0.6
SAMPLE_STEP = 16  # un píxel de cada 16


class HazardLevel(str, Enum):
    NONE = "NONE"
    WARN = "WARN"
    STOP = "STOP"


@dataclass(frozen=True)
class HazardVerdict:
    level: HazardLevel
    reason: str = ""


VERDICT_NONE = HazardVerdict(HazardLevel.NONE, "")


class HazardCalibrationError(ValueError):
    """La calibración no permite distinguir suelo, línea/marca y hueco."""


def hole_threshold(floor_min: float, absolute_min: float = MIN_ABSOLUTE_HOLE_LEVEL,
                   fraction: float = HOLE_FRACTION_OF_FLOOR_MIN) -> float:
    return max(floor_min * fraction, absolute_min)


def _references(ch: object) -> list[tuple[str, float]]:
    """Mínimos medidos que deben quedar claramente por encima del umbral de hueco."""
    references = [("suelo", ch.floor.minimum), ("línea", ch.line.minimum)]  # type: ignore[attr-defined]
    if ch.mark is not None:  # type: ignore[attr-defined]
        references.append(("marca", ch.mark.minimum))  # type: ignore[attr-defined]
    return references


def _channel_thresholds(calibration: GrayscaleCalibration, absolute_min: float,
                        fraction: float = HOLE_FRACTION_OF_FLOOR_MIN) -> tuple[float, ...]:
    result = []
    for name, ch in zip(("izquierdo", "central", "derecho"), calibration.channels):
        limit = hole_threshold(ch.floor.minimum, absolute_min, fraction)
        for label, value in _references(ch):
            if value < limit * (1.0 + MIN_CLIFF_MARGIN):
                raise HazardCalibrationError(
                    f"canal {name} ({ch.channel}): {label} (mínimo medido {value:.0f}) no deja un margen "
                    f"del {MIN_CLIFF_MARGIN:.0%} sobre el umbral de hueco {limit:.0f}; "
                    f"no se puede separar de un precipicio")
        result.append(limit)
    return tuple(result)


def cliff_margins(calibration: GrayscaleCalibration, detector: "CliffDetector") -> tuple[float, ...]:
    """Margen por canal (fracción): mínimo medido de suelo/línea/marca sobre el umbral, menos 1."""
    return tuple(min(value for _, value in _references(ch)) / limit - 1.0
                 for ch, limit in zip(calibration.channels, detector.thresholds))


@dataclass(frozen=True)
class CliffDetector:
    thresholds: tuple[float, float, float]
    low_streak: int = 0
    required: int = CONSECUTIVE_FOR_STOP

    @classmethod
    def from_calibration(cls, calibration: GrayscaleCalibration,
                         absolute_min: float = MIN_ABSOLUTE_HOLE_LEVEL,
                         required: int = CONSECUTIVE_FOR_STOP,
                         fraction: float = HOLE_FRACTION_OF_FLOOR_MIN) -> "CliffDetector":
        if required < 1:
            raise HazardCalibrationError("required debe ser >= 1")
        if not 0 < fraction <= 1:
            raise HazardCalibrationError("fraction debe estar en (0, 1]")
        limits = _channel_thresholds(calibration, absolute_min, fraction)
        return cls((limits[0], limits[1], limits[2]), 0, required)

    def update(self, readings: Sequence[float | None]) -> tuple["CliffDetector", HazardVerdict]:
        """readings = (izquierdo, central, derecho). Devuelve (detector nuevo, veredicto)."""
        valid = (len(readings) == 3 and all(
            isinstance(r, (int, float)) and not isinstance(r, bool) and math.isfinite(r) for r in readings))
        if not valid:
            return replace(self, low_streak=0), HazardVerdict(HazardLevel.WARN, "lectura de grises inválida")
        if not all(r < t for r, t in zip(readings, self.thresholds)):
            return replace(self, low_streak=0), VERDICT_NONE
        streak = self.low_streak + 1
        nxt = replace(self, low_streak=streak)
        if streak >= self.required:
            return nxt, HazardVerdict(HazardLevel.STOP, "CLIFF_DETECTED: los 3 canales sin suelo")
        return nxt, HazardVerdict(HazardLevel.WARN, "posible hueco: 3 canales bajos, falta confirmar")


def _luma_samples(frame: Frame, step: int = SAMPLE_STEP) -> list[float]:
    data = frame.rgb
    return [(299 * data[o] + 587 * data[o + 1] + 114 * data[o + 2]) / 1000.0
            for o in range(0, len(data) - 2, 3 * step)]


def frame_brightness(frame: Frame) -> float:
    """Luminancia media 0-255 (muestreada)."""
    samples = _luma_samples(frame)
    return math.fsum(samples) / len(samples)


def dark_floor_ratio(frame: Frame, dark_level: float = DARK_PIXEL_LEVEL) -> float:
    """Fracción (0..1) de píxeles muestreados con luminancia por debajo de ``dark_level``."""
    samples = _luma_samples(frame)
    return sum(1 for s in samples if s < dark_level) / len(samples)


def floor_visual_verdict(frame: Frame, dark_threshold: float = DEFAULT_DARK_THRESHOLD,
                         warn_ratio: float = DARK_RATIO_WARN) -> HazardVerdict:
    """Como mucho WARN: la imagen sola no basta para declarar un precipicio."""
    if frame_brightness(frame) < dark_threshold:
        return HazardVerdict(HazardLevel.WARN, REASON_DARK_IMAGE)
    ratio = dark_floor_ratio(frame)
    if ratio >= warn_ratio:
        return HazardVerdict(HazardLevel.WARN, f"suelo oscuro ({ratio:.0%}): sombra, línea o poca luz")
    return VERDICT_NONE
