"""Brillo de una foto: detecta las fotos demasiado oscuras para que la IA decida.

A oscuras la cámara saca fotos casi negras y el modelo da una confianza baja: la
decisión ya era INCIDENCIA (nunca OK), pero el motivo no decía «está oscuro».
Este módulo mide el brillo medio (luminancia de 0 a 255) sobre una versión
reducida de la foto y la marca como oscura si queda por debajo de un umbral.

Solo lee el archivo: no abre la cámara ni mueve nada. Pillow se importa de forma
perezosa; si falta o la foto no se puede decodificar, ``measure_brightness``
devuelve None y quien llama sigue como antes (la comprobación no puede empeorar
la decisión: como mucho la convierte en INCIDENCIA con un motivo claro).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from os import PathLike

REASON_DARK_IMAGE = "IMAGEN_OSCURA"

# Luminancia media (0-255) por debajo de la cual la foto se considera oscura.
# Una foto normal de interior ronda 90-140; con la luz apagada, 0-20. Se ajusta
# en el robot con --umbral-oscuridad (0 desactiva la comprobación).
DEFAULT_DARK_THRESHOLD = 35.0
MAX_DARK_THRESHOLD = 128.0
_SAMPLE_SIZE = (64, 48)

DARK_WARNING = (
    "POCA LUZ: la cámara ve casi negro (brillo {mean:.0f}/255, mínimo {threshold:.0f}). "
    "La inspección dará INCIDENCIA por IMAGEN_OSCURA: encended la luz o acercad una lámpara"
)


@dataclass(frozen=True)
class BrightnessCheck:
    mean: float  # luminancia media 0-255
    threshold: float

    @property
    def is_dark(self) -> bool:
        return self.mean < self.threshold

    def warning(self) -> str | None:
        return DARK_WARNING.format(mean=self.mean, threshold=self.threshold) if self.is_dark else None


def validate_threshold(threshold: object) -> float:
    """Umbral válido en [0, 128]; 0 desactiva la comprobación. Otro valor lanza ValueError."""
    if isinstance(threshold, bool) or not isinstance(threshold, (int, float)):
        raise ValueError("el umbral de oscuridad debe ser un número")
    value = float(threshold)
    if not math.isfinite(value) or not 0.0 <= value <= MAX_DARK_THRESHOLD:
        raise ValueError(f"el umbral de oscuridad debe estar entre 0 y {MAX_DARK_THRESHOLD:.0f}")
    return value


def mean_luminance(path: str | PathLike[str]) -> float | None:
    """Luminancia media (0-255) de la foto, o None si no se puede calcular. No lanza."""
    try:
        from PIL import Image, ImageStat
    except ImportError:
        return None
    try:
        with Image.open(path) as image:
            gray = image.convert("L")
            gray.thumbnail(_SAMPLE_SIZE)
            value = float(ImageStat.Stat(gray).mean[0])
    except Exception:  # noqa: BLE001 - foto ilegible: no se opina sobre el brillo
        return None
    return value if math.isfinite(value) else None


def measure_brightness(path: str | PathLike[str],
                       threshold: float = DEFAULT_DARK_THRESHOLD) -> BrightnessCheck | None:
    """Mide la foto; None si la comprobación está desactivada (umbral 0) o no se puede medir."""
    limit = validate_threshold(threshold)
    if limit <= 0:
        return None
    mean = mean_luminance(path)
    return None if mean is None else BrightnessCheck(mean, limit)
