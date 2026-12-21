"""Evidencia visual pura de movimiento entre dos fotogramas RGB.

No abre cámaras ni mueve el robot. Es una señal auxiliar: una escena uniforme
o con poca textura puede producir una conclusión dudosa.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

DEFAULT_STRIDE = 8
MAX_VERTICAL_SHIFT_PX = 12
STATIC_DIFFERENCE = 3.0
MOVING_DIFFERENCE = 8.0


@dataclass(frozen=True)
class Frame:
    """Fotograma RGB ya capturado, sin dependencia de PIL ni de cámara."""

    rgb: bytes
    width: int
    height: int

    def __post_init__(self) -> None:
        if self.width < 1 or self.height < 1:
            raise ValueError("el fotograma debe tener dimensiones positivas")
        if len(self.rgb) != self.width * self.height * 3:
            raise ValueError("el tamaño RGB no coincide con las dimensiones")


@dataclass(frozen=True)
class MovementEvidence:
    """Conclusión conservadora de comparación visual."""

    moving: bool | None
    confidence: float
    shift_px: int | None


def _pixel_luma(frame: Frame, x: int, y: int) -> int:
    offset = (y * frame.width + x) * 3
    return (frame.rgb[offset] + frame.rgb[offset + 1] + frame.rgb[offset + 2]) // 3


def _difference(before: Frame, after: Frame, shift: int = 0, stride: int = DEFAULT_STRIDE) -> float:
    total = count = 0
    start_y = max(0, -shift)
    end_y = min(before.height, after.height - shift)
    for y in range(start_y, end_y, stride):
        for x in range(0, before.width, stride):
            total += abs(_pixel_luma(before, x, y) - _pixel_luma(after, x, y + shift))
            count += 1
    return total / count if count else math.inf


def _best_shift(before: Frame, after: Frame) -> tuple[int, float]:
    limit = min(MAX_VERTICAL_SHIFT_PX, before.height // 4)
    candidates = range(-limit, limit + 1)
    return min(((shift, _difference(before, after, shift)) for shift in candidates), key=lambda item: item[1])


def assess_motion(before: Frame | None, after: Frame | None) -> MovementEvidence:
    """Estima cambio visual y desplazamiento vertical de la franja completa."""
    if before is None or after is None or (before.width, before.height) != (after.width, after.height):
        return MovementEvidence(None, 0.0, None)
    direct = _difference(before, after)
    shift, shifted = _best_shift(before, after)
    improvement = direct - shifted
    if direct <= STATIC_DIFFERENCE:
        return MovementEvidence(False, round(1 - direct / STATIC_DIFFERENCE, 3), 0)
    if improvement >= MOVING_DIFFERENCE or (abs(shift) >= 2 and shifted <= direct * 0.6):
        confidence = min(1.0, max(improvement, abs(shift)) / 32.0)
        return MovementEvidence(True, round(confidence, 3), shift)
    return MovementEvidence(None, round(min(1.0, direct / 32.0), 3), shift)
