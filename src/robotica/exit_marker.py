"""Detector ligero de un marcador cuadrado de salida, sin dependencias externas."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class ExitMarkerObservation:
    visible: bool
    relative_angle_deg: float | None
    distance_cm: float | None
    bounds: tuple[int, int, int, int] | None
    reason: str | None = None


def _dark_pixels(image: Sequence[Sequence[int]], threshold: int) -> list[tuple[int, int]]:
    return [(x, y) for y, row in enumerate(image) for x, value in enumerate(row)
            if isinstance(value, int) and value <= threshold]


def _bounds(points: list[tuple[int, int]]) -> tuple[int, int, int, int] | None:
    if not points:
        return None
    xs, ys = zip(*points)
    return min(xs), min(ys), max(xs), max(ys)


def detect_exit_marker(image: Sequence[Sequence[int]], *, marker_size_cm: float = 12.0,
                       focal_px: float = 300.0, threshold: int = 50) -> ExitMarkerObservation:
    """Busca un cuadrado negro; el ángulo negativo indica que queda a la izquierda."""
    if not image or not image[0] or marker_size_cm <= 0 or focal_px <= 0:
        return ExitMarkerObservation(False, None, None, None, "PARAMETROS_INVALIDOS")
    points = _dark_pixels(image, threshold)
    box = _bounds(points)
    if box is None:
        return ExitMarkerObservation(False, None, None, None, "SIN_CONTRASTE")
    left, top, right, bottom = box
    width, height = right - left + 1, bottom - top + 1
    ratio = min(width, height) / max(width, height)
    density = len(points) / (width * height)
    if min(width, height) < 5 or ratio < 0.75 or density < 0.18:
        return ExitMarkerObservation(False, None, None, box, "FORMA_NO_VALIDA")
    center_x = (left + right) / 2
    image_center = (len(image[0]) - 1) / 2
    angle = math.degrees(math.atan2(center_x - image_center, focal_px))
    distance = marker_size_cm * focal_px / ((width + height) / 2)
    return ExitMarkerObservation(True, round(angle, 2), round(distance, 2), box)
