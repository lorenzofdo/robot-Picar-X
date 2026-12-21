"""Espacio libre delante según la cámara (sin numpy).

Se calibra con un fotograma de suelo libre: color medio de la franja inferior en
tres columnas. Al evaluar, cada píxel muestreado de la franja que difiere de la
referencia de su columna cuenta como "no suelo". Brillo extremo, falta de
referencia o tamaño distinto dan ``blocked=None`` (no concluyente).
"""

from __future__ import annotations

from dataclasses import dataclass

from robotica.camera_grabber import Frame

COLUMNS = 3
SAMPLE_STEP = 4
DARK_LUMA = 25.0
SATURATED_LUMA = 240.0
BLOCK_FRACTION = 0.35  # fracción de píxeles distintos en la columna central para BLOQUEADO
SIDE_MARGIN = 0.10  # diferencia mínima entre laterales para sugerir lado
MAX_CHANNEL = 255.0

SIDE_LEFT = "IZQUIERDA"
SIDE_RIGHT = "DERECHA"


@dataclass(frozen=True)
class VisionAssessment:
    blocked: bool | None
    score: float
    side_hint: str | None
    reason: str
    left: float = 0.0  # fracción de «no suelo» en la columna izquierda (cuánto estorba por ese lado)
    right: float = 0.0


def _inconclusive(reason: str) -> VisionAssessment:
    return VisionAssessment(None, 0.0, None, reason)


@dataclass(frozen=True)
class _Reference:
    width: int
    height: int
    means: tuple[tuple[float, float, float], ...]  # color medio por columna


class VisionFreeSpace:
    def __init__(self, *, rows_fraction: float = 0.35, diff_threshold: float = 0.22,
                 block_fraction: float = BLOCK_FRACTION, step: int = SAMPLE_STEP) -> None:
        if not 0.0 < rows_fraction <= 1.0:
            raise ValueError("rows_fraction debe estar en (0, 1]")
        if step < 1:
            raise ValueError("step debe ser >= 1")
        self._rows_fraction = rows_fraction
        self._diff_threshold = diff_threshold
        self._block_fraction = block_fraction
        self._step = step
        self._reference: _Reference | None = None

    def _samples(self, frame: Frame) -> list[list[tuple[int, int, int]]]:
        """Píxeles muestreados de la franja inferior, agrupados por columna."""
        data, width = frame.rgb, frame.width
        y0 = frame.height - max(1, int(frame.height * self._rows_fraction))
        columns: list[list[tuple[int, int, int]]] = [[] for _ in range(COLUMNS)]
        for y in range(y0, frame.height, self._step):
            base = y * width * 3
            for x in range(0, width, self._step):
                o = base + x * 3
                columns[min(COLUMNS - 1, x * COLUMNS // width)].append((data[o], data[o + 1], data[o + 2]))
        return columns

    @staticmethod
    def _mean_luma(columns: list[list[tuple[int, int, int]]]) -> float:
        pixels = [p for col in columns for p in col]
        return sum(299 * r + 587 * g + 114 * b for r, g, b in pixels) / (1000.0 * len(pixels))

    def calibrate(self, frame: Frame) -> None:
        columns = self._samples(frame)
        luma = self._mean_luma(columns)
        if not DARK_LUMA <= luma <= SATURATED_LUMA:
            raise ValueError(f"fotograma de referencia inservible (luminancia {luma:.0f})")
        means = tuple((sum(p[0] for p in col) / len(col), sum(p[1] for p in col) / len(col),
                       sum(p[2] for p in col) / len(col)) for col in columns)
        self._reference = _Reference(frame.width, frame.height, means)

    def _column_fractions(self, columns: list[list[tuple[int, int, int]]], ref: _Reference) -> list[float]:
        limit = self._diff_threshold * MAX_CHANNEL
        result = []
        for col, (mr, mg, mb) in zip(columns, ref.means):
            different = sum(1 for r, g, b in col if (abs(r - mr) + abs(g - mg) + abs(b - mb)) / 3.0 > limit)
            result.append(different / len(col))
        return result

    def assess(self, frame: Frame) -> VisionAssessment:
        ref = self._reference
        if ref is None:
            return _inconclusive("sin referencia de suelo calibrada")
        if (frame.width, frame.height) != (ref.width, ref.height):
            return _inconclusive("fotograma de tamaño distinto a la referencia")
        columns = self._samples(frame)
        luma = self._mean_luma(columns)
        if luma < DARK_LUMA:
            return _inconclusive(f"imagen demasiado oscura ({luma:.0f})")
        if luma > SATURATED_LUMA:
            return _inconclusive(f"imagen saturada ({luma:.0f})")
        left, center, right = self._column_fractions(columns, ref)
        blocked = center >= self._block_fraction
        hint = _side_hint(left, right, blocked)
        reason = f"no suelo: izq {left:.0%}, centro {center:.0%}, der {right:.0%}"
        return VisionAssessment(blocked, center, hint, reason, left, right)


def _side_hint(left: float, right: float, blocked: bool) -> str | None:
    if abs(left - right) < SIDE_MARGIN and not (blocked and left != right):
        return None
    return SIDE_LEFT if left < right else SIDE_RIGHT
