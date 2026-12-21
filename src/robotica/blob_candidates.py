"""Candidatos rápidos de residuos por contraste cromático, sin IA."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

from robotica.camera_grabber import Frame

DEFAULT_STEP = 4
MIN_CHROMA_DELTA = 35
MIN_BRIGHT_DELTA = 45
# Objetos oscuros: umbral mayor que el claro para no confundir sombras suaves (-60) con residuos.
MIN_DARK_DELTA = 80


@dataclass(frozen=True)
class GroundModel:
    red: float
    green: float
    blue: float


@dataclass(frozen=True)
class Candidate:
    x: int
    y: int
    width: int
    height: int
    area_px: int
    contrast: float
    interest: float


def fit_ground(frame: Frame, step: int = DEFAULT_STEP) -> GroundModel:
    """Media adaptativa de la franja inferior, muestreada para ser rápida."""
    values = [_pixel(frame, x, y) for y in range(frame.height * 4 // 5, frame.height, step)
              for x in range(0, frame.width, step)]
    size = max(1, len(values))
    return GroundModel(*(sum(pixel[index] for pixel in values) / size for index in range(3)))


def find_candidates(frame: Frame, *, step: int = DEFAULT_STEP, min_area_px: int = 80,
                    max_area_fraction: float = .35) -> tuple[Candidate, ...]:
    """Devuelve manchas conectadas fuera del modelo de suelo, por interés."""
    if step < 1 or min_area_px < 1:
        raise ValueError("step y min_area_px deben ser positivos")
    model = fit_ground(frame, step)
    mask, columns, rows = _mask(frame, model, step)
    candidates = [_candidate(group, step, frame, model) for group in _groups(mask, columns, rows)]
    limit = frame.width * frame.height * max_area_fraction
    kept = [item for item in candidates if min_area_px <= item.area_px <= limit and _shape_ok(item)]
    return tuple(sorted(kept, key=lambda item: item.interest, reverse=True))


def _mask(frame: Frame, model: GroundModel, step: int) -> tuple[set[tuple[int, int]], int, int]:
    columns, rows = (frame.width + step - 1) // step, (frame.height + step - 1) // step
    marked = set()
    for gy in range(rows):
        for gx in range(columns):
            if _different(_pixel(frame, min(gx * step, frame.width - 1), min(gy * step, frame.height - 1)), model):
                marked.add((gx, gy))
    return marked, columns, rows


def _different(pixel: tuple[int, int, int], model: GroundModel) -> bool:
    brightness = sum(pixel) / 3 - (model.red + model.green + model.blue) / 3
    chroma = abs((pixel[0] - pixel[1]) - (model.red - model.green)) + abs((pixel[2] - pixel[1]) - (model.blue - model.green))
    return chroma >= MIN_CHROMA_DELTA or brightness >= MIN_BRIGHT_DELTA or brightness <= -MIN_DARK_DELTA


def _groups(mask: set[tuple[int, int]], columns: int, rows: int):
    remaining = set(mask)
    while remaining:
        group, pending = {remaining.pop()}, deque()
        pending.extend(group)
        while pending:
            x, y = pending.popleft()
            for other in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if 0 <= other[0] < columns and 0 <= other[1] < rows and other in remaining:
                    remaining.remove(other); group.add(other); pending.append(other)
        yield group


def _candidate(group: set[tuple[int, int]], step: int, frame: Frame, model: GroundModel) -> Candidate:
    xs, ys = [point[0] for point in group], [point[1] for point in group]
    x, y = min(xs) * step, min(ys) * step
    width, height = min(frame.width - x, (max(xs) - min(xs) + 1) * step), min(frame.height - y, (max(ys) - min(ys) + 1) * step)
    area, contrast = len(group) * step * step, _group_contrast(group, step, frame, model)
    center = abs((x + width / 2) - frame.width / 2) / max(1, frame.width / 2)
    return Candidate(x, y, width, height, area, round(contrast, 2), round(area * contrast * (1 - .4 * center), 2))


def _group_contrast(group: set[tuple[int, int]], step: int, frame: Frame, model: GroundModel) -> float:
    return sum(sum(abs(value - reference) for value, reference in zip(_pixel(frame, min(x * step, frame.width - 1), min(y * step, frame.height - 1)), (model.red, model.green, model.blue))) / 3 for x, y in group) / len(group)


def _shape_ok(candidate: Candidate) -> bool:
    ratio = candidate.width / max(1, candidate.height)
    return .15 <= ratio <= 6.5


def _pixel(frame: Frame, x: int, y: int) -> tuple[int, int, int]:
    start = (y * frame.width + x) * 3
    return frame.rgb[start], frame.rgb[start + 1], frame.rgb[start + 2]
