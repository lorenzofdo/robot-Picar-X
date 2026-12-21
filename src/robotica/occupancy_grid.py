"""Rejilla de ocupación pura basada en pose estimada y ultrasonido."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

CELL_CM = 5
FREE_UPDATE = -0.35
WEAK_FREE_UPDATE = -0.05
OCCUPIED_UPDATE = 0.8
FREE_THRESHOLD = -0.3
OCCUPIED_THRESHOLD = 0.5
MAX_LOG_ODDS = 4.0
CONE_HALF_DEG = 7.5


@dataclass(frozen=True)
class Pose:
    x_cm: float
    y_cm: float
    heading_deg: float


@dataclass(frozen=True)
class Zone:
    identifier: str
    x_min_cm: float
    y_min_cm: float
    x_max_cm: float
    y_max_cm: float


class OccupancyGrid:
    """Mapa log-odds; no lee sensores ni ordena movimiento."""

    def __init__(self, width_cm: float, height_cm: float, cell_cm: int = CELL_CM) -> None:
        if width_cm <= 0 or height_cm <= 0 or cell_cm <= 0:
            raise ValueError("mapa y celda deben ser positivos")
        self.width_cm, self.height_cm, self.cell_cm = width_cm, height_cm, cell_cm
        self._cells: dict[tuple[int, int], float] = {}

    def update(self, pose: Pose, distance_cm: float | None, quality: str) -> None:
        """Proyecta un cono de 15°; sin calidad OK no marca impactos."""
        if not isinstance(distance_cm, (int, float)) or distance_cm <= 0:
            return
        strength = FREE_UPDATE if quality.upper() == "OK" else WEAK_FREE_UPDATE
        if quality.upper() not in {"OK", "RETENIDA", "STALE"}:
            return
        for offset in (-CONE_HALF_DEG, 0.0, CONE_HALF_DEG):
            cells = list(self._ray(pose, float(distance_cm), offset))
            for cell in cells[:-1]:
                self._change(cell, strength)
            if quality.upper() == "OK" and cells:
                self._change(cells[-1], OCCUPIED_UPDATE)

    def mark_low_obstacle(self, pose: Pose, distancia_estimada: float) -> None:
        """Marca como ocupado un obstáculo bajo comunicado por visión."""
        cells = list(self._ray(pose, distancia_estimada, 0.0))
        if cells:
            self._change(cells[-1], OCCUPIED_UPDATE)

    def is_free(self, x_cm: float, y_cm: float) -> bool:
        return self._cells.get(self._cell(x_cm, y_cm), 0.0) <= FREE_THRESHOLD

    def is_occupied(self, x_cm: float, y_cm: float) -> bool:
        return self._cells.get(self._cell(x_cm, y_cm), 0.0) >= OCCUPIED_THRESHOLD

    def explored_fraction(self, zone: Zone) -> float:
        cells = [cell for cell in self._all_cells() if self._inside_cell(cell, zone)]
        return round(sum(cell in self._cells for cell in cells) / len(cells), 4) if cells else 0.0

    def to_json(self) -> dict[str, Any]:
        return {"width_cm": self.width_cm, "height_cm": self.height_cm, "cell_cm": self.cell_cm,
                "cells": [{"x": x, "y": y, "log_odds": value} for (x, y), value in self._cells.items()]}

    @classmethod
    def from_json(cls, data: Mapping[str, Any]) -> "OccupancyGrid":
        grid = cls(float(data["width_cm"]), float(data["height_cm"]), int(data.get("cell_cm", CELL_CM)))
        for item in data.get("cells", []):
            if isinstance(item, Mapping):
                grid._cells[(int(item["x"]), int(item["y"]))] = float(item["log_odds"])
        return grid

    def _ray(self, pose: Pose, distance_cm: float, offset: float):
        angle = math.radians(pose.heading_deg + offset)
        steps = max(1, math.ceil(distance_cm / self.cell_cm))
        seen: set[tuple[int, int]] = set()
        for step in range(1, steps + 1):
            cell = self._cell(pose.x_cm + math.cos(angle) * step * self.cell_cm,
                              pose.y_cm + math.sin(angle) * step * self.cell_cm)
            if self._in_bounds(cell) and cell not in seen:
                seen.add(cell)
                yield cell

    def _change(self, cell: tuple[int, int], delta: float) -> None:
        self._cells[cell] = max(-MAX_LOG_ODDS, min(MAX_LOG_ODDS, self._cells.get(cell, 0.0) + delta))

    def _cell(self, x_cm: float, y_cm: float) -> tuple[int, int]:
        return int(x_cm // self.cell_cm), int(y_cm // self.cell_cm)

    def _in_bounds(self, cell: tuple[int, int]) -> bool:
        return 0 <= cell[0] < math.ceil(self.width_cm / self.cell_cm) and 0 <= cell[1] < math.ceil(self.height_cm / self.cell_cm)

    def _all_cells(self):
        for x in range(math.ceil(self.width_cm / self.cell_cm)):
            for y in range(math.ceil(self.height_cm / self.cell_cm)):
                yield x, y

    def _inside_cell(self, cell: tuple[int, int], zone: Zone) -> bool:
        x, y = ((value + 0.5) * self.cell_cm for value in cell)
        return zone.x_min_cm <= x <= zone.x_max_cm and zone.y_min_cm <= y <= zone.y_max_cm
