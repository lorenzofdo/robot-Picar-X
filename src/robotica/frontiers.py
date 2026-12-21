"""Fronteras de exploración derivadas de una rejilla de ocupación pura."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Iterable

from robotica.occupancy_grid import OccupancyGrid, Pose


@dataclass(frozen=True)
class Frontier:
    cells: tuple[tuple[int, int], ...]
    x_cm: float
    y_cm: float
    score: float


def frontiers(grid: OccupancyGrid) -> tuple[Frontier, ...]:
    """Agrupa celdas libres contiguas que lindan con una celda desconocida."""
    candidates = {cell for cell in _cells(grid) if _is_frontier(cell, grid)}
    groups: list[Frontier] = []
    while candidates:
        group = _group(candidates.pop(), candidates)
        x, y = _center(group, grid.cell_cm)
        groups.append(Frontier(tuple(sorted(group)), x, y, 0.0))
    return tuple(groups)


def ranked_frontiers(pose: Pose, grid: OccupancyGrid, excluded: Iterable[tuple[float, float]] = (),
                     exclude_radius_cm: float = 30.0) -> tuple[Frontier, ...]:
    """Fronteras puntuadas (mejor primero); descarta las cercanas a ``excluded`` (lista negra)."""
    banned = tuple(excluded)
    options = []
    for frontier in frontiers(grid):
        if any(math.hypot(frontier.x_cm - bx, frontier.y_cm - by) <= exclude_radius_cm for bx, by in banned):
            continue
        distance = max(grid.cell_cm, math.hypot(frontier.x_cm - pose.x_cm, frontier.y_cm - pose.y_cm))
        options.append(Frontier(frontier.cells, frontier.x_cm, frontier.y_cm,
                                round(len(frontier.cells) * grid.cell_cm / distance, 4)))
    return tuple(sorted(options, key=lambda item: item.score, reverse=True))


def best_frontier(pose: Pose, grid: OccupancyGrid, excluded: Iterable[tuple[float, float]] = (),
                  exclude_radius_cm: float = 30.0) -> Frontier | None:
    """Elige una frontera grande y próxima; la cobertura se integra arriba."""
    ranked = ranked_frontiers(pose, grid, excluded, exclude_radius_cm)
    return ranked[0] if ranked else None


def _cells(grid: OccupancyGrid):
    for x in range(math.ceil(grid.width_cm / grid.cell_cm)):
        for y in range(math.ceil(grid.height_cm / grid.cell_cm)):
            yield x, y


def _is_frontier(cell: tuple[int, int], grid: OccupancyGrid) -> bool:
    x, y = _position(cell, grid.cell_cm)
    return grid.is_free(x, y) and any(_unknown(other, grid) for other in _neighbors(cell, grid))


def _unknown(cell: tuple[int, int], grid: OccupancyGrid) -> bool:
    x, y = _position(cell, grid.cell_cm)
    return not grid.is_free(x, y) and not grid.is_occupied(x, y)


def _neighbors(cell: tuple[int, int], grid: OccupancyGrid):
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        other = cell[0] + dx, cell[1] + dy
        if 0 <= other[0] < math.ceil(grid.width_cm / grid.cell_cm) and 0 <= other[1] < math.ceil(grid.height_cm / grid.cell_cm):
            yield other


def _group(first: tuple[int, int], remaining: set[tuple[int, int]]) -> set[tuple[int, int]]:
    group, pending = {first}, deque((first,))
    while pending:
        cell = pending.popleft()
        for other in ((cell[0] + 1, cell[1]), (cell[0] - 1, cell[1]), (cell[0], cell[1] + 1), (cell[0], cell[1] - 1)):
            if other in remaining:
                remaining.remove(other)
                group.add(other)
                pending.append(other)
    return group


def _position(cell: tuple[int, int], cell_cm: int) -> tuple[float, float]:
    return ((cell[0] + 0.5) * cell_cm, (cell[1] + 0.5) * cell_cm)


def _center(cells: set[tuple[int, int]], cell_cm: int) -> tuple[float, float]:
    positions = [_position(cell, cell_cm) for cell in cells]
    return sum(x for x, _ in positions) / len(positions), sum(y for _, y in positions) / len(positions)
