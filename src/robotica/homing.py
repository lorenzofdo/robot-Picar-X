"""Planificación pura de vuelta a la salida sobre una rejilla de ocupación."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

from robotica.occupancy_grid import OccupancyGrid, Pose

DEFAULT_ROBOT_RADIUS_CM = 10.0


@dataclass(frozen=True)
class HomeWaypoint:
    x_cm: float
    y_cm: float


@dataclass(frozen=True)
class HomingDecision:
    should_return: bool
    reason: str
    waypoints: tuple[HomeWaypoint, ...] = ()


@dataclass(frozen=True)
class HomingPolicy:
    """Solo decide si debe volver; la misión es quien ejecuta la ruta."""

    max_mission_s: float

    def decide(self, battery_level: object, elapsed_s: float, operator_requested: bool) -> HomingDecision:
        if operator_requested:
            return HomingDecision(True, "OPERADOR_SOLICITA_VUELTA")
        if _battery_low(battery_level):
            return HomingDecision(True, "BATERIA_BAJA")
        if elapsed_s >= self.max_mission_s:
            return HomingDecision(True, "TIEMPO_AGOTADO")
        return HomingDecision(False, "CONTINUAR")


def plan_home(pose: Pose, grid: OccupancyGrid, *, robot_radius_cm: float = DEFAULT_ROBOT_RADIUS_CM) -> HomingDecision:
    """Calcula A* hasta (0, 0) y devuelve puntos de paso simplificados."""
    if robot_radius_cm < 0:
        raise ValueError("robot_radius_cm no puede ser negativo")
    start, goal = _cell(grid, pose.x_cm, pose.y_cm), (0, 0)
    path = _astar(start, goal, grid, robot_radius_cm)
    if path is None:
        return HomingDecision(False, "NO_RUTA")
    return HomingDecision(True, "RUTA_ENCONTRADA", _simplify(path, grid.cell_cm))


def _battery_low(value: object) -> bool:
    raw = getattr(value, "value", value)
    return str(raw).upper() in {"BAJA", "CRITICA"}


def _cell(grid: OccupancyGrid, x_cm: float, y_cm: float) -> tuple[int, int]:
    return int(x_cm // grid.cell_cm), int(y_cm // grid.cell_cm)


def _astar(start: tuple[int, int], goal: tuple[int, int], grid: OccupancyGrid, radius: float) -> list[tuple[int, int]] | None:
    queue = [(0.0, start)]
    parent: dict[tuple[int, int], tuple[int, int] | None] = {start: None}
    cost = {start: 0.0}
    while queue:
        _, current = heapq.heappop(queue)
        if current == goal:
            return _path(parent, goal)
        for neighbor in _neighbors(current, grid):
            if _blocked(neighbor, grid, radius):
                continue
            candidate = cost[current] + math.dist(current, neighbor)
            if candidate < cost.get(neighbor, math.inf):
                cost[neighbor], parent[neighbor] = candidate, current
                heapq.heappush(queue, (candidate + math.dist(neighbor, goal), neighbor))
    return None


def _neighbors(cell: tuple[int, int], grid: OccupancyGrid):
    width, height = math.ceil(grid.width_cm / grid.cell_cm), math.ceil(grid.height_cm / grid.cell_cm)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        candidate = cell[0] + dx, cell[1] + dy
        if 0 <= candidate[0] < width and 0 <= candidate[1] < height:
            yield candidate


def _blocked(cell: tuple[int, int], grid: OccupancyGrid, radius: float) -> bool:
    reach = math.ceil(radius / grid.cell_cm)
    for dx in range(-reach, reach + 1):
        for dy in range(-reach, reach + 1):
            x, y = (cell[0] + dx + 0.5) * grid.cell_cm, (cell[1] + dy + 0.5) * grid.cell_cm
            if grid.is_occupied(x, y):
                return True
    return False


def _path(parent: dict[tuple[int, int], tuple[int, int] | None], end: tuple[int, int]) -> list[tuple[int, int]]:
    path = [end]
    while parent[path[-1]] is not None:
        path.append(parent[path[-1]])
    return list(reversed(path))


def _simplify(path: list[tuple[int, int]], cell_cm: int) -> tuple[HomeWaypoint, ...]:
    turns = [path[0]]
    for before, current, after in zip(path, path[1:], path[2:]):
        if (current[0] - before[0], current[1] - before[1]) != (after[0] - current[0], after[1] - current[1]):
            turns.append(current)
    if len(path) > 1:
        turns.append(path[-1])
    return tuple(HomeWaypoint((x + 0.5) * cell_cm, (y + 0.5) * cell_cm) for x, y in turns)
