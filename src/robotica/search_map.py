"""Adaptador de ``OccupancyGrid`` para la búsqueda autónoma.

Poses del runner: (x_cm, y_cm, heading_deg) con x hacia delante desde la salida,
y positivo a la derecha y rumbo horario con 0 = +x. ``OccupancyGrid`` usa
(cos, sin) del rumbo con la misma orientación de ejes, así que sólo hace falta
trasladar el origen (la salida queda en el centro del área); no hay conversión
de ángulo. Todo devuelve "sin información" (None) ante entradas raras.
"""

from __future__ import annotations

import math
from typing import Any

from robotica.frontiers import ranked_frontiers
from robotica.occupancy_grid import FREE_THRESHOLD, MAX_LOG_ODDS, OCCUPIED_THRESHOLD, OccupancyGrid, Pose, Zone

REFRESH_S = 0.5            # recalcular fronteras como mucho cada 0,5 s
SAME_TARGET_CM = 30.0
REACHED_CM = 20.0
PROGRESS_MIN_CM = 15.0
BLACKLIST_TTL_S = 180.0
MAX_SELECT_ATTEMPTS = 4   # fronteras descartadas como máximo por llamada
SWITCH_RATIO = 1.3         # histéresis: la nueva debe puntuar 30 % más
MAX_PINNED_CELLS = 64     # celdas de precipicio ancladas como mucho (acotado)
CLIFF_HALF_WIDTH_CM = 8.0  # el borde tiene ancho: se ancla también a cada lado


def _num(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _normalize(deg: float) -> float:
    wrapped = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


class SearchMap:
    def __init__(self, width_cm: float = 1000.0, height_cm: float = 1000.0, cell_cm: int = 10, *,
                 progress_timeout_s: float = 15.0) -> None:
        self.width_cm, self.height_cm, self.cell_cm = width_cm, height_cm, cell_cm
        self._grid = OccupancyGrid(width_cm, height_cm, cell_cm)
        self._ox, self._oy = width_cm / 2.0, height_cm / 2.0
        self._timeout = progress_timeout_s
        self._version = 0
        self._cache: tuple[int, float, tuple] | None = None  # versión, instante, fronteras
        self._target: tuple[float, float] | None = None       # coordenadas de rejilla
        self._best_dist = math.inf
        self._improved_at = 0.0
        self._blacklist: list[tuple[float, float, float]] = []  # x, y (rejilla), caducidad
        self._pinned: list[tuple[int, int]] = []  # celdas de precipicio: siempre ocupadas (un eco libre no las borra)

    def _to_grid(self, pose: Any) -> Pose | None:
        if not (isinstance(pose, (tuple, list)) and len(pose) == 3 and all(_num(v) for v in pose)):
            return None
        return Pose(pose[0] + self._ox, pose[1] + self._oy, float(pose[2]))

    def update(self, pose: Any, distance_cm: Any, quality: Any) -> None:
        grid_pose = self._to_grid(pose)
        if grid_pose is None or not _num(distance_cm) or distance_cm <= 0 or not isinstance(quality, str):
            return
        self._grid.update(grid_pose, float(distance_cm), quality)
        self._reassert_pinned()
        self._version += 1

    def mark_low_obstacle(self, pose: Any, distance_cm: Any) -> None:
        grid_pose = self._to_grid(pose)
        if grid_pose is None or not _num(distance_cm) or distance_cm <= 0:
            return
        self._grid.mark_low_obstacle(grid_pose, float(distance_cm))
        self._version += 1

    def mark_cliff(self, pose: Any, ahead_cm: Any) -> None:
        """Ancla como OCUPADO el borde de un precipicio ``ahead_cm`` por delante de la pose (y a sus lados): fronteras, A* de
        la vuelta y guardián lo evitan aunque el detector ya no lo vea. Entradas raras: no hace nada."""
        grid_pose = self._to_grid(pose)
        if grid_pose is None or not _num(ahead_cm) or ahead_cm <= 0:
            return
        heading = math.radians(grid_pose.heading_deg)
        for offset in (-CLIFF_HALF_WIDTH_CM, 0.0, CLIFF_HALF_WIDTH_CM):
            x = grid_pose.x_cm + ahead_cm * math.cos(heading) - offset * math.sin(heading)
            y = grid_pose.y_cm + ahead_cm * math.sin(heading) + offset * math.cos(heading)
            cell = self._grid._cell(x, y)  # noqa: SLF001
            if self._grid._in_bounds(cell) and cell not in self._pinned:  # noqa: SLF001
                self._pinned = [*self._pinned, cell][-MAX_PINNED_CELLS:]
        self._reassert_pinned()
        self._version += 1

    def _reassert_pinned(self) -> None:
        for cell in self._pinned:
            self._grid._cells[cell] = MAX_LOG_ODDS  # noqa: SLF001 - misma lectura privada que ``_points_where``

    def explored_fraction(self) -> float:
        return self._grid.explored_fraction(Zone("todo", 0.0, 0.0, self.width_cm, self.height_cm))

    def frontier_heading(self, pose: Any, now: Any) -> float | None:
        """Grados relativos al rumbo hacia la mejor frontera (negativo = izquierda), en (-180, 180]."""
        grid_pose = self._to_grid(pose)
        if grid_pose is None or not _num(now):
            return None
        try:
            target = self._select(grid_pose, float(now))
        except Exception:  # noqa: BLE001 - nunca hacia el bucle de control
            return None
        if target is None:
            return None
        bearing = math.degrees(math.atan2(target[1] - grid_pose.y_cm, target[0] - grid_pose.x_cm))
        return round(_normalize(bearing - grid_pose.heading_deg), 1)

    def _ranked(self, pose: Pose, now: float) -> tuple:
        cached = self._cache
        if cached and cached[0] == self._version and now - cached[1] < REFRESH_S:
            return cached[2]
        banned = [(x, y) for x, y, until in self._blacklist if until > now]
        self._blacklist = [item for item in self._blacklist if item[2] > now]
        ranked = ranked_frontiers(pose, self._grid, banned)
        self._cache = (self._version, now, ranked)
        return ranked

    def _select(self, pose: Pose, now: float) -> tuple[float, float] | None:
        for _ in range(MAX_SELECT_ATTEMPTS):  # acotado: se ejecuta en el hilo de control
            ranked = self._ranked(pose, now)
            target = self._pick(ranked)
            if target is None:
                self._target = None
                return None
            distance = math.hypot(target[0] - pose.x_cm, target[1] - pose.y_cm)
            if self._target is None or math.hypot(target[0] - self._target[0], target[1] - self._target[1]) > SAME_TARGET_CM:
                self._target, self._best_dist, self._improved_at = target, distance, now
            elif distance < self._best_dist - PROGRESS_MIN_CM:
                self._best_dist, self._improved_at = distance, now
            if distance >= REACHED_CM and now - self._improved_at <= self._timeout:
                return self._target
            self._blacklist.append((target[0], target[1], now + BLACKLIST_TTL_S))
            self._target, self._cache = None, None
        return None  # el resto de fronteras se descarta en llamadas posteriores

    def _pick(self, ranked: tuple) -> tuple[float, float] | None:
        if not ranked:
            return None
        best = ranked[0]
        if self._target is not None:
            for item in ranked:
                if math.hypot(item.x_cm - self._target[0], item.y_cm - self._target[1]) <= SAME_TARGET_CM:
                    if best.score <= item.score * SWITCH_RATIO:
                        return (item.x_cm, item.y_cm)
                    break
        return (best.x_cm, best.y_cm)

    def _points_where(self, wanted_state: int) -> list[tuple[float, float]]:
        """Centros (x, y) de las celdas con ese estado (1 ocupada, -1 libre), sin construir el JSON del mapa.
        Una sola pasada sobre las celdas observadas (el coste crece con lo explorado, no con el tamaño del mapa)."""
        cell, ox, oy = self.cell_cm, self._ox, self._oy
        points = []
        for (gx, gy), odds in self._grid._cells.items():  # noqa: SLF001 - misma lectura que ``to_json``, sin dicts intermedios
            state = 1 if odds >= OCCUPIED_THRESHOLD else -1 if odds <= FREE_THRESHOLD else 0
            if state == wanted_state:
                points.append((round((gx + 0.5) * cell - ox), round((gy + 0.5) * cell - oy)))
        return points

    def occupied_points(self) -> list[tuple[float, float]]:
        """Centros de las celdas ocupadas (coordenadas del runner: la salida es (0, 0))."""
        return self._points_where(1)

    def free_points(self) -> list[tuple[float, float]]:
        """Centros de las celdas CONOCIDAS como libres; lo que no está en ninguna lista es desconocido."""
        return self._points_where(-1)

    def to_json(self, max_cells: int = 2500) -> dict[str, Any]:
        """Celdas [x_cm, y_cm, estado] en coordenadas del runner; estado 1 ocupada, -1 libre."""
        occupied, free = [], []
        for item in self._grid.to_json()["cells"]:
            odds = item["log_odds"]
            state = 1 if odds >= OCCUPIED_THRESHOLD else -1 if odds <= FREE_THRESHOLD else 0
            if state:
                cell = [round((item["x"] + 0.5) * self.cell_cm - self._ox), round((item["y"] + 0.5) * self.cell_cm - self._oy), state]
                (occupied if state == 1 else free).append(cell)
        target = None if self._target is None else [round(self._target[0] - self._ox), round(self._target[1] - self._oy)]
        return {"width_cm": self.width_cm, "height_cm": self.height_cm, "cell_cm": self.cell_cm,
                "cells": (occupied + free)[:max(0, max_cells)], "target": target,
                "blacklist": len(self._blacklist)}
