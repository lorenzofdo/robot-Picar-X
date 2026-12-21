"""Planificador de cobertura zigzag, sin acceso a actuadores."""

from __future__ import annotations

from dataclasses import dataclass

from robotica.occupancy_grid import OccupancyGrid, Pose, Zone


@dataclass(frozen=True)
class Waypoint:
    x_cm: float
    y_cm: float


class CoveragePlanner:
    def __init__(self, camera_width_cm: float = 25, margin_cm: float = 5) -> None:
        if camera_width_cm <= 0 or margin_cm < 0:
            raise ValueError("paso y margen no válidos")
        self.camera_width_cm, self.margin_cm = camera_width_cm, margin_cm

    def plan(self, zone: Zone) -> tuple[Waypoint, ...]:
        """Devuelve pasadas alternas separadas por el ancho de visión."""
        left, right = zone.x_min_cm + self.margin_cm, zone.x_max_cm - self.margin_cm
        bottom, top = zone.y_min_cm + self.margin_cm, zone.y_max_cm - self.margin_cm
        if left > right or bottom > top:
            return ()
        rows = _rows(bottom, top, self.camera_width_cm)
        return tuple(point for index, y in enumerate(rows)
                     for point in ((Waypoint(left, y), Waypoint(right, y)) if index % 2 == 0 else (Waypoint(right, y), Waypoint(left, y))))

    def next_waypoint(self, pose: Pose, plan: tuple[Waypoint, ...], visitados: set[int]) -> Waypoint | None:
        """Da el primer punto pendiente, saltando los índices ya visitados."""
        del pose
        return next((point for index, point in enumerate(plan) if index not in visitados), None)

    def replan(self, plan: tuple[Waypoint, ...], grid: OccupancyGrid) -> tuple[Waypoint, ...]:
        return tuple(point for point in plan if not grid.is_occupied(point.x_cm, point.y_cm))


def _rows(bottom: float, top: float, step: float) -> tuple[float, ...]:
    rows = []
    current = bottom
    while current < top:
        rows.append(current)
        current += step
    if not rows or rows[-1] != top:
        rows.append(top)
    return tuple(rows)
