"""Seguimiento puro de waypoints para la dirección Ackermann estimada."""

from __future__ import annotations

import math
from dataclasses import dataclass

from robotica.coverage_planner import Waypoint
from robotica.occupancy_grid import Pose

WHEELBASE_CM = 9.5
MAX_STEER_DEG = 30.0
MAX_SPEED = 0.6
ARRIVAL_CM = 4.0


@dataclass(frozen=True)
class ManeuverStep:
    speed_fraction: float
    steer_deg: float
    duration_s: float


class WaypointFollower:
    """Pure pursuit sin efectos físicos; la misión debe aplicar su salida."""

    def step(self, pose: Pose, waypoint: Waypoint) -> tuple[float, float, bool]:
        """Devuelve velocidad, dirección y llegada para un waypoint."""
        dx, dy = waypoint.x_cm - pose.x_cm, waypoint.y_cm - pose.y_cm
        distance = math.hypot(dx, dy)
        if distance <= ARRIVAL_CM:
            return 0.0, 0.0, True
        alpha = _relative_angle(pose.heading_deg, math.degrees(math.atan2(dy, dx)))
        if abs(alpha) > 90:
            return 0.18, math.copysign(MAX_STEER_DEG, alpha), False
        steer = _clamp(math.degrees(math.atan2(2 * WHEELBASE_CM * math.sin(math.radians(alpha)), distance)))
        return _speed(steer), steer, False

    def recovery_maneuver(self, pose: Pose, waypoint: Waypoint) -> tuple[ManeuverStep, ...]:
        """Propone tres pulsos para un objetivo trasero o de radio muy cerrado."""
        side = 1.0 if _target_side(pose, waypoint) >= 0 else -1.0
        return (ManeuverStep(0.2, side * MAX_STEER_DEG, 0.5),
                ManeuverStep(-0.2, -side * MAX_STEER_DEG, 0.5),
                ManeuverStep(0.2, side * MAX_STEER_DEG, 0.5))


def _relative_angle(heading: float, target: float) -> float:
    return (target - heading + 180.0) % 360.0 - 180.0


def _clamp(value: float) -> float:
    return max(-MAX_STEER_DEG, min(MAX_STEER_DEG, value))


def _speed(steer: float) -> float:
    curve = abs(steer) / MAX_STEER_DEG
    return round(MAX_SPEED * (1.0 - 0.55 * curve), 3)


def _target_side(pose: Pose, waypoint: Waypoint) -> float:
    heading = math.radians(pose.heading_deg)
    dx, dy = waypoint.x_cm - pose.x_cm, waypoint.y_cm - pose.y_cm
    return -math.sin(heading) * dx + math.cos(heading) * dy
