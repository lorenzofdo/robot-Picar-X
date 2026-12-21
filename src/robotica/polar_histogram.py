"""Histograma polar simplificado (VFH+, Borenstein y Koren) para elegir lado libre.

Puro. Convención del mapa del runner: x hacia delante desde la salida, y
positivo a la derecha, rumbo en grados horario con 0 = +x. Ángulo relativo
positivo = derecha, negativo = izquierda.
"""

from __future__ import annotations

import math
from typing import Any, Iterable

FIELD_DEG = 90.0              # se estudia el semicírculo delantero
BLOCK_THRESHOLD = 0.3         # densidad (suma de pesos) que bloquea un sector
SAFETY_MARGIN_CM = 5.0
# Arcos Ackermann hacia delante (mismo modelo y huella que el guardián de chasis, search_memory)
WHEELBASE_CM = 9.5
BODY_REAR_CM, BODY_FRONT_CM, BODY_HALF_W_CM = -10.0, 15.0, 8.5
ARC_STEER_DEG = 25.0          # dirección máxima que usa el guardián
ARC_MAX_CM = 45.0             # recorrido que se mira (~ un giro de esquiva de 1-2 s a 0,3)
ARC_STEP_CM = 2.0
ARC_MARGIN_CM = 5.0           # holgura mínima con un punto recordado (= margin_cm del guardián)
ARC_DIFF_CM = 8.0             # diferencia de recorrido que decide el lado por encima del histograma
ARC_HARD_STUCK_CM = 8.0       # ni con valle libre en el histograma: pegado de verdad
ARC_STUCK_CM = 20.0           # ningún arco llega a esto: sin salida girando hacia delante (maniobra en 3 puntos)


def _pose_ok(pose: Any) -> bool:
    return (isinstance(pose, (tuple, list)) and len(pose) == 3
            and all(isinstance(v, (int, float)) and math.isfinite(v) for v in pose))


def _relative_points(points: Iterable[Any], pose: Any, radius_cm: float) -> list[tuple[float, float]]:
    """Puntos en el sistema del robot (u delante, v derecha) dentro del radio."""
    heading = math.radians(pose[2])
    cos_h, sin_h = math.cos(heading), math.sin(heading)
    result = []
    for point in points:
        try:
            dx, dy = float(point[0]) - pose[0], float(point[1]) - pose[1]
        except (TypeError, ValueError, IndexError):
            continue
        if not (math.isfinite(dx) and math.isfinite(dy)) or math.hypot(dx, dy) > radius_cm:
            continue
        result.append((dx * cos_h + dy * sin_h, -dx * sin_h + dy * cos_h))
    return result


def _density(rel: list[tuple[float, float]], sector_deg: float, radius_cm: float,
             half_width_cm: float) -> dict[int, float]:
    density: dict[int, float] = {}
    limit = int(round(FIELD_DEG / sector_deg))
    for u, v in rel:
        dist = max(math.hypot(u, v), 1e-6)
        angle = math.degrees(math.atan2(v, u))
        spread = math.degrees(math.asin(min(1.0, (half_width_cm + SAFETY_MARGIN_CM) / dist)))
        weight = 1.0 - dist / radius_cm
        for k in range(-limit, limit + 1):
            if abs(k * sector_deg - angle) < spread + sector_deg / 2:
                density[k] = density.get(k, 0.0) + weight
    return density


def _turn_blocked(rel: list[tuple[float, float]], side: int, radius: float, half_width_cm: float) -> bool:
    """Obstáculo dentro del círculo de giro hacia ``side`` (+1 derecha, -1 izquierda)."""
    reach = radius + half_width_cm
    return any(math.hypot(u, v - side * radius) < reach and u > -half_width_cm and v * side > 0.0
               for u, v in rel)


def _valleys(free: list[int]) -> list[list[int]]:
    valleys: list[list[int]] = []
    for k in free:
        if valleys and valleys[-1][-1] == k - 1:
            valleys[-1].append(k)
        else:
            valleys.append([k])
    return valleys


def arc_reach(rel: list[tuple[float, float]], side: int, *, steer_deg: float = ARC_STEER_DEG,
              max_cm: float = ARC_MAX_CM, margin_cm: float = ARC_MARGIN_CM) -> float:
    """Recorrido (cm) hacia delante con la dirección máxima hacia ``side`` (+1 derecha) antes de que la huella del chasis
    (rectángulo) pase a menos de ``margin_cm`` de un punto. ``rel``: puntos en el sistema del robot (u delante, v derecha)."""
    near = [(u, v) for u, v in rel if u > BODY_REAR_CM - margin_cm and math.hypot(u, v) <= max_cm + BODY_FRONT_CM + margin_cm]
    if not near:
        return max_cm
    curvature = side * math.tan(math.radians(steer_deg)) / WHEELBASE_CM
    reach = 0.0
    while reach < max_cm:
        reach += ARC_STEP_CM
        theta = curvature * reach
        mid = theta / 2.0
        cx, cy = reach * math.cos(mid), reach * math.sin(mid)
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        for u, v in near:
            du, dv = u - cx, v - cy
            lu, lv = du * cos_t + dv * sin_t, -du * sin_t + dv * cos_t
            gap = math.hypot(max(BODY_REAR_CM - lu, 0.0, lu - BODY_FRONT_CM), max(abs(lv) - BODY_HALF_W_CM, 0.0))
            if gap < margin_cm:
                return reach - ARC_STEP_CM
    return max_cm


def _refine(rel: list[tuple[float, float]], base: float) -> float:
    """Corrige el lado del histograma con el recorrido real de los dos arcos: gira hacia donde el chasis cabe más lejos
    (el histograma usa un círculo de giro de 40 cm, más conservador que el real, y aconsejaba lados que el guardián vetaba)."""
    left, right = arc_reach(rel, -1), arc_reach(rel, 1)
    best = max(left, right)
    if best < ARC_HARD_STUCK_CM or (best < ARC_STUCK_CM and not base):
        return 0
    if abs(left - right) >= ARC_DIFF_CM:
        return -1 if left > right else 1
    return base if base else (-1 if left >= right else 1)


def free_side(points: Iterable[Any] | None, pose: Any, *, sector_deg: float = 15.0,
              radius_cm: float = 80.0, robot_half_width_cm: float = 10.0,
              min_turn_radius_cm: float = 40.0, arcs: bool = False) -> float | None:
    """-1 izquierda, +1 derecha, 0 sin valle delante (maniobra en 3 puntos), None sin información.

    Elige el valle libre más ancho (>= ancho del robot a ``radius_cm/2``) cuyo
    giro Ackermann no choque con obstáculos dentro del círculo de giro de ese lado.
    Un valle centrado en 0 se resuelve hacia el lado con más sectores libres.
    """
    try:
        if points is None or not _pose_ok(pose) or sector_deg <= 0 or radius_cm <= 0:
            return None
        rel = _relative_points(points, pose, radius_cm)
        if not rel:
            return None
        base = _choose(rel, sector_deg, radius_cm, robot_half_width_cm, min_turn_radius_cm)
        return _refine(rel, base) if arcs else base  # arcs=True: corrige con el recorrido real (DESACTIVADO: 3 roces en ultrasonido_roto)
    except Exception:  # noqa: BLE001 - nunca hacia el bucle de control
        return None


def _choose(rel: list[tuple[float, float]], sector_deg: float, radius_cm: float,
            half_width_cm: float, turn_radius_cm: float) -> float:
    density = _density(rel, sector_deg, radius_cm, half_width_cm)
    limit = int(round(FIELD_DEG / sector_deg))
    blocked = {-1: _turn_blocked(rel, -1, turn_radius_cm, half_width_cm),
               1: _turn_blocked(rel, 1, turn_radius_cm, half_width_cm)}
    free = [k for k in range(-limit, limit + 1) if density.get(k, 0.0) < BLOCK_THRESHOLD]
    need_deg = 2 * math.degrees(math.asin(min(1.0, half_width_cm / (radius_cm / 2))))
    best, best_key = None, None
    for valley in _valleys(free):
        center = sum(valley) / len(valley) * sector_deg
        side = (center > 0) - (center < 0)
        if len(valley) * sector_deg < need_deg or (side and blocked[side]):
            continue
        key = (len(valley), -abs(center))
        if best_key is None or key > best_key:
            best, best_key = (valley, center), key
    if best is None:
        return 0
    valley, center = best
    if center != 0:
        return 1 if center > 0 else -1
    left = sum(1 for k in free if k < 0 and not blocked[-1])
    right = sum(1 for k in free if k > 0 and not blocked[1])
    return -1 if left >= right else 1
