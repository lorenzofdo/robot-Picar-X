"""Vuelta a la salida del modo búsqueda (tiempo agotado, batería baja o petición externa).

HONESTIDAD: el robot no tiene encoders; la posición es ESTIMADA (tiempo x velocidad, ``odometry_tracker``) y su
deriva no está acotada. «Llegar a la salida» significa que la odometría ESTIMA estar a menos de ``arrival_cm`` de
(0, 0), no que el robot esté de verdad sobre la salida. Si no hay ruta o se agota el tiempo se para y se dice.

Planificación: A* de 8 vecinos sobre las celdas OCUPADAS del mapa de ``SearchMap`` (coordenadas del runner: x adelante,
y a la derecha, rumbo horario, salida en (0, 0)); ``homing.plan_home`` no se usa porque su meta está fija en la
esquina (0, 0) de la rejilla y aquí la salida está en el CENTRO del mapa. Se reutilizan ``HomeWaypoint`` y
``HomingDecision``. Seguimiento: ``WaypointFollower`` (pure pursuit). Su convención de ángulos coincide con la del
runner: ``atan2(dy, dx)`` con y a la derecha es un rumbo horario, igual que ``pose[2]``; ``alpha > 0`` = objetivo a la
derecha y ``steer > 0`` = derecha, como en el Explorer (probado en ``tests/test_search_homing.py``).

SEGURIDAD: este módulo solo propone una orden (``ExploreCommand``); el runner la pasa por el guardián, el árbitro de
parada, el precipicio y el watchdog como cualquier otra. Obstáculos: se delega en el Explorer normal (esquiva) y se
replanifica al terminar. No se inspecciona basura nueva (parar a fotografiar y esperar el aviso alargaría una vuelta
que ya es urgente o con poca batería): solo se cuenta. Nunca supera el crucero configurado NI ``max_speed`` (0,3).

Lo DESCONOCIDO del mapa (ni libre ni ocupado) se trata con coste alto (``UNKNOWN_COST``): no se prohíbe (sin ruta
conocida habría que rendirse) pero se prefiere rodear por lo ya visto. Planificar (A*) ocupa el hilo de control: se
acota (``max_expansions``), se avisa al watchdog al terminar y, si tarda, los motores se paran mientras se calcula.
Un fallo de planificación NO acaba la vuelta: se reintenta cada ``replan_s``; antes de rendirse se prueba sin holgura
(``robot_radius_cm=0``) y, como reserva, se va con rumbo directo a (0, 0) con la esquiva reactiva del Explorer.
"""

from __future__ import annotations

import heapq
import math
import time
from collections.abc import Callable
from dataclasses import dataclass

from robotica.coverage_planner import Waypoint
from robotica.explore import (A_ADVANCE, A_STOP, S_ADVANCE, S_DODGE, SIDE_AVOID, SIDE_LEFT, SIDE_RIGHT, ExploreCommand,
                              ExploreInputs)
from robotica.homing import HomeWaypoint, HomingDecision
from robotica.obstacle_fusion import VERDICT_BLOCKED, ObstacleView
from robotica.occupancy_grid import Pose
from robotica.search_types import MAX_FORWARD_SPEED, HomingConfig
from robotica.waypoint_follower import WaypointFollower

S_HOME = "VOLVER_SALIDA"
DONE_ARRIVED, FAIL_TIMEOUT, FAIL_NO_PLAN = "ARRIVED", "TIMEOUT", "NO_PLAN"
FAIL_INTERNAL = "INTERNAL"  # excepción dentro del navegador (no es «sin ruta»)
UNKNOWN_COST = 3.0  # multiplicador del coste de entrar en una celda desconocida
SLOW_PLAN_S = 0.05  # si el último plan tardó esto, los motores se paran antes de planificar de nuevo
DIRECT_GOAL = (HomeWaypoint(0.0, 0.0),)
REASON_TIME, REASON_BATTERY, REASON_EXTERNAL = "TIEMPO_AGOTADO", "BATERIA_BAJA", "PETICION_EXTERNA"
REASON_BATTERY_NODATA = "BATERIA_SIN_DATO"
_STEPS = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)))
Cell = tuple[int, int]


def plan_route(pose: tuple[float, float, float], occupied: list[tuple[float, float]], extent_cm: tuple[float, float],
               cell_cm: int, *, robot_radius_cm: float = 10.0, max_expansions: int = 3000,
               free: list[tuple[float, float]] | None = None) -> HomingDecision:
    """A* desde ``pose`` hasta (0, 0). Puntos de paso en coordenadas del runner (sin el de partida; el último es (0, 0)).

    ``free``: centros de las celdas CONOCIDAS como libres; el resto (si no está ocupado) es desconocido y cuesta
    ``UNKNOWN_COST`` veces más. ``None`` = sin información de lo conocido: todo cuesta lo mismo (como antes)."""
    width, height = math.ceil(extent_cm[0] / cell_cm), math.ceil(extent_cm[1] / cell_cm)
    ox, oy = extent_cm[0] / 2.0, extent_cm[1] / 2.0

    def to_cell(x: float, y: float) -> Cell:
        return math.floor((x + ox) / cell_cm), math.floor((y + oy) / cell_cm)

    start, goal = to_cell(pose[0], pose[1]), to_cell(0.0, 0.0)
    if not (0 <= start[0] < width and 0 <= start[1] < height):
        return HomingDecision(False, "FUERA_DEL_MAPA")
    reach = math.ceil(robot_radius_cm / cell_cm)
    blocked = _inflate({to_cell(x, y) for x, y in occupied}, reach)
    for centre in (start, goal):  # donde está el robot y la salida no están ocupadas (se sale de ahí o se llega ahí)
        blocked.difference_update({(centre[0] + dx, centre[1] + dy) for dx in range(-reach, reach + 1)
                                   for dy in range(-reach, reach + 1)})
    known = None if free is None else ({to_cell(x, y) for x, y in free} | {to_cell(x, y) for x, y in occupied})
    path = _astar(start, goal, blocked, width, height, max_expansions, known)
    if path is None:
        return HomingDecision(False, "NO_RUTA")
    if isinstance(path, str):
        return HomingDecision(False, path)
    points = _simplify(path)
    waypoints = [HomeWaypoint((x + 0.5) * cell_cm - ox, (y + 0.5) * cell_cm - oy) for x, y in points[1:]]
    return HomingDecision(True, "RUTA_ENCONTRADA", (*waypoints[:-1], HomeWaypoint(0.0, 0.0)) if waypoints
                          else (HomeWaypoint(0.0, 0.0),))


def _inflate(cells: set[Cell], reach: int) -> set[Cell]:
    return {(x + dx, y + dy) for x, y in cells for dx in range(-reach, reach + 1) for dy in range(-reach, reach + 1)}


def _astar(start: Cell, goal: Cell, blocked: set[Cell], width: int, height: int, max_expansions: int,
           known: set[Cell] | None = None) -> list[Cell] | str | None:
    def h(cell: Cell) -> float:  # octil: admisible con movimientos de 8 vecinos
        dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        return (dx + dy) + (math.sqrt(2) - 2.0) * min(dx, dy)

    queue: list[tuple[float, int, Cell]] = [(h(start), 0, start)]
    parent: dict[Cell, Cell | None] = {start: None}
    cost = {start: 0.0}
    closed: set[Cell] = set()
    expanded, tie = 0, 0
    while queue:
        _, _, current = heapq.heappop(queue)
        if current in closed:
            continue
        if current == goal:
            return _unwind(parent, goal)
        closed.add(current)
        expanded += 1
        if expanded > max_expansions:
            return "PLAN_DEMASIADO_LARGO"
        for dx, dy, step in _STEPS:
            nxt = (current[0] + dx, current[1] + dy)
            if not (0 <= nxt[0] < width and 0 <= nxt[1] < height) or nxt in blocked or nxt in closed:
                continue
            if dx and dy and ((current[0] + dx, current[1]) in blocked or (current[0], current[1] + dy) in blocked):
                continue  # sin cortar esquinas
            candidate = cost[current] + step * (UNKNOWN_COST if known is not None and nxt not in known else 1.0)
            if candidate < cost.get(nxt, math.inf):
                cost[nxt], parent[nxt] = candidate, current
                tie += 1
                heapq.heappush(queue, (candidate + h(nxt), tie, nxt))
    return None


def _unwind(parent: dict[Cell, Cell | None], end: Cell) -> list[Cell]:
    path = [end]
    while parent[path[-1]] is not None:
        path.append(parent[path[-1]])  # type: ignore[arg-type]
    return path[::-1]


def _simplify(path: list[Cell]) -> list[Cell]:
    """Deja solo los puntos donde cambia la dirección (más el primero y el último)."""
    if len(path) < 3:
        return path
    keep = [path[0]]
    for before, current, after in zip(path, path[1:], path[2:]):
        if (current[0] - before[0], current[1] - before[1]) != (after[0] - current[0], after[1] - current[1]):
            keep.append(current)
    keep.append(path[-1])
    return keep


@dataclass(frozen=True)
class HomeSignals:
    """Lo que el runner sabe en este ciclo y el navegador necesita (todo opcional: sin información = valores neutros)."""

    guard_blocked: bool = False
    stuck_hint: bool | None = None
    free_side: float | None = None
    range_degraded: bool = False


class HomeNavigator:
    """Una orden por ciclo hacia la salida. Nunca lanza: un fallo de planificación es «sin plan» y se cuenta."""

    def __init__(self, cfg: HomingConfig, *, now: float, reason: str, cruise: float,
                 occupied: Callable[[], list[tuple[float, float]] | None],
                 extent_cm: tuple[float, float], cell_cm: int, explorer: object, floor_tilt_deg: float = -20.0,
                 avoid_steer_deg: float = 15.0, log: Callable[[str], None] = lambda text: None,
                 planner: Callable[..., HomingDecision] = plan_route,
                 free: Callable[[], list[tuple[float, float]] | None] | None = None,
                 stop: Callable[[], object] = lambda: None, touch: Callable[[], object] = lambda: None,
                 perf: Callable[[], float] = time.perf_counter) -> None:
        self._cfg, self._started, self.reason = cfg, now, reason
        self._cruise = min(cruise, MAX_FORWARD_SPEED, cfg.max_speed)
        self._free, self._stop_motors, self._touch, self._perf = free, stop, touch, perf
        self._occupied, self._extent, self._cell = occupied, extent_cm, cell_cm
        self._explorer, self._tilt, self._log, self._planner = explorer, floor_tilt_deg, log, planner
        self._avoid_steer = avoid_steer_deg
        self._follower = WaypointFollower()
        self._waypoints: tuple[HomeWaypoint, ...] = ()
        self._index = 0
        self._need_plan = True
        self._next_replan = now
        self._plan_failures = 0
        self._dodging = False
        self.finished: str | None = None
        self._direct = False  # sin plan válido: rumbo directo a (0, 0) (reserva)
        self.plans = 0
        self.last_plan_cost = 0
        self.last_plan_s: float | None = None

    @property
    def elapsed_message(self) -> str:
        return f"vuelta por {self.reason}"

    @property
    def waypoints_left(self) -> int:
        return max(0, len(self._waypoints) - self._index)

    def step(self, now: float, pose: tuple[float, float, float], view: ObstacleView,
             signals: HomeSignals = HomeSignals()) -> ExploreCommand:
        try:
            return self._step(now, pose, view, signals)
        except Exception as error:  # noqa: BLE001 - el bucle de control no lanza por la vuelta: sin plan y parada honesta
            self._log(f"aviso: fallo en la vuelta a la salida ({type(error).__name__}: {str(error)[:60]})")
            self.finished = FAIL_INTERNAL
            return self._stop("fallo interno en la vuelta")

    def _step(self, now: float, pose: tuple[float, float, float], view: ObstacleView,
              signals: HomeSignals) -> ExploreCommand:
        if math.hypot(pose[0], pose[1]) <= self._cfg.arrival_cm:
            self.finished = DONE_ARRIVED
            return self._stop("posición estimada en la salida")
        if now - self._started >= self._cfg.max_return_s:
            self.finished = FAIL_TIMEOUT
            return self._stop(f"tiempo de vuelta agotado ({self._cfg.max_return_s:.0f} s)")
        dodge = self._dodge(now, view, signals)
        if dodge is not None:
            return dodge
        if self._need_plan or now >= self._next_replan:
            self._replan(now, pose)
        return self._follow_or_stop(pose, view, signals)

    # ---- esquiva (Explorer normal) ----
    def _dodge(self, now: float, view: ObstacleView, signals: HomeSignals) -> ExploreCommand | None:
        trigger = (self._dodging or view.verdict == VERDICT_BLOCKED or view.cliff is not None
                   or signals.guard_blocked or signals.stuck_hint is True)
        if not trigger:
            return None
        cmd = self._explorer.step(ExploreInputs(  # type: ignore[attr-defined]
            now, view, None, False, None, False, stuck_hint=signals.stuck_hint, guard_blocked=signals.guard_blocked,
            free_side=signals.free_side, range_degraded=signals.range_degraded))
        if cmd.action != A_ADVANCE or cmd.state != S_ADVANCE:
            # Esquiva (parar, atrás, girar...) u otra orden del Explorer: manda. Un AVANCE normal (confirmando un
            # posible obstáculo, o el final de la esquiva) se descarta: la vuelta sigue su plan, con el seguidor
            # parado mientras la vista esté BLOQUEADA.
            self._dodging = cmd.state == S_DODGE
            self._need_plan = True  # al terminar la esquiva hay otra pose y un mapa con el obstáculo
            return cmd
        self._dodging = False
        return None

    # ---- planificación ----
    def _plan(self, pose: tuple[float, float, float], radius_cm: float) -> HomingDecision | None:
        """Un intento de A*. Mide su coste: si el anterior fue lento para los motores ANTES de calcular y avisa al watchdog."""
        points = self._occupied()
        if points is None:
            return None
        extra: dict[str, object] = {}
        free = self._free() if self._free is not None else None
        if free is not None:
            extra["free"] = free
        if self.last_plan_s is None or self.last_plan_s >= SLOW_PLAN_S:
            self._stop_motors()  # el cálculo ocupa el hilo de control: con los motores en marcha sería ir a ciegas
        began = self._perf()
        try:
            return self._planner(pose, points, self._extent, self._cell, robot_radius_cm=radius_cm,
                                 max_expansions=self._cfg.max_expansions, **extra)
        finally:
            self.last_plan_s = self._perf() - began
            self._touch()

    def _accept(self, decision: HomingDecision | None, how: str = "") -> bool:
        if decision is None or not (decision.should_return and decision.waypoints):
            return False
        self._waypoints, self._index, self._plan_failures, self._direct = decision.waypoints, 0, 0, False
        self.plans += 1
        self.last_plan_cost = len(decision.waypoints)
        if how:
            self._log(f"aviso: plan de vuelta {how}")
        return True

    def _replan(self, now: float, pose: tuple[float, float, float]) -> bool:
        """True si hay plan utilizable (nuevo, el anterior o el rumbo directo). Con ``finished`` fijado: rendirse."""
        cfg = self._cfg
        self._need_plan = False
        self._next_replan = now + cfg.replan_s
        decision = self._plan(pose, cfg.robot_radius_cm)
        if self._accept(decision):
            return True
        self._plan_failures += 1
        why = "mapa no disponible" if decision is None else decision.reason
        if self._plan_failures == 1 or self._plan_failures % cfg.max_plan_failures == 0:  # sin inundar el log
            self._log(f"aviso: sin ruta a la salida ({why}), {self._plan_failures} seguidas")
        if self._plan_failures % cfg.max_plan_failures == 0 and self._accept(
                self._plan(pose, 0.0), "sin holgura alrededor de los obstáculos"):
            return True  # antes de rendirse: sin holgura
        if self._plan_failures >= cfg.max_plan_failures:
            if not cfg.direct_fallback:
                self.finished = FAIL_NO_PLAN
                return False
            self._use_direct()  # el plan viejo ya no sirve y no hay nuevo: rumbo directo
            return True
        if not self._waypoints:
            if cfg.direct_fallback:
                self._use_direct()  # mientras se reintenta no se queda parado: rumbo directo
                return True
            return False  # sin plan todavía: parado hasta el siguiente intento
        return True  # se conserva el plan anterior hasta el siguiente intento

    def _use_direct(self) -> None:
        if not self._direct:
            self._log("aviso: sin plan; voy con rumbo directo a la salida (esquivando lo que vea)")
        self._waypoints, self._index, self._direct = DIRECT_GOAL, 0, True

    # ---- seguimiento ----
    def _follow_or_stop(self, pose: tuple[float, float, float], view: ObstacleView, signals: HomeSignals
                        ) -> ExploreCommand:
        if self.finished or not self._waypoints:
            return self._stop("sin plan de vuelta")
        last = len(self._waypoints) - 1
        while self._index < last and math.hypot(self._waypoints[self._index].x_cm - pose[0],
                                                self._waypoints[self._index].y_cm - pose[1]
                                                ) <= self._cfg.waypoint_reach_cm:
            self._index += 1
        target = self._waypoints[self._index]
        speed, steer, arrived = self._follower.step(Pose(*pose), Waypoint(target.x_cm, target.y_cm))
        if arrived and self._index < last:
            self._index += 1
        steer = self._avoid(view, steer)
        cap = self._cruise * self._cfg.speed_factor * max(0.0, view.speed_factor)
        speed = min(speed, cap)
        if signals.range_degraded:
            speed = min(speed, self._cruise * self._cfg.speed_factor * 0.7)
        reason = f"{self.elapsed_message}: punto {self._index + 1}/{len(self._waypoints)} ({target.x_cm:.0f}, {target.y_cm:.0f})"
        if speed <= 0.0:
            return ExploreCommand(A_STOP, 0.0, 0.0, (0.0, self._tilt), S_HOME, reason)
        return ExploreCommand(A_ADVANCE, speed, steer, (0.0, self._tilt), S_HOME, reason)

    def _avoid(self, view: ObstacleView, steer: float) -> float:
        """Como el Explorer al avanzar: lo que la cámara ve a un lado (o bloqueando con lado claro) pesa más que el rumbo."""
        vision = view.vision
        if vision is None:
            return steer
        if vision.blocked is True and vision.side_hint in (SIDE_LEFT, SIDE_RIGHT):
            return -self._avoid_steer if vision.side_hint == SIDE_LEFT else self._avoid_steer
        if vision.blocked is not True and max(vision.left, vision.right) >= SIDE_AVOID:
            return math.copysign(self._avoid_steer, 1.0 if vision.left > vision.right else -1.0)
        return steer

    def _stop(self, reason: str) -> ExploreCommand:
        return ExploreCommand(A_STOP, 0.0, 0.0, (0.0, self._tilt), S_HOME, reason)
