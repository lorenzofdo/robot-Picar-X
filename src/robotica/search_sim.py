"""Mundo 2D simulado para el modo BÚSQUEDA (sin hardware, sin robot_hat).

Sala de ~400x300 cm con paredes, obstáculos ALTOS (los ve el ultrasonido y la cámara),
obstáculos BAJOS (solo la cámara), residuos con categoría y dificultad, tramos donde el
ultrasonido falla y un rincón en U. Convención: x hacia delante al arrancar, y a la
izquierda, rumbo antihorario; dirección positiva = derecha (como el robot real).

Qué simula: cinemática de bicicleta, ultrasonido con ruido, fallos aleatorios, apagones por
zona y pérdida de eco al incidir muy oblicuo en una pared; cámara sintética (suelo uniforme
más manchas con perspectiva sencilla). Mide la separación REAL robot-obstáculo.
No simula: deslizamiento, luz, ni la cámara real. Es un ensayo de LÓGICA, no de física.
"""

from __future__ import annotations

import math
import random
import threading
import time
from dataclasses import dataclass, replace
from typing import Callable

from robotica.camera_grabber import Frame

MAX_STEER_DEG = 25.0
WHEELBASE_CM = 9.5
SENSOR_AHEAD_CM = 12.0
BODY_FRONT_CM, BODY_REAR_CM, BODY_HALF_W_CM = 14.0, -9.0, 8.0
SERVO_TAU_S = 0.08
SUBSTEP_S = 0.02
US_MAX_CM, US_MIN_CM, US_NOISE_CM = 300.0, 2.0, 0.5
US_MAX_INCIDENCE_DEG = 62.0
FRAME_SIZE = (64, 48)
FOV_DEG = 90.0
VIEW_RANGE_CM = 90.0
RESIDUE_SIZE_CM = 10.0
RESIDUE_VISIBLE_CM = VIEW_RANGE_CM
FLOOR_RGB = (190, 190, 190)
COLORS = {"alto": (95, 80, 70), "bajo": (115, 90, 55), "pared": (100, 100, 112), "residuo": (40, 60, 205)}


@dataclass(frozen=True)
class Rect:
    x0: float
    y0: float
    x1: float
    y1: float

    def corners(self) -> tuple[tuple[float, float], ...]:
        return ((self.x0, self.y0), (self.x1, self.y0), (self.x1, self.y1), (self.x0, self.y1))

    def contains(self, x: float, y: float) -> bool:
        return self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1


@dataclass(frozen=True)
class SimResidue:
    x: float
    y: float
    category: str
    dubious: bool = False

    def rect(self) -> Rect:
        half = RESIDUE_SIZE_CM / 2.0
        return Rect(self.x - half, self.y - half, self.x + half, self.y + half)


@dataclass(frozen=True)
class SearchWorldConfig:
    room: Rect = Rect(-30.0, -150.0, 370.0, 150.0)
    tall: tuple[Rect, ...] = ()
    low: tuple[Rect, ...] = ()
    residues: tuple[SimResidue, ...] = ()
    blackouts: tuple[Rect, ...] = ()  # tramos donde el ultrasonido siempre falla
    invalid_prob: float = 0.0
    cm_s: float = 25.0  # cm/s a velocidad 1,0
    accelerate: float = 1.0
    start: tuple[float, float, float] = (0.0, 0.0, 0.0)  # x, y del sensor y rumbo en grados
    seed: int = 1
    # Escenarios de fallo (ver SCENARIOS): todo en segundos de tiempo SIMULADO desde el arranque.
    vanishing: tuple[tuple[Rect, float], ...] = ()  # obstáculos ALTOS que desaparecen en t (s)
    stuck_from_s: float | None = None  # desde t (s) las ruedas no avanzan hacia delante (alfombra)...
    stuck_release_back_s: float = 2.0  # ...hasta acumular esta marcha atrás ordenada (s)
    us_dead: bool = False  # el ultrasonido siempre devuelve None
    # Valores por defecto = comportamiento anterior (barridos antiguos comparables):
    # cono total 20 grados (rayos 0 y +-10) y suelo liso. Lo nuevo es opcional.
    us_cone_deg: float = 20.0  # apertura total del cono del ultrasonido
    floor_texture: str = "liso"  # "moteado" añade textura reproducible al suelo

    def __post_init__(self) -> None:
        if not 0.0 <= self.invalid_prob <= 1.0:
            raise ValueError("invalid_prob debe estar en [0, 1]")
        if self.cm_s <= 0 or self.accelerate < 1.0:
            raise ValueError("cm_s > 0 y accelerate >= 1")
        if not 1.0 <= self.us_cone_deg <= 45.0 or self.floor_texture not in {"liso", "moteado"}:
            raise ValueError("cono o textura no válidos")


def u_corner(x_back: float = 310.0, depth: float = 70.0, half_width: float = 56.0) -> tuple[Rect, ...]:
    """Rincón en U abierto hacia -x: pared del fondo y dos brazos de 8 cm de grosor."""
    return (Rect(x_back - 10, -half_width - 8, x_back, half_width + 8),
            Rect(x_back - depth, half_width, x_back, half_width + 8),
            Rect(x_back - depth, -half_width - 8, x_back, -half_width))


def default_layout(*, invalid_prob: float = 0.3, accelerate: float = 1.0, seed: int = 1) -> SearchWorldConfig:
    """Sala de ensayo: caja alta frente a la salida, bajos, 3 residuos (uno dudoso), U y tramo ciego."""
    return SearchWorldConfig(
        tall=(Rect(70, -12, 90, 12), Rect(200, -100, 225, -72)) + u_corner(),
        low=(Rect(140, 30, 160, 44), Rect(30, -80, 48, -66)),
        residues=(SimResidue(120, -60, "plastico"), SimResidue(170, 100, "vidrio", True),
                  SimResidue(50, 105, "metal")),
        blackouts=(Rect(100, -150, 160, -30),), invalid_prob=invalid_prob, accelerate=accelerate, seed=seed)


CELL_CM = 20.0  # celda de cobertura


def _scenario(name: str, invalid_prob: float, accelerate: float, seed: int, **fields: object) -> SearchWorldConfig:
    return SearchWorldConfig(invalid_prob=invalid_prob, accelerate=accelerate, seed=seed, **fields)  # type: ignore[arg-type]


def _rincon_u(invalid_prob: float, accelerate: float, seed: int) -> SearchWorldConfig:
    """Pasillo en U largo y estrecho abierto hacia atrás: delante solo hay fondo, sin salida."""
    return _scenario("rincon_u", invalid_prob, accelerate, seed, tall=u_corner(x_back=270.0, depth=170.0, half_width=48.0),
                     residues=(SimResidue(60, 105, "metal"), SimResidue(180, -110, "plastico")))


def _caja_baja_lateral(invalid_prob: float, accelerate: float, seed: int) -> SearchWorldConfig:
    """Obstáculos bajos (invisibles al ultrasonido) a ambos lados del recorrido recto."""
    return _scenario("caja_baja_lateral", invalid_prob, accelerate, seed,
                     low=(Rect(60, 22, 85, 42), Rect(130, -48, 155, -26), Rect(210, 20, 235, 40)),
                     residues=(SimResidue(180, 90, "plastico"), SimResidue(90, -90, "vidrio", True)))


def _rueda_bloqueada(invalid_prob: float, accelerate: float, seed: int) -> SearchWorldConfig:
    """A los 30 s las ruedas dejan de avanzar (alfombra) y el ultrasonido da None hasta que se retrocede 2 s."""
    return _scenario("rueda_bloqueada", invalid_prob, accelerate, seed, stuck_from_s=30.0,
                     tall=(Rect(200, -100, 225, -72),), low=(Rect(140, 30, 160, 44),),
                     residues=(SimResidue(120, -60, "plastico"), SimResidue(50, 105, "metal")))


def _obstaculo_retirado(invalid_prob: float, accelerate: float, seed: int) -> SearchWorldConfig:
    """Un muro a todo lo ancho a 60 cm de la salida que desaparece a los 45 s: no vale rendirse ni esperar quieto."""
    return _scenario("obstaculo_retirado", invalid_prob, accelerate, seed,
                     vanishing=((Rect(60, -150, 80, 150), 45.0),),
                     residues=(SimResidue(30, 100, "metal"), SimResidue(200, 0, "plastico"),
                               SimResidue(250, -100, "vidrio", True)))


def _ultrasonido_roto(invalid_prob: float, accelerate: float, seed: int) -> SearchWorldConfig:
    """Ultrasonido siempre None: solo la cámara protege."""
    base = default_layout(invalid_prob=invalid_prob, accelerate=accelerate, seed=seed)
    return replace(base, us_dead=True)


def _defecto(invalid_prob: float, accelerate: float, seed: int) -> SearchWorldConfig:
    return default_layout(invalid_prob=invalid_prob, accelerate=accelerate, seed=seed)


SCENARIOS: dict[str, Callable[[float, float, int], SearchWorldConfig]] = {
    "defecto": _defecto, "rincon_u": _rincon_u, "caja_baja_lateral": _caja_baja_lateral,
    "rueda_bloqueada": _rueda_bloqueada, "obstaculo_retirado": _obstaculo_retirado,
    "ultrasonido_roto": _ultrasonido_roto}


def scenario_layout(name: str, *, invalid_prob: float = 0.3, accelerate: float = 1.0, seed: int = 1) -> SearchWorldConfig:
    """Mundo del escenario ``name`` (reproducible por ``seed``). ValueError si no existe."""
    if name not in SCENARIOS:
        raise ValueError(f"escenario desconocido {name!r}; válidos: {', '.join(SCENARIOS)}")
    return SCENARIOS[name](invalid_prob, accelerate, seed)


def _ray_rect(ox: float, oy: float, dx: float, dy: float, rect: Rect) -> float | None:
    tmin, tmax = 0.0, math.inf
    for o, d, lo, hi in ((ox, dx, rect.x0, rect.x1), (oy, dy, rect.y0, rect.y1)):
        if abs(d) < 1e-9:
            if not lo <= o <= hi:
                return None
            continue
        t1, t2 = (lo - o) / d, (hi - o) / d
        tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    return tmin if tmin <= tmax and tmax >= 0 else None


def _ray_room(ox: float, oy: float, dx: float, dy: float, room: Rect) -> tuple[float, float]:
    """(distancia, grados de incidencia respecto a la normal de la pared) al límite de la sala."""
    best, incidence = math.inf, 0.0
    for d, o, lo, hi, normal_axis in ((dx, ox, room.x0, room.x1, dx), (dy, oy, room.y0, room.y1, dy)):
        if abs(d) < 1e-9:
            continue
        t = ((hi if d > 0 else lo) - o) / d
        if 0 <= t < best:
            best, incidence = t, math.degrees(math.acos(min(1.0, abs(normal_axis))))
    return best, incidence


def _point_rect_distance(px: float, py: float, rect: Rect) -> float:
    dx = max(rect.x0 - px, 0.0, px - rect.x1)
    dy = max(rect.y0 - py, 0.0, py - rect.y1)
    return math.hypot(dx, dy)


class SearchWorld:
    """Robot + sala. Sirve de ``drive`` (adelante, atrás, parar), ``steering`` y servo de cámara."""

    def __init__(self, config: SearchWorldConfig, *, clock: Callable[[], float] = time.monotonic) -> None:
        self.config = config
        self._clock = clock
        self._lock = threading.RLock()
        self._rng = random.Random(config.seed)
        sx, sy, heading = config.start
        self._theta = math.radians(heading)
        self._rx = sx - SENSOR_AHEAD_CM * math.cos(self._theta)
        self._ry = sy - SENSOR_AHEAD_CM * math.sin(self._theta)
        self._speed_cmd, self._steer_cmd, self._steer_actual = 0.0, 0.0, 0.0
        self._pan = 0.0
        self._time = clock()
        self.collisions = 0  # pasos de simulación bloqueados por un choque
        self.collision_events: list[tuple[float, float, float, float]] = []  # (x, y, rumbo, velocidad) de cada choque
        self._in_contact = False
        self.travelled_cm = 0.0
        # Contador de odometría (|velocidad| * dt) aunque el chasis esté en contacto: NO simula
        # deslizamiento de ruedas, solo permite comparar lo ordenado con lo recorrido (travelled_cm).
        self.odometry_cm = 0.0
        self.min_clearance_cm = math.inf
        self.low_min_clearance_cm = math.inf
        self.orders: list[tuple[str, float]] = []
        self.sim_time_s = 0.0  # tiempo simulado transcurrido (solo avanza en update)
        self._stuck_released = False
        self._back_s = 0.0
        self.visited_cells: set[tuple[int, int]] = set()
        self._mark_visited(self._rx, self._ry, self._theta)

    # --- órdenes -----------------------------------------------------------------
    def drive_forward(self, speed_fraction: float) -> None:
        self._set_speed("DRIVE", speed_fraction, 1.0)

    def drive_backward(self, speed_fraction: float) -> None:
        self._set_speed("BACK", speed_fraction, -1.0)

    def _set_speed(self, kind: str, fraction: float, sign: float) -> None:
        if isinstance(fraction, bool) or not 0 < float(fraction) <= 1:
            raise ValueError("speed_fraction debe estar en (0, 1]")
        with self._lock:
            self.update()
            self._speed_cmd = sign * float(fraction)
            self.orders.append((kind, float(fraction)))

    def stop(self) -> None:
        with self._lock:
            self.update()
            self._speed_cmd = 0.0
            self.orders.append(("STOP", 0.0))

    def set_steering(self, angle_deg: float) -> None:
        if not math.isfinite(angle_deg):
            raise ValueError("angle_deg debe ser finito")
        with self._lock:
            self.update()
            self._steer_cmd = max(-MAX_STEER_DEG, min(MAX_STEER_DEG, float(angle_deg)))

    def center(self) -> None:
        self.set_steering(0.0)

    def set_pan(self, deg: float) -> None:
        self._pan = float(deg)

    def set_tilt(self, deg: float) -> None:
        return None

    def park(self) -> None:
        self._pan = 0.0

    # --- física --------------------------------------------------------------------
    @property
    def speed_cm_s(self) -> float:
        return self._speed_cmd * self.config.cm_s * self.config.accelerate

    def pose(self) -> tuple[float, float, float]:
        """(x, y, rumbo grados) del sensor delantero."""
        with self._lock:
            self.update()
            return (*self._sensor_point(self._rx, self._ry, self._theta), math.degrees(self._theta))

    def update(self) -> None:
        with self._lock:
            now = self._clock()
            elapsed = min(max(0.0, now - self._time), 5.0)
            self._time = now
            steps = max(1, math.ceil(elapsed / SUBSTEP_S)) if elapsed > 0 else 0
            for _ in range(steps):
                self._step(elapsed / steps)

    def _step(self, dt: float) -> None:
        self._steer_actual += (1.0 - math.exp(-dt / SERVO_TAU_S)) * (self._steer_cmd - self._steer_actual)
        self.sim_time_s += dt
        v = self.speed_cm_s
        if v == 0:
            return
        self.odometry_cm += abs(v) * dt
        if self.wheel_stuck:
            if v < 0:
                self._back_s += dt
                self._stuck_released = self._back_s >= self.config.stuck_release_back_s
            return
        theta = self._theta - v / WHEELBASE_CM * math.tan(math.radians(self._steer_actual)) * dt
        rx, ry = self._rx + v * math.cos(theta) * dt, self._ry + v * math.sin(theta) * dt
        clearance, low = self._clearance(rx, ry, theta)
        if clearance <= 0.0:
            self.collisions += 1
            if not self._in_contact:
                x, y = self._sensor_point(self._rx, self._ry, self._theta)
                self.collision_events.append((round(x), round(y), round(math.degrees(self._theta)), v))
            self._in_contact = True
            return
        self._in_contact = False
        self._rx, self._ry, self._theta = rx, ry, theta
        self._mark_visited(rx, ry, theta)
        self.travelled_cm += abs(v) * dt
        self.min_clearance_cm = min(self.min_clearance_cm, clearance)
        self.low_min_clearance_cm = min(self.low_min_clearance_cm, low)

    @property
    def wheel_stuck(self) -> bool:
        """True si el escenario «rueda_bloqueada» tiene al robot atrapado ahora mismo."""
        start = self.config.stuck_from_s
        return start is not None and not self._stuck_released and self.sim_time_s >= start

    def _tall_now(self) -> tuple[Rect, ...]:
        gone = tuple(rect for rect, until in self.config.vanishing if self.sim_time_s < until)
        return self.config.tall + gone

    def _mark_visited(self, rx: float, ry: float, theta: float) -> None:
        mid = (BODY_FRONT_CM + BODY_REAR_CM) / 2.0  # centro del chasis
        x, y = rx + mid * math.cos(theta), ry + mid * math.sin(theta)
        room = self.config.room
        if room.contains(x, y):
            self.visited_cells.add((math.floor((x - room.x0) / CELL_CM), math.floor((y - room.y0) / CELL_CM)))

    def coverage_fraction(self) -> float:
        """Fracción de celdas de 20 cm de la sala pisadas por el centro del chasis."""
        room = self.config.room
        total = math.ceil((room.x1 - room.x0) / CELL_CM) * math.ceil((room.y1 - room.y0) / CELL_CM)
        return len(self.visited_cells) / max(1, total)

    @staticmethod
    def _sensor_point(rx: float, ry: float, theta: float) -> tuple[float, float]:
        return rx + SENSOR_AHEAD_CM * math.cos(theta), ry + SENSOR_AHEAD_CM * math.sin(theta)

    def _body_corners(self, rx: float, ry: float, theta: float) -> list[tuple[float, float]]:
        c, s = math.cos(theta), math.sin(theta)
        return [(rx + fx * c - fy * s, ry + fx * s + fy * c) for fx in (BODY_REAR_CM, BODY_FRONT_CM)
                for fy in (-BODY_HALF_W_CM, BODY_HALF_W_CM)]

    def _clearance(self, rx: float, ry: float, theta: float) -> tuple[float, float]:
        """(separación mínima a cualquier cosa, separación mínima a los obstáculos bajos), en cm."""
        corners = self._body_corners(rx, ry, theta)
        room = self.config.room
        best = min(min(x - room.x0, room.x1 - x, y - room.y0, room.y1 - y) for x, y in corners)
        low_best = math.inf
        for rect in self._tall_now() + self.config.low:
            distance = self._body_to_rect(rx, ry, theta, corners, rect)
            best = min(best, distance)
            if rect in self.config.low:
                low_best = min(low_best, distance)
        return best, low_best

    @staticmethod
    def _body_to_rect(rx: float, ry: float, theta: float, corners: list[tuple[float, float]], rect: Rect) -> float:
        if any(rect.contains(x, y) for x, y in corners):
            return 0.0
        best = min(_point_rect_distance(x, y, rect) for x, y in corners)
        c, s = math.cos(theta), math.sin(theta)
        body = Rect(BODY_REAR_CM, -BODY_HALF_W_CM, BODY_FRONT_CM, BODY_HALF_W_CM)
        for px, py in rect.corners():
            lx, ly = (px - rx) * c + (py - ry) * s, -(px - rx) * s + (py - ry) * c
            best = min(best, _point_rect_distance(lx, ly, body))
        return best

    # --- ultrasonido ---------------------------------------------------------------
    def read_distance(self) -> float | None:
        """cm o None si el eco falla (aleatorio, apagón de zona o pared muy oblicua)."""
        with self._lock:
            self.update()
            sx, sy = self._sensor_point(self._rx, self._ry, self._theta)
            if self.config.us_dead or self.wheel_stuck or any(b.contains(sx, sy) for b in self.config.blackouts):
                return None
            if self._rng.random() < self.config.invalid_prob:
                return None
            hits = [h for beam in self._beam_offsets() if (h := self._beam(sx, sy, beam)) is not None]
            if not hits or min(hits) > US_MAX_CM:
                return None
            return round(max(US_MIN_CM, min(hits) + self._rng.uniform(-US_NOISE_CM, US_NOISE_CM)), 1)

    def _beam_offsets(self) -> tuple[float, float, float]:
        half = self.config.us_cone_deg / 2.0
        return (0.0, -half, half)

    def _beam(self, sx: float, sy: float, offset_deg: float) -> float | None:
        angle = self._theta + math.radians(offset_deg)
        dx, dy = math.cos(angle), math.sin(angle)
        hits = [t for rect in self._tall_now() if (t := _ray_rect(sx, sy, dx, dy, rect)) is not None]
        wall, incidence = _ray_room(sx, sy, dx, dy, self.config.room)
        if incidence <= US_MAX_INCIDENCE_DEG:
            hits.append(wall)
        return min(hits) if hits else None

    # --- cámara ----------------------------------------------------------------------
    def visible_residue(self) -> SimResidue | None:
        """Residuo más cercano dentro del cono de la cámara (verdad del mundo para los dobles)."""
        with self._lock:
            self.update()
            sx, sy = self._sensor_point(self._rx, self._ry, self._theta)
            facing = self._theta - math.radians(self._pan)
            best: tuple[float, SimResidue] | None = None
            for residue in self.config.residues:
                dist = math.hypot(residue.x - sx, residue.y - sy)
                bearing = (math.atan2(residue.y - sy, residue.x - sx) - facing + math.pi) % (2 * math.pi) - math.pi
                if dist <= RESIDUE_VISIBLE_CM and abs(math.degrees(bearing)) <= FOV_DEG / 2 and (
                        best is None or dist < best[0]):
                    best = (dist, residue)
            return None if best is None else best[1]

    def grab_frame(self) -> Frame:
        with self._lock:
            self.update()
            width, height = FRAME_SIZE
            sx, sy = self._sensor_point(self._rx, self._ry, self._theta)
            facing = self._theta - math.radians(self._pan)
            data = self._floor_pixels(width, height, sx, sy, facing)
            for col in range(width):
                offset = ((width - 1) / 2.0 - col) / width * math.radians(FOV_DEG)
                hit = self._column_hit(sx, sy, facing + offset)
                if hit is not None:
                    self._paint(data, col, width, height, *hit)
            return Frame(width, height, bytes(data), self._time)

    def _floor_pixels(self, width: int, height: int, sx: float, sy: float, facing: float) -> bytearray:
        data = bytearray(bytes(FLOOR_RGB) * (width * height))
        if self.config.floor_texture == "liso":
            return data
        for row in range(height):
            for col in range(width):
                depth, lateral = (height - row) * 2.0, (col - width / 2) * 2.0
                x = int(sx + depth * math.cos(facing) - lateral * math.sin(facing))
                y = int(sy + depth * math.sin(facing) + lateral * math.cos(facing))
                shade = ((x * 17 + y * 31 + self.config.seed * 13) % 19) - 9
                offset = (row * width + col) * 3
                data[offset:offset + 3] = bytes(max(0, min(255, c + shade)) for c in FLOOR_RGB)
        return data

    def _column_hit(self, sx: float, sy: float, angle: float) -> tuple[float, str] | None:
        dx, dy = math.cos(angle), math.sin(angle)
        hits: list[tuple[float, str]] = []
        for kind, rects in (("alto", self._tall_now()), ("bajo", self.config.low),
                            ("residuo", tuple(r.rect() for r in self.config.residues))):
            hits.extend((t, kind) for rect in rects if (t := _ray_rect(sx, sy, dx, dy, rect)) is not None)
        wall, _ = _ray_room(sx, sy, dx, dy, self.config.room)
        hits.append((wall, "pared"))
        nearest = min(hits)
        return nearest if nearest[0] <= VIEW_RANGE_CM else None

    @staticmethod
    def _paint(data: bytearray, col: int, width: int, height: int, distance: float, kind: str) -> None:
        d = max(distance, 1.0)
        base = 24.0 + 560.0 / d
        size = (150.0 if kind == "residuo" else 500.0 if kind == "bajo" else 900.0) / d
        top, bottom = max(0, int(base - size)), min(height - 1, int(base))
        color = bytes(COLORS[kind])
        for row in range(top, bottom + 1):
            offset = (row * width + col) * 3
            data[offset:offset + 3] = color
