"""Memoria corta de obstáculos y vigilante de la huella del chasis (modo búsqueda).

El ultrasonido y la cámara solo ven un cono delante; al girar o esquivar, los costados y las
esquinas del chasis barren zonas que ya nadie mira. Aquí se guardan unos segundos los puntos que
se vieron (en la pose estimada de la odometría, convención del MAPA: x, y a la derecha, rumbo
horario) y ``MotionGuard`` comprueba que la huella barrida por el chasis al ejecutar una orden
(modelo de bicicleta) no pasa a menos de un margen de ellos. Si pasa, prueba otra dirección, la
reduce la velocidad o PARA. NUNCA invierte el sentido: un avance vetado no se convierte en marcha atrás a
ciegas (sin sensor trasero) ni una marcha atrás vetada en avance (con precipicio sería caer). El punto de la pose
es el eje trasero. Solo AÑADE cautela: nunca desbloquea nada ni consulta a la API.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from robotica.explore import A_ADVANCE, A_BACK, A_STOP, A_TURN, ExploreCommand

WHEELBASE_CM = 9.5
SENSOR_AHEAD_CM = 12.0  # del eje trasero al ultrasonido
BODY_REAR_CM, BODY_FRONT_CM, BODY_HALF_W_CM = -10.0, 15.0, 8.5  # chasis ~25 x 17 cm (con holgura)
SIDE_COLUMN_DEG = 30.0  # rumbo de las columnas laterales de la cámara respecto a su eje
MIN_SIDE_FRACTION = 0.05
MAX_STEER_DEG = 25.0
FULL_FRAME_SCORE = 0.8  # = BLIND_CLOSE_SCORE de explore: la cámara ve el obstáculo llenando la imagen
UNOBSERVED_STEER_DELTA_DEG = 5.0  # cambio de dirección a partir del cual el avance se considera «nuevo»
WING_CM = 4.0  # un eco es un punto: se supone el obstáculo al menos así de ancho a cada lado

ARC_REACH_MAX_CM = 45.0  # recorrido máximo que se mira por arco (``arc_free_cm``)
ARC_STEER_DEG = MAX_STEER_DEG

Pose = tuple[float, float, float]


@dataclass(frozen=True)
class MemoryConfig:
    ttl_s: float = 6.0  # puntos de la cámara (aproximados)
    ttl_range_s: float = 40.0  # puntos del ultrasonido (medidos): duran más
    margin_cm: float = 5.0  # separación mínima exigida entre la huella y un punto recordado
    slow_margin_cm: float = 8.0  # por debajo se reduce la velocidad
    slow_factor: float = 0.5  # multiplicador de velocidad en el borde de la zona de parada (sube linealmente a 1 en slow_margin_cm)
    look_ahead_cm: float = 10.0
    step_cm: float = 2.0
    maneuver_look_ahead_cm: float = 4.0  # a velocidad de maniobra el chasis avanza ~0,4 cm por ciclo: basta mirar esto por delante
    creep_margin_cm: float = 7.0  # reptando se exige MÁS holgura que en marcha normal (la memoria puede ir algo desfasada)
    maneuver_max_speed: float = 0.0  # 0 = reptar DESACTIVADO (por defecto: causó un roce con la pared en el barrido); 0,31 = giros de maniobra
    max_points: int = 120
    max_range_cm: float = 130.0  # puntos más lejos del robot no cuentan
    back_speed: float = 0.3
    min_speed: float = 0.2
    hard_margin_cm: float = 3.5  # si ninguna opción llega al margen, la mejor que supere esto (despacio)
    ttl_side_s: float = 8.0  # lo que la cámara ve a los lados persiste algo más (6 s). Con 14 s saturaba la memoria y daba roces
    ray_ttl_s: float = 5.0  # cuánto cuenta un «ya miré hacia ahí»
    ray_half_fov_deg: float = 28.0  # semiapertura de lo observado por cámara o ultrasonido
    ray_origin_cm: float = 25.0  # el sitio desde el que se miró no puede estar más lejos que esto
    full_frame_cm: float = 20.0  # distancia supuesta a un obstáculo que llena la imagen aunque el eco diga más lejos
    ray_depth_cm: float = 14.0  # alcance mínimo observado para dar por vista la zona a la que se avanzaría
    clear_enabled: bool = False  # DESACTIVADO por defecto: en el e2e acercó el chasis a 2,4 cm de una pared y no mejoró el barrido
    clear_half_beam_deg: float = 5.0  # semiapertura del haz del ultrasonido que da por libre lo de delante
    clear_margin_cm: float = 20.0  # un punto solo se borra si el eco llega al menos esto MÁS lejos que él
    clear_confirm: int = 5  # lecturas lejanas coincidentes (en ``clear_window_s``) que hacen falta para borrarlo
    clear_window_s: float = 1.5
    cliff_ttl_s: float = 600.0  # un precipicio (borde del suelo) se recuerda mucho más que un obstáculo: no se mueve
    cliff_ahead_cm: float = 17.0  # del eje trasero al borde detectado por los grises delanteros (morro a 15 cm + 2)
    cliff_half_width_cm: float = 8.0  # el borde tiene ancho: puntos a este lado y al otro
    max_cliff_points: int = 40


def _rect_distance(px: float, py: float) -> float:
    dx = max(BODY_REAR_CM - px, 0.0, px - BODY_FRONT_CM)
    dy = max(-BODY_HALF_W_CM - py, 0.0, py - BODY_HALF_W_CM)
    return math.hypot(dx, dy)


def _advance(pose: Pose, steer_deg: float, ds: float) -> Pose:
    """Pose tras recorrer ``ds`` cm (negativo = marcha atrás) con la dirección dada (+ = derecha = rumbo horario)."""
    x, y, heading = pose
    dtheta = ds * math.tan(math.radians(steer_deg)) / WHEELBASE_CM
    mid = math.radians(heading) + dtheta / 2.0
    return x + ds * math.cos(mid), y + ds * math.sin(mid), heading + math.degrees(dtheta)


class ObstacleMemory:
    def __init__(self, config: MemoryConfig = MemoryConfig()) -> None:
        self._cfg = config
        self._points: list[tuple[float, float, float]] = []  # x, y, caducidad
        self._rays: list[tuple[float, float, float, float, float]] = []  # (caducidad, x, y, rumbo, alcance)
        self._range_xy: set[tuple[float, float]] = set()  # puntos medidos por el ultrasonido (los únicos que un eco libre borra)
        self._contra: dict[tuple[float, float], tuple[int, float]] = {}  # punto -> (lecturas que lo contradicen, última)
        self._cliffs: list[tuple[float, float, float]] = []  # x, y, caducidad: aparte, no los desplaza ni los borra nada

    def __len__(self) -> int:
        return len(self._points) + len(self._cliffs)

    @property
    def cliff_ahead_cm(self) -> float:
        return self._cfg.cliff_ahead_cm

    def add_cliff(self, now: float, pose: Pose) -> None:
        """Recuerda un precipicio delante del chasis (``pose`` = eje trasero) con TTL largo. No lo borran ni el olvido de la
        recuperación, ni la saturación de puntos normales, ni un eco libre: el borde sigue ahí aunque el detector ya no lo vea."""
        if not all(math.isfinite(v) for v in pose):
            return
        cfg = self._cfg
        fresh = [c for c in self._cliffs if c[2] >= now]
        for offset in (-cfg.cliff_half_width_cm, 0.0, cfg.cliff_half_width_cm):
            heading = math.radians(pose[2])
            x = pose[0] + cfg.cliff_ahead_cm * math.cos(heading) - offset * math.sin(heading)
            y = pose[1] + cfg.cliff_ahead_cm * math.sin(heading) + offset * math.cos(heading)
            fresh = [c for c in fresh if math.hypot(c[0] - x, c[1] - y) > 3.0]
            fresh.append((x, y, now + cfg.cliff_ttl_s))
        self._cliffs = fresh[-cfg.max_cliff_points:]

    def add(self, now: float, x: float, y: float, *, ttl_s: float | None = None, measured: bool = False) -> None:
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        kept = [p for p in self._points if p[2] >= now and math.hypot(p[0] - x, p[1] - y) > 3.0]
        kept.append((x, y, now + (self._cfg.ttl_s if ttl_s is None else ttl_s)))
        self._points = kept[-self._cfg.max_points:]
        if measured:
            self._range_xy.add((x, y))
        if len(self._range_xy) > 2 * self._cfg.max_points:  # solo los que siguen en la memoria
            alive = {(p[0], p[1]) for p in self._points}
            self._range_xy &= alive
            self._contra = {k: v for k, v in self._contra.items() if k in alive}

    def _clear_seen_free(self, now: float, sx: float, sy: float, heading: float, distance_cm: float) -> None:
        """Un eco que llega bastante MÁS lejos que un punto medido por el ultrasonido, dentro del haz y de forma sostenida
        (varias lecturas seguidas), lo desmiente: el obstáculo ya no está (retirado) y esperar a que caduque (40 s) dejaba al
        guardián vetando maniobras contra una pared fantasma. Lo visto solo por la cámara (bajo, invisible al eco) no se toca."""
        cfg = self._cfg
        if not cfg.clear_enabled:
            return
        gone = []
        for px, py, expiry in self._points:
            if (px, py) not in self._range_xy or expiry < now:
                continue
            dx, dy = px - sx, py - sy
            off = abs((math.degrees(math.atan2(dy, dx)) - heading + 180.0) % 360.0 - 180.0)
            if off > cfg.clear_half_beam_deg or math.hypot(dx, dy) > distance_cm - cfg.clear_margin_cm:
                continue
            count, last = self._contra.get((px, py), (0, now))
            count = count + 1 if now - last <= cfg.clear_window_s else 1
            self._contra[(px, py)] = (count, now)
            if count >= cfg.clear_confirm:
                gone.append((px, py))
        if gone:
            drop = set(gone)
            self._points = [p for p in self._points if (p[0], p[1]) not in drop]
            for key in drop:
                self._range_xy.discard(key)
                self._contra.pop(key, None)

    def points(self, now: float) -> list[tuple[float, float]]:
        """Puntos (x, y) vigentes (no caducados) en la convención del mapa; copia: se puede iterar sin riesgo."""
        return [(px, py) for px, py, t in (*self._points, *self._cliffs) if t >= now]

    def forget_near(self, pose: Pose, radius_cm: float, keep_cm: float = 0.0) -> int:
        """Olvida los puntos a menos de ``radius_cm`` de la pose (paso «olvidar» de la recuperación); devuelve cuántos.
        Los pegados al chasis (a menos de ``keep_cm``) se CONSERVAN: borrarlos dejaba girar el coche contra algo que
        sigue ahí (medido en el barrido: a 1,9 cm de una pared tras olvidar)."""
        if not (math.isfinite(radius_cm) and math.isfinite(keep_cm) and all(math.isfinite(v) for v in pose)):
            return 0
        kept = [p for p in self._points
                if not keep_cm < math.hypot(p[0] - pose[0], p[1] - pose[1]) <= radius_cm]
        removed = len(self._points) - len(kept)
        self._points = kept
        return removed

    def observe(self, now: float, pose: Pose, distance_cm: float | None, vision: object, pan_deg: float,
                blocked_default_cm: float = 30.0) -> None:
        """Guarda lo que ven el ultrasonido (delante) y la cámara (centro y laterales, con su orientación)."""
        x, y, heading = pose
        sx, sy = _advance(pose, 0.0, SENSOR_AHEAD_CM)[:2]
        if distance_cm is not None and distance_cm >= 0.0:
            self._add_ray(now, sx, sy, heading, distance_cm)
            self._clear_seen_free(now, sx, sy, heading, distance_cm)
        if vision is not None and getattr(vision, "blocked", None) is not None:
            near = distance_cm if distance_cm is not None else blocked_default_cm
            seen = near if getattr(vision, "blocked", None) is True else self._cfg.ray_depth_cm * 2.0
            self._add_ray(now, sx, sy, heading + pan_deg, seen)
        if distance_cm is not None and 0.0 < distance_cm < self._cfg.max_range_cm:
            self._add_wide(now, sx, sy, heading, distance_cm)
        if vision is None:
            return
        facing = heading + pan_deg  # el servo positivo mira a la derecha (horario)
        if getattr(vision, "blocked", None) is True:
            near = distance_cm if distance_cm is not None else blocked_default_cm
            full = float(getattr(vision, "score", 0.0) or 0.0) >= FULL_FRAME_SCORE
            # Cámara casi llena de obstáculo y eco lejano: algo BAJO (bajo el haz del ultrasonido) y pegado.
            reach = self._cfg.full_frame_cm if full else blocked_default_cm * 1.5
            self._add_polar(now, sx, sy, facing, min(near, reach))
        for fraction, sign in ((getattr(vision, "left", 0.0), -1.0), (getattr(vision, "right", 0.0), 1.0)):
            if fraction >= MIN_SIDE_FRACTION:
                self._add_polar(now, sx, sy, facing + sign * SIDE_COLUMN_DEG, max(25.0, 70.0 - 120.0 * fraction),
                                ttl_s=self._cfg.ttl_side_s)

    def _add_ray(self, now: float, sx: float, sy: float, bearing_deg: float, reach_cm: float) -> None:
        if not all(math.isfinite(v) for v in (sx, sy, bearing_deg, reach_cm)):
            return
        self._rays = [r for r in self._rays if r[0] >= now][-23:] + [(now + self._cfg.ray_ttl_s, sx, sy,
                                                                      bearing_deg, reach_cm)]

    def observed(self, now: float, pose: Pose, steer_deg: float, ahead_cm: float | None = None) -> bool:
        """¿Se ha mirado hace poco hacia donde llevaría avanzar con esta dirección (cámara o ultrasonido)?"""
        cfg = self._cfg
        ex, ey, eh = _advance(pose, steer_deg, (cfg.look_ahead_cm if ahead_cm is None else ahead_cm) + 2.0)
        for expiry, rx, ry, bearing, reach in self._rays:
            diff = abs((eh - bearing + 180.0) % 360.0 - 180.0)
            if (expiry >= now and diff <= cfg.ray_half_fov_deg and reach >= cfg.ray_depth_cm
                    and math.hypot(rx - ex, ry - ey) <= cfg.ray_origin_cm + reach):
                return True
        return False

    def _add_wide(self, now: float, sx: float, sy: float, bearing_deg: float, dist: float) -> None:
        rad = math.radians(bearing_deg)
        px, py = sx + dist * math.cos(rad), sy + dist * math.sin(rad)
        for offset in (-WING_CM, 0.0, WING_CM):
            self.add(now, px - offset * math.sin(rad), py + offset * math.cos(rad), ttl_s=self._cfg.ttl_range_s,
                     measured=True)

    def _add_polar(self, now: float, sx: float, sy: float, bearing_deg: float, dist: float,
                   ttl_s: float | None = None) -> None:
        rad = math.radians(bearing_deg)
        self.add(now, sx + dist * math.cos(rad), sy + dist * math.sin(rad), ttl_s=ttl_s)

    def clearance(self, now: float, pose: Pose, steer_deg: float, reverse: bool,
                  look_ahead_cm: float | None = None) -> tuple[float, float]:
        """(separación mínima a lo largo de la trayectoria, separación en el sitio actual), en cm."""
        cfg = self._cfg
        look = cfg.look_ahead_cm if look_ahead_cm is None else look_ahead_cm
        live = [(px, py) for px, py, t in (*self._points, *self._cliffs) if t >= now
                and math.hypot(px - pose[0], py - pose[1]) <= cfg.max_range_cm]
        if not live:
            return math.inf, math.inf
        sign = -1.0 if reverse else 1.0
        best, start = math.inf, math.inf
        for i in range(int(look / cfg.step_cm) + 1):
            cx, cy, ch = _advance(pose, steer_deg, sign * i * cfg.step_cm)
            c, s = math.cos(math.radians(ch)), math.sin(math.radians(ch))
            here = min(_rect_distance((px - cx) * c + (py - cy) * s, -(px - cx) * s + (py - cy) * c)
                       for px, py in live)
            best = min(best, here)
            start = here if i == 0 else start
        return best, start

    def arc_reach(self, now: float, pose: Pose, steer_deg: float, max_cm: float = ARC_REACH_MAX_CM) -> float:
        """cm hacia delante con esta dirección hasta que el guardián dejaría de aceptar el arco (mismo criterio ``_ok``)."""
        cfg = self._cfg
        live = [(px, py) for px, py, t in (*self._points, *self._cliffs) if t >= now
                and math.hypot(px - pose[0], py - pose[1]) <= cfg.max_range_cm]
        if not live:
            return max_cm
        reach, start = 0.0, math.inf
        for i in range(int(max_cm / cfg.step_cm) + 1):
            cx, cy, ch = _advance(pose, steer_deg, i * cfg.step_cm)
            c, s = math.cos(math.radians(ch)), math.sin(math.radians(ch))
            here = min(_rect_distance((px - cx) * c + (py - cy) * s, -(px - cx) * s + (py - cy) * c) for px, py in live)
            start = here if i == 0 else start
            if not (here >= cfg.margin_cm or (start < cfg.margin_cm and here >= start - 0.05)):
                break
            reach = i * cfg.step_cm
        return reach


class MotionGuard:
    """Revisa cada orden de movimiento contra la memoria; devuelve la orden segura (o la misma)."""

    def __init__(self, memory: ObstacleMemory, config: MemoryConfig = MemoryConfig()) -> None:
        self.memory, self._cfg = memory, config
        self.vetoes = 0  # total de vetos
        self.consecutive_vetoes = 0  # vetos seguidos sin una orden de movimiento aceptada (lo consulta el runner)
        self.consecutive_stops = 0  # de ellos, los que acabaron en PARADA (sin alternativa: el robot no puede moverse)

    def arc_free_cm(self, now: float, pose: Pose) -> tuple[float, float]:
        """(izquierda, derecha): recorrido libre de los arcos de dirección máxima, con el criterio del propio guardián."""
        return (self.memory.arc_reach(now, pose, -ARC_STEER_DEG), self.memory.arc_reach(now, pose, ARC_STEER_DEG))

    def reset_vetoes(self) -> None:
        self.consecutive_vetoes = 0
        self.consecutive_stops = 0

    def review(self, now: float, pose: Pose, cmd: ExploreCommand, *, cliff: bool = False) -> ExploreCommand:
        """``cliff``: hay precipicio activo; entonces nada hacia delante (solo PARAR o marcha atrás)."""
        if cliff and cmd.action in (A_ADVANCE, A_TURN) and cmd.speed > 0.0:
            self.reset_vetoes()
            return replace(cmd, action=A_STOP, speed=0.0, steer_deg=0.0,
                           reason="precipicio: nada hacia delante; parado")
        if len(self.memory) == 0:
            self.reset_vetoes()
            return cmd
        if cmd.action not in (A_ADVANCE, A_TURN, A_BACK) or cmd.speed <= 0.0:
            return cmd
        steer = max(-MAX_STEER_DEG, min(MAX_STEER_DEG, cmd.steer_deg))
        reverse = cmd.action == A_BACK
        wanted, start = self.memory.clearance(now, pose, steer, reverse)
        if self._ok(wanted, start):
            self.reset_vetoes()
            return self._slowed(cmd, wanted)
        choice = self._alternative(now, pose, steer, reverse)
        self.vetoes += 1
        self.consecutive_vetoes += 1
        if choice is None:
            creeping = self._creep(now, pose, cmd, steer, reverse)
            if creeping is not None:
                self.reset_vetoes()  # se mueve (poco a poco): no hay atasco del guardián
                return creeping
            self.consecutive_stops += 1
            return replace(cmd, action=A_STOP, speed=0.0, steer_deg=0.0,
                           reason="memoria: la huella rozaría un obstáculo recordado; parado")
        self.consecutive_stops = 0  # hay alternativa: se mueve, aunque sea esquivando
        new_steer, new_reverse, clearance = choice
        if (not new_reverse and abs(new_steer - steer) > UNOBSERVED_STEER_DELTA_DEG
                and not self.memory.observed(now, pose, new_steer)):
            # Avance nuevo hacia un sitio que nadie ha mirado: solo despacio (descartarlo del todo obligaba a
            # alternativas hacia atrás a ciegas y daba más roces en la simulación).
            clearance = min(clearance, self._cfg.hard_margin_cm)
        speed = min(cmd.speed, self._cfg.back_speed) if new_reverse else cmd.speed  # nunca más que la orden original
        action = A_BACK if new_reverse else (A_ADVANCE if cmd.action == A_ADVANCE else A_TURN)
        return self._slowed(replace(cmd, action=action, speed=speed, steer_deg=new_steer,
                                    reason=f"memoria: cambio de maniobra para no rozar ({cmd.reason[:60]})"), clearance)

    def _creep(self, now: float, pose: Pose, cmd: ExploreCommand, steer: float, reverse: bool) -> ExploreCommand | None:
        """Último recurso ANTES de parar (ninguna alternativa cumple el margen en ``look_ahead_cm``): una maniobra lenta
        hacia delante (giro de esquiva, reptar; velocidad <= ``maneuver_max_speed``) solo exige el margen en los próximos
        ``maneuver_look_ahead_cm`` (a esa velocidad el chasis avanza ~0,4 cm por ciclo). Así pegado a una pared se gira poco a
        poco en vez de quedarse parado hasta que caduque la memoria. El margen es el MISMO (``margin_cm``) en cada ciclo y
        solo si se ha mirado hacia ahí hace poco (``observed``), con ``creep_margin_cm``; nunca se invierte el sentido; crucero y marcha atrás (sin sensor trasero) no entran aquí."""
        cfg = self._cfg
        if reverse or cmd.action not in (A_TURN, A_ADVANCE) or cmd.speed > cfg.maneuver_max_speed + 1e-9:
            return None
        if not self.memory.observed(now, pose, steer, cfg.maneuver_look_ahead_cm):
            return None  # hacia donde nadie ha mirado hace poco no se repta (lo bajo solo lo ve la cámara)
        wanted, start = self.memory.clearance(now, pose, steer, False, cfg.maneuver_look_ahead_cm)
        if not (wanted >= cfg.creep_margin_cm or (start < cfg.creep_margin_cm and wanted >= start - 0.05)):
            return None
        return self._slowed(replace(cmd, reason=f"memoria: avanzo poco a poco para no rozar ({cmd.reason[:60]})"), wanted)

    def _ok(self, clearance: float, start: float) -> bool:
        return clearance >= self._cfg.margin_cm or (start < self._cfg.margin_cm and clearance >= start - 0.05)

    def _slowed(self, cmd: ExploreCommand, clearance: float) -> ExploreCommand:
        """Zona de frenado (Collision Monitor de Nav2): entre el margen duro y el de lentitud la velocidad baja
        linealmente; la parada solo ocurre en la zona mínima (sin alternativa en ``review``). Nunca sube la velocidad."""
        cfg = self._cfg
        if clearance >= cfg.slow_margin_cm or cmd.action == A_BACK:
            return cmd
        span = max(1e-6, cfg.slow_margin_cm - cfg.hard_margin_cm)
        ratio = min(1.0, max(0.0, (clearance - cfg.hard_margin_cm) / span))
        factor = cfg.slow_factor + (1.0 - cfg.slow_factor) * ratio
        return replace(cmd, speed=min(cmd.speed, max(cfg.min_speed, cmd.speed * factor)))

    def _alternative(self, now: float, pose: Pose, steer: float, reverse: bool
                     ) -> tuple[float, bool, float] | None:
        sgn = 1.0 if steer >= 0 else -1.0
        # SOLO el mismo sentido: invertirlo (avance -> atrás a ciegas, atrás -> avance) es peor que parar.
        wanted = (-steer, sgn * 15.0, -sgn * 15.0, 0.0, sgn * MAX_STEER_DEG, -sgn * MAX_STEER_DEG, sgn * 7.5, -sgn * 7.5)
        options = [(alt, reverse) for alt in dict.fromkeys(wanted)]  # más arcos probados: menos paradas por falta de salida
        best: tuple[float, bool, float] | None = None
        for alt_steer, alt_rev in options:
            clearance, start = self.memory.clearance(now, pose, alt_steer, alt_rev)
            if self._ok(clearance, start) and (best is None or clearance > best[2]):
                best = (alt_steer, alt_rev, clearance)  # la de MAYOR holgura; si ninguna llega al margen: parar
        return best
