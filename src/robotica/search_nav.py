"""Ayudas de navegación del modo búsqueda: mapa, monitor de progreso, lado libre, frontera y ultrasonido degradado.

``NavAssist`` reúne los módulos puros (``search_map``, ``progress_monitor``, ``polar_histogram``) y
devuelve ``NavSignals``, que el runner pasa a ``ExploreInputs``. REGLA DE SEGURIDAD: nada de aquí
puede lanzar hacia el bucle de control ni desbloquear un movimiento. Cada módulo va envuelto: si
falla o es lento, su señal degrada a «sin información» (None / False) y el fallo se registra con
frecuencia limitada. El coste se mide (``time.perf_counter``) y los cálculos caros se espacian solos
para no ocupar más de ~5 % del tiempo (la Pi es ~10x más lenta que el equipo de desarrollo).
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from robotica.polar_histogram import free_side
from robotica.progress_monitor import ProgressMonitor, moving_from_frames
from robotica.search_map import SearchMap
from robotica.search_state import normalize_deg
from robotica.search_types import NavConfig

Pose = tuple[float, float, float]
COST_SHARE = 20.0  # un cálculo de coste c no se repite antes de 20*c: como mucho ~5 % del tiempo
QUALITY_NONE = "SIN_DATO"


@dataclass(frozen=True)
class NavSignals:
    stuck_hint: bool | None = None
    free_side: float | None = None
    preferred_heading_deg: float | None = None
    range_degraded: bool = False


class _Throttle:
    """Ejecuta como mucho cada ``base_s`` y, si el cálculo es lento, cada ``COST_SHARE`` veces su coste."""

    def __init__(self, base_s: float) -> None:
        self.base_s, self.due_at = base_s, float("-inf")

    def ready(self, now: float) -> bool:
        return now >= self.due_at

    def done(self, now: float, cost_s: float) -> None:
        self.due_at = now + max(self.base_s, cost_s * COST_SHARE)


class NavAssist:
    def __init__(self, cfg: NavConfig, *, log: Callable[[str], None] = lambda text: None,
                 perf: Callable[[], float] = time.perf_counter) -> None:
        self._cfg, self._log, self._perf = cfg, log, perf
        self._map = SearchMap(cfg.map_width_cm, cfg.map_height_cm, cfg.map_cell_cm,
                              progress_timeout_s=cfg.map_progress_timeout_s)
        self._progress = ProgressMonitor(window_s=cfg.progress_window_s)
        self._prev_frame: Any = None  # fotograma de referencia del voto visual
        self._prev_at = float("-inf")
        self._last_seen_frame: Any = None  # último fotograma recibido (la percepción repite el mismo objeto entre capturas)
        self._stuck_since: float | None = None  # desde cuándo «no avanza» con ultrasonido degradado
        self._stuck: bool | None = None
        self._vote = _Throttle(0.0)
        self._map_gate, self._side_gate = _Throttle(cfg.map_update_s), _Throttle(cfg.free_side_refresh_s)
        self._heading_gate, self._publish_gate = _Throttle(cfg.heading_refresh_s), _Throttle(cfg.map_publish_s)
        self._side: float | None = None
        self._bearing: float | None = None  # rumbo ABSOLUTO de la frontera objetivo (el relativo se recalcula)
        self._degraded, self._valid_run = False, 0
        self._failures: dict[str, int] = {}
        self.errors = 0
        self.last_cost_s = self.max_cost_s = 0.0

    # ---- propiedades de telemetría ----
    @property
    def degraded(self) -> bool:
        return self._degraded

    def explored_fraction(self) -> float:
        value = self._guarded("explorado", self._map.explored_fraction, 0.0)
        return round(value, 3) if isinstance(value, float) and math.isfinite(value) else 0.0

    # ---- API del runner ----
    def reset_progress(self) -> None:
        """Al cambiar de maniobra: el monitor y el fotograma de referencia empiezan de nuevo."""
        self._prev_frame, self._last_seen_frame, self._stuck, self._stuck_since = None, None, None, None
        self._guarded("reset", self._progress.reset, None)

    def observe(self, now: float, pose: Pose, *, distance_cm: float | None, quality: str, invalid_streak: int,
                vision: Any, frame: Any, applied_speed_pct: float,
                memory_points: Callable[[], list[tuple[float, float]]]) -> NavSignals:
        began = self._perf()
        degraded = self._update_degraded(quality, invalid_streak)
        self._guarded("mapa", lambda: self._feed_map(now, pose, distance_cm, quality, vision), None)
        stuck = self._guarded("progreso", lambda: self._progress_step(now, distance_cm, frame, applied_speed_pct, degraded), None)
        stuck = self._degraded_stuck(now, stuck) if degraded else stuck
        side = self._guarded("lado libre", lambda: self._free_side(now, pose, memory_points), None)
        heading = self._guarded("frontera", lambda: self._heading(now, pose), None)
        cost = self._perf() - began
        self.last_cost_s, self.max_cost_s = cost, max(self.max_cost_s, cost)
        return NavSignals(stuck, side, heading, degraded)

    # ---- acceso de solo lectura al mapa (vuelta a la salida) ----
    @property
    def map_extent_cm(self) -> tuple[float, float]:
        return self._map.width_cm, self._map.height_cm

    @property
    def cell_cm(self) -> int:
        return self._map.cell_cm

    def occupied_points(self) -> list[tuple[float, float]] | None:
        """Centros (x, y en cm, convención del runner: la salida es (0, 0)) de las celdas ocupadas; None si falla."""
        data = self._guarded("mapa ocupado", self._map.occupied_points, None)
        return data if isinstance(data, list) else None

    def free_points(self) -> list[tuple[float, float]] | None:
        """Centros de las celdas conocidas como libres (el resto es desconocido); None si falla."""
        data = self._guarded("mapa libre", self._map.free_points, None)
        return data if isinstance(data, list) else None

    def mark_cliff(self, pose: Pose, ahead_cm: float) -> None:
        """Ancla un precipicio en el mapa (ocupado fijo). Nunca lanza."""
        self._guarded("mapa precipicio", lambda: self._map.mark_cliff(pose, ahead_cm), None)

    def map_snapshot(self, now: float) -> dict[str, Any] | None:
        """El mapa acotado para publicar, como mucho a ``map_publish_s``; None si no toca o falla."""
        if not self._publish_gate.ready(now):
            return None
        began = self._perf()
        data = self._guarded("mapa json", lambda: self._map.to_json(self._cfg.map_max_cells), None)
        self._publish_gate.done(now, self._perf() - began)  # tras un fallo también se espera: sin reintento por ciclo
        return data if isinstance(data, dict) else None

    # ---- componentes ----
    def _update_degraded(self, quality: str, invalid_streak: int) -> bool:
        """Histéresis: se activa con ``degraded_on_cycles`` inválidas seguidas y se libera tras ``..._off_cycles`` válidas."""
        cfg = self._cfg
        if invalid_streak > 0 or quality == QUALITY_NONE:
            self._valid_run = 0
            if invalid_streak >= cfg.degraded_on_cycles:
                self._degraded = True
        else:
            self._valid_run += 1
            if self._degraded and self._valid_run >= cfg.degraded_off_cycles:
                self._degraded = False
        return self._degraded

    def _feed_map(self, now: float, pose: Pose, distance_cm: float | None, quality: str, vision: Any) -> None:
        if not self._map_gate.ready(now):
            return
        began = self._perf()
        try:
            if distance_cm is not None and quality != QUALITY_NONE:
                self._map.update(pose, distance_cm, quality)
            if getattr(vision, "blocked", None) is True:
                near = distance_cm if distance_cm is not None else self._cfg.low_obstacle_cm
                self._map.mark_low_obstacle(pose, near)
        finally:  # aunque falle, no se reintenta en el siguiente ciclo
            self._map_gate.done(now, self._perf() - began)

    def _degraded_stuck(self, now: float, stuck: bool | None) -> bool | None:
        """Con el ultrasonido degradado el «no avanza» es solo visual: se exige que se mantenga ``degraded_stuck_confirm_s``.
        (Anularlo del todo dejaba sin detección el caso rueda bloqueada + ultrasonido muerto.)"""
        if stuck is not True:
            self._stuck_since = None
            return None if stuck is None else stuck
        if self._stuck_since is None:
            self._stuck_since = now
        return True if now - self._stuck_since >= self._cfg.degraded_stuck_confirm_s else None

    def _progress_step(self, now: float, distance_cm: float | None, frame: Any, speed_pct: float,
                       degraded: bool = False) -> bool | None:
        moving = None
        if speed_pct < (self._cfg.degraded_min_speed_pct if degraded else self._cfg.stuck_min_speed_pct):
            speed_pct = 0.0  # arrastrándose: casi no hay cambio visual, un «no avanza» sería un falso positivo
        if speed_pct <= 0.0:
            self._prev_frame = self._last_seen_frame = None
        elif frame is not None and frame is not self._last_seen_frame:
            self._last_seen_frame = frame
            moving = self._vote_from(now, frame)
        status = self._progress.update(now, speed_pct, moving, distance_cm)
        self._stuck = status.stuck
        return status.stuck

    def _vote_from(self, now: float, frame: Any) -> bool | None:
        previous = self._prev_frame
        if previous is None:
            self._prev_frame, self._prev_at = frame, now  # primer fotograma de la maniobra: solo referencia
            return None
        if now - self._prev_at < self._cfg.stuck_vote_gap_s or not self._vote.ready(now):
            return None  # demasiado reciente (a poca velocidad no se nota) o el cálculo anterior fue lento: se compara más tarde
        began = self._perf()
        moving = moving_from_frames(previous, frame)  # no lanza: devuelve None si el fotograma no sirve
        self._prev_frame, self._prev_at = frame, now
        self._vote.done(now, self._perf() - began)
        return moving

    def _free_side(self, now: float, pose: Pose, points: Callable[[], list[tuple[float, float]]]) -> float | None:
        if self._side_gate.ready(now):
            began = self._perf()
            try:
                cloud = points()
                self._side = free_side(cloud, pose) if len(cloud) >= self._cfg.free_side_min_points else None
            finally:
                self._side_gate.done(now, self._perf() - began)
        return self._side

    def _heading(self, now: float, pose: Pose) -> float | None:
        if self._heading_gate.ready(now):
            began = self._perf()
            try:
                relative = self._map.frontier_heading(pose, now)
                self._bearing = None if relative is None else pose[2] + relative
            finally:
                self._heading_gate.done(now, self._perf() - began)
        if self._bearing is None:
            return None
        return round(normalize_deg(self._bearing - pose[2]), 1)

    def _guarded(self, name: str, step: Callable[[], Any], default: Any) -> Any:
        try:
            return step()
        except Exception as error:  # noqa: BLE001 - la navegación nunca rompe el bucle de control
            self.errors += 1
            count = self._failures[name] = self._failures.get(name, 0) + 1
            if count == 1 or count % self._cfg.log_every == 0:
                self._log(f"aviso: fallo en navegación/{name} ({type(error).__name__}), {count} veces: sin información")
            return default
