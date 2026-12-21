"""Bucle de control del modo BÚSQUEDA autónoma (explorar, esquivar, inspeccionar, avisar).

Un solo comando: explora buscando basura, esquiva obstáculos con ultrasonido filtrado + cámara
+ grises, y ante un residuo para, inspecciona (modelo local + API en un hilo), anota la incidencia
con foto, informe, ubicación, zona y responsables, espera el «aviso recibido» de la app (con tiempo
máximo) y sigue. Todo movimiento pasa por el StopArbiter y el supervisor, que se comprueban al
principio del ciclo y justo antes de mover. REGLA DE SEGURIDAD: ni la API ni el veredicto
``keep_moving`` pueden desbloquear nada; solo pueden AÑADIR una esquiva. El camino de parada
(árbitro, supervisor, precipicio, BLOQUEADO) nunca los consulta.

Fin de la búsqueda: al agotarse el tiempo, con la batería BAJA o por petición externa el robot VUELVE A LA SALIDA
(``search_homing``) sin inspeccionar más basura; con la batería CRÍTICA se para en el acto. La posición de la salida
es ESTIMADA por odometría (sin encoders, deriva no acotada): ``DONE:EN_SALIDA`` significa «estimo estar a menos de X cm».
Sin posibilidad de volver (vuelta desactivada con ``--sin-vuelta`` o montaje fallido) y con la batería baja o sin
lectura el robot NO sigue explorando: fin ordenado (``FIN:BATERIA_BAJA_SIN_VUELTA``). ``FIN:AYUDA_NECESARIA`` (el
Explorer no consigue salir de un atasco) tampoco intenta volver: se queda parado y pide ayuda.

ENCLAVAMIENTOS en ``_apply`` (valen decida lo que decida el Explorer, el guardián o la vuelta): con precipicio activo
solo PARAR o RETROCEDER; el árbitro se vuelve a consultar justo antes de cada orden a los motores; una velocidad
pedida por debajo de ``min_drive`` solo se sube en avance de crucero (``cmd.slow`` = lenta a propósito: se para).
"""

from __future__ import annotations

import math
import time
from collections import deque
from collections.abc import Callable
from dataclasses import replace
from typing import Any

from robotica.explore import (A_ADVANCE, A_BACK, A_STOP, A_TURN, AYUDA, RESIDUE_CANDIDATE, S_DODGE, S_END,
                              ExploreCommand, ExploreInputs, Explorer)
from robotica.battery_watch import BatteryLevel
from robotica.floor_hazard import HazardLevel
from robotica.obstacle_fusion import ObstacleView, RangeFilter, fuse
from robotica.search_homing import (DONE_ARRIVED, FAIL_INTERNAL, FAIL_TIMEOUT, REASON_BATTERY, REASON_BATTERY_NODATA,
                                    REASON_EXTERNAL, REASON_TIME, HomeNavigator, HomeSignals)
from robotica.search_inspect import InspectOutcome
from robotica.explore_arcs import ArcFeed
from robotica.search_memory import MotionGuard, ObstacleMemory
from robotica.search_nav import NavAssist, NavSignals
from robotica.search_state import map_pose
from robotica.search_types import (MAX_BACK_SPEED, MAX_FORWARD_SPEED, MAX_STEER_DEG, RESIDUE_AHEAD_CM,
                                    SearchConfig, SearchHooks, SearchStats, _LoopWatchdog, search_explore_config)
from robotica.stop_arbiter import StopArbiter, StopSource

__all__ = ["MAX_BACK_SPEED", "MAX_FORWARD_SPEED", "SearchConfig", "SearchHooks", "SearchRunner", "SearchStats",
           "search_explore_config"]
STOP_ATTEMPTS = 3  # como la misión: el primer intento puede fallar por un bus ocupado
STOP_RETRY_PAUSE_S = 0.02
HOME_INSPECT_WAIT_S = 30.0  # al empezar la vuelta, como mucho esto esperando a que acabe una inspección en curso
BATTERY_LOG_EVERY = 30  # «sin dato de batería» se registra 1 de cada tantas lecturas
CLIFF_NO_READING = "SENSOR_DE_SUELO_SIN_LECTURA"  # pseudo-precipicio por fallo de los grises: no hay borde que anotar
NO_RETURN_SUFFIX = "_SIN_VUELTA"  # fin ordenado: hay que volver (batería) y no se puede


class SearchRunner:
    def __init__(self, config: SearchConfig, hooks: SearchHooks, arbiter: StopArbiter, *,
                 clock: Callable[[], float] = time.monotonic, wait: Callable[[float], None] = time.sleep,
                 rng: Any = None) -> None:
        self._cfg, self._h, self._arbiter, self._clock, self._wait = config, hooks, arbiter, clock, wait
        self._rng = rng
        explore = replace(config.explore, inspect_max_s=max(config.explore.inspect_max_s, 20.0))
        self._explorer = Explorer(explore, rng=rng)
        self._range = RangeFilter(monotonic=clock)
        self._pending: str | None = None
        self._post_residue: str | None = None
        self._force_dodge = False
        self._known: list[tuple[float, float]] = []
        self._incident_xy: list[tuple[float, float]] = []
        self._incident_times: deque[float] = deque()
        self._last_ack_poll = self._last_sup_poll = float("-inf")
        self._last_steer: float | None = None
        self._last_aim: tuple[float, float] | None = None
        self._guard_blocked = False
        self._guard = MotionGuard(ObstacleMemory())
        self._arcs = ArcFeed(self._guard, config.nav.arc_free_enabled, config.nav.arc_free_refresh_s)
        self._nav = NavAssist(config.nav, log=hooks.log) if config.nav.enabled else None
        self._maneuver: tuple[str, str] | None = None
        self._applied_pct = 0.0  # velocidad aplicada en el ciclo anterior (%), para el monitor de progreso
        self._nav_extra: dict[str, Any] = {}
        self._degraded_logged = False
        self._last_battery_poll = float("-inf")
        self._battery_level: str | None = None
        self._battery_volts: float | None = None
        self._battery_critical = False
        self._battery_low_said = False
        self._battery_nodata = 0
        self._nodata_since: float | None = None  # desde cuándo la batería no da dato (seguido)
        self._battery_seen = False  # alguna vez hubo lectura válida
        self._abort_reason: str | None = None  # fin ordenado pendiente (p. ej. batería baja sin poder volver)
        self._home_impossible = False  # montar la vuelta falló o está desactivada: no se reintenta
        self._tele_ctx: dict[str, Any] = {}  # estado/causa/distancia del ciclo para la telemetria
        self._stop_logged: object | None = None  # parada enclavada ya anotada en la telemetria
        self._cliff_active = False  # el ciclo actual tiene precipicio (enclavamiento de ``_apply``)
        self._battery_errors = 0
        self._home: HomeNavigator | None = None
        self._home_request: str | None = None
        self._last_home_poll = float("-inf")
        self._home_started_at = 0.0
        self._home_candidate_seen = False
        self.stop_confirmed = True
        self._cliff_failures = 0
        self._halted = False
        self._link_seen = False
        self.stats = SearchStats()
        self.outcome = "NOT_STARTED"
        self._watchdog = _LoopWatchdog(config.watchdog_s, self._watchdog_fired)
        setter = getattr(self._h.inspector, "set_suppress", None)
        if setter is not None:
            setter(self._suppress_incident)  # la política vive aquí

    # ---- ciclo de vida ----
    def run(self) -> str:
        try:
            self._start()
            self.outcome = self._loop()
        except Exception as error:  # noqa: BLE001 - cualquier fallo: parada enclavada
            self.outcome = self._fail(f"{type(error).__name__}: {str(error)[:80]}")
        finally:
            self._shutdown()
        return self.outcome

    def emergency_stop(self) -> bool:
        """Para los motores YA (hasta STOP_ATTEMPTS intentos); True si se confirmó. Lo llaman las señales."""
        for attempt in range(STOP_ATTEMPTS):
            try:
                self._h.drive.stop()
                self.stop_confirmed = True
                self._note_stop_applied()
                return True
            except Exception as error:  # noqa: BLE001
                self._h.log(f"AVISO: fallo al parar (intento {attempt + 1}): {type(error).__name__}")
                if attempt + 1 < STOP_ATTEMPTS:
                    time.sleep(STOP_RETRY_PAUSE_S)
        self.stop_confirmed = False
        return False

    def _start(self) -> None:
        h = self._h
        if h.perception.calibrate():
            h.log("visión calibrada con el suelo libre actual")
        if h.set_armed:
            h.set_armed(True)
        self._watchdog.start()
        h.state_writer.publish(self._pose(), "ARRANCANDO", None, force=True)

    def _shutdown(self) -> None:
        self._watchdog.stop()
        self.emergency_stop()  # motores primero
        for step in (lambda: self._h.steering.center(), lambda: self._h.set_armed and self._h.set_armed(False)):
            try:
                step()
            except Exception as error:  # noqa: BLE001
                self._h.log(f"AVISO al cerrar: {type(error).__name__}")
        self._h.state_writer.publish(self._pose(), "PARADO", self._pending, force=True,
                                         extra=self._nav_extra)
        self._tele_call("close", self.outcome)

    # ---- bucle ----
    def _loop(self) -> str:
        n = 0
        while True:
            began = self._clock()
            self._watchdog.touch()
            if self._stop_requested(began):
                return self._halt()
            if self._battery_tick(began):
                return self._battery_halt()
            if self._h.on_cycle:
                self._h.on_cycle()
            cmd = self._cycle(began, n)
            if self._abort_reason:
                return self._finish(ExploreCommand(S_END, 0.0, 0.0, None, S_END, self._abort_reason,
                                                   speech="BATERIA_SIN_VUELTA"))
            if self._home is not None and self._home.finished:
                return self._finish_home(self._home.finished)
            if (cmd.action == S_END and not cmd.reason.startswith(AYUDA)
                    and self._begin_home(began, REASON_TIME, cmd.reason)):
                cmd = replace(cmd, speech=None)  # sigue la vuelta: el FIN de voz no se dice
            elif cmd.action == S_END:
                return self._finish(cmd)
            self._apply(cmd)
            n += 1
            self._wait(max(0.0, self._cfg.period_s - (self._clock() - began)))

    def _stop_requested(self, now: float) -> bool:
        h = self._h
        if self._arbiter():
            return True
        if h.beat_control:
            h.beat_control()
        if h.notify_watchdog:
            h.notify_watchdog()
        if h.supervisor_ready and now - self._last_sup_poll >= self._cfg.supervisor_poll_s:
            self._last_sup_poll = now
            ready, why = h.supervisor_ready()
            if not ready:
                self._arbiter.request(StopSource.SUPERVISOR, why)
        self._check_link()
        return self._arbiter()

    def _check_link(self) -> None:
        age = self._h.link_age() if self._h.link_age else None
        if age is not None:
            self._link_seen = True
        if self._link_seen and (age is None or age > self._cfg.link_timeout_s):
            self._arbiter.request(StopSource.LINK_LOST, "latido del panel perdido")

    def _halt(self) -> str:
        self.emergency_stop()
        if not self._halted:
            self._halted = True
            self._say("PARADA")
        latched = self._arbiter.latched
        return f"STOPPED:{latched.source.value if latched else 'DESCONOCIDO'}"

    def _fail(self, reason: str) -> str:
        self.emergency_stop()
        self._arbiter.request(StopSource.INTERNAL_ERROR, reason)
        self._h.log(f"FALLO: {reason}: parada enclavada")
        if not self._halted:
            self._halted = True
            self._say("PARADA")
        return f"ERROR:{reason}"

    def _watchdog_fired(self) -> None:
        self.emergency_stop()
        self._arbiter.request(StopSource.INTERNAL_ERROR, "WATCHDOG_BUCLE")

    def _finish(self, cmd: ExploreCommand) -> str:
        self.emergency_stop()
        if cmd.reason.startswith(AYUDA):
            self._record_telemetry(cmd, A_STOP, 0.0, help_requested=True, force=True)
        if cmd.speech:
            self._say(cmd.speech)
        deadline = self._clock() + 30.0
        while self._h.inspector.busy and self._clock() < deadline and not self._arbiter():
            self._watchdog.touch()  # esperar la inspección no es un bucle colgado
            outcome = self._h.inspector.poll()
            if outcome is not None:
                self._handle_outcome(outcome, self._pose())
            self._wait(self._cfg.period_s)
        return f"FIN:{cmd.reason}"

    # ---- un ciclo ----
    def _cycle(self, now: float, n: int) -> ExploreCommand:
        h, pose = self._h, self._pose()
        est = self._range.update(self._safe_distance())
        seen = h.perception.update(n)
        view = fuse(est, seen.vision, self._cliff_state(), stop_cm=self._cfg.stop_cm, slow_cm=self._cfg.slow_cm,
                    vision_stop_score=self._cfg.vision_stop_score)
        self._cliff_active = view.cliff is not None
        self._remember_cliff(now, pose, view)
        self._poll_ack(now)
        outcome = h.inspector.poll()
        if outcome is not None:
            self._handle_outcome(outcome, pose)
        self._guard.memory.observe(now, pose, view.distance_cm, seen.vision, self._pan())
        signals = self._nav_signals(now, pose, est, seen, view)
        self._poll_home_request(now)
        if self._home is not None:
            cmd = self._home_command(now, pose, view, seen, signals)
        else:
            cmd = self._explorer_step(now, view, seen.candidate, pose, signals)
        self._after_command(cmd, view, pose)
        self._track_maneuver(cmd)
        cmd = self._guard.review(now, pose, cmd, cliff=self._cliff_active)
        self._applied_pct = self._applied_percent(cmd)
        self._tele_ctx = {"distance_cm": view.distance_cm}
        self._publish(cmd, view, seen.vision, pose, now)
        return cmd

    def _remember_cliff(self, now: float, pose: tuple[float, float, float], view: ObstacleView) -> None:
        """Un precipicio REAL (los grises ven hueco) se anota delante del chasis, en la memoria del guardián (TTL largo) y como
        ocupado en el mapa: al destaparse el detector el explorador no vuelve al mismo borde. Un sensor de suelo sin lectura
        no localiza ningún borde: no se anota nada."""
        if view.cliff is None or view.cliff == CLIFF_NO_READING:
            return
        self._guard.memory.add_cliff(now, pose)
        if self._nav is not None:
            self._nav.mark_cliff(pose, self._guard.memory.cliff_ahead_cm)

    # ---- batería ----
    def _battery_tick(self, now: float) -> bool:
        """Consulta la batería cada ``battery_poll_s``. True si es CRÍTICA (hay que parar). Nunca lanza."""
        if self._h.battery_state is None or now - self._last_battery_poll < self._cfg.battery_poll_s:
            return self._battery_critical
        self._last_battery_poll = now
        try:
            state = self._h.battery_state()
        except Exception as error:  # noqa: BLE001 - sin lectura = sin dato, el control sigue
            self._battery_errors += 1
            if self._battery_errors % BATTERY_LOG_EVERY == 1:  # sin inundar el log
                self._h.log(f"aviso: fallo leyendo la batería ({type(error).__name__}), {self._battery_errors} veces")
            state = None
        level = self._level_of(state)
        volts = getattr(state, "voltage_v", None)
        volts = getattr(state, "average_v", None) if volts is None else volts
        self._battery_volts = float(volts) if isinstance(volts, (int, float)) and math.isfinite(volts) else None
        self._battery_level = level
        if level != BatteryLevel.SIN_DATO:
            self._battery_seen, self._nodata_since = True, None
        if level == BatteryLevel.CRITICA:
            self._battery_critical = True
        elif level == BatteryLevel.BAJA:
            self._on_battery_low(REASON_BATTERY, "BATERIA_BAJA", "batería baja: vuelvo a la salida",
                                 "BATERIA_BAJA_PARO", "batería baja y sin vuelta posible: me detengo")
        elif level == BatteryLevel.SIN_DATO:
            self._battery_nodata += 1
            if self._battery_nodata % BATTERY_LOG_EVERY == 1:
                self._h.log(f"aviso: sin dato de batería ({self._battery_nodata} lecturas)")
            self._check_nodata(now)
        return self._battery_critical

    def _check_nodata(self, now: float) -> None:
        """Sin lectura de batería más de ``battery_nodata_s`` seguidos (tras haber tenido dato, o desde el arranque si
        la batería no se omitió en el preflight): no se sigue a ciegas; se trata como batería baja."""
        cfg = self._cfg
        if self._home is not None:
            return  # ya se está volviendo: no hay nada más que decidir
        if self._nodata_since is None:
            self._nodata_since = now
        if (self._battery_seen or cfg.battery_required) and now - self._nodata_since >= cfg.battery_nodata_s:
            self._on_battery_low(REASON_BATTERY_NODATA, "BATERIA_SIN_DATO", "sin lectura de batería: vuelvo a la salida",
                                 "BATERIA_SIN_DATO_PARO", "sin lectura de batería y sin vuelta posible: me detengo")

    @staticmethod
    def _level_of(state: Any) -> str:
        raw = getattr(getattr(state, "level", None), "value", getattr(state, "level", None))
        text = str(raw).upper() if raw is not None else BatteryLevel.SIN_DATO.value
        return text if text in {item.value for item in BatteryLevel} else BatteryLevel.SIN_DATO.value

    def _can_return_home(self) -> bool:
        """¿Hay vuelta posible? (activada, con mapa y sin fallo de montaje). Solo para no PROMETER por voz lo que no se hará."""
        return self._cfg.homing.enabled and self._nav is not None and not self._home_impossible

    def _on_battery_low(self, reason: str, event: str, text: str, stop_event: str, stop_text: str) -> None:
        if not self._battery_low_said:
            self._battery_low_said = True
            returning = self._can_return_home()
            self._say(event if returning else stop_event)
            self._h.log(text if returning else stop_text)
        if self._home is None and self._home_request is None and not self._home_impossible:
            self._home_request = reason
        elif self._home_impossible and self._abort_reason is None:
            self._abort_reason = f"{reason}{NO_RETURN_SUFFIX}"  # hay que volver y no se puede: fin ordenado

    def _battery_halt(self) -> str:
        """Batería crítica: parada inmediata y enclavada (por el árbitro, como cualquier otra parada)."""
        self.emergency_stop()
        self._arbiter.request(StopSource.MISSION, "BATERIA_CRITICA")
        if not self._halted:
            self._halted = True
            self._say("BATERIA_CRITICA")
        return "STOPPED:BATERIA_CRITICA"

    # ---- vuelta a la salida ----
    def _poll_home_request(self, now: float) -> None:
        """Petición externa (hook) y arranque de la vuelta pedida por batería baja. Nunca lanza."""
        if self._home is not None or self._home_impossible:
            return
        if (self._home_request is None and self._h.home_requested is not None
                and now - self._last_home_poll >= self._cfg.battery_poll_s):
            self._last_home_poll = now
            try:
                if self._h.home_requested():
                    self._home_request = REASON_EXTERNAL
            except Exception as error:  # noqa: BLE001
                self._h.log(f"aviso: fallo leyendo la petición de vuelta ({type(error).__name__})")
        if self._home_request is not None:
            self._begin_home(now, self._home_request, "")

    def _begin_home(self, now: float, reason: str, detail: str) -> bool:
        """Empieza la vuelta (una sola vez). False si no se puede (desactivada, sin mapa o montaje fallido): se sigue
        como antes, salvo que la razón sea la batería: entonces fin ordenado (``<razón>_SIN_VUELTA``)."""
        cfg = self._cfg.homing
        if self._home is not None:
            return True
        if self._home_impossible:
            return False  # ya falló el montaje: no se reintenta
        if not cfg.enabled or self._nav is None:
            return self._give_up_home(reason)
        self.emergency_stop()  # antes de montar nada: la vuelta empieza con los motores parados
        try:
            explore = replace(self._cfg.explore, max_s=10.0 ** 9, inspect_max_s=1.0)
            width, height = self._nav.map_extent_cm
            self._home = HomeNavigator(
                cfg, now=now, reason=reason, cruise=self._cfg.explore.cruise, occupied=self._nav.occupied_points,
                extent_cm=(width, height), cell_cm=self._nav.cell_cm, explorer=Explorer(explore, rng=self._rng),
                floor_tilt_deg=self._cfg.explore.floor_tilt_deg, avoid_steer_deg=self._cfg.explore.curve_steer_deg,
                log=self._h.log, free=self._nav.free_points, stop=self.emergency_stop, touch=self._watchdog.touch)
        except Exception as error:  # noqa: BLE001 - un fallo montando la vuelta no rompe el ciclo
            self._h.log(f"aviso: no se pudo iniciar la vuelta ({type(error).__name__}): vuelta imposible")
            self._home = None
            return self._give_up_home(reason)
        self._home_started_at = now
        self._pending = None  # en la vuelta no se espera ningún «aviso recibido»
        self.stats.home_reason = reason
        self._h.log(f"vuelta a la salida por {reason}{': ' + detail if detail else ''} (posición estimada)")
        self._say("VUELTA_SALIDA")
        return True

    def _give_up_home(self, reason: str) -> bool:
        """La vuelta no es posible: se marca para no reintentar cada ciclo; con la batería como causa, fin ordenado."""
        self._home_request, self._home_impossible = None, True
        if reason in (REASON_BATTERY, REASON_BATTERY_NODATA) and self._abort_reason is None:
            self._abort_reason = f"{reason}{NO_RETURN_SUFFIX}"
        return False

    def _home_command(self, now: float, pose: tuple[float, float, float], view: ObstacleView, seen: Any,
                      signals: NavSignals) -> ExploreCommand:
        """Orden de la vuelta. Sin inspecciones nuevas: la basura que se ve solo se cuenta (no se para a fotografiarla)."""
        home = self._home
        assert home is not None
        self.stats.home_cycles += 1
        if seen.candidate and not self._home_candidate_seen:
            self.stats.home_skipped_candidates += 1
        self._home_candidate_seen = bool(seen.candidate)
        if self._h.inspector.busy and now - self._home_started_at < HOME_INSPECT_WAIT_S:
            return ExploreCommand(A_STOP, 0.0, 0.0, None, "VOLVER_SALIDA", "esperando a que acabe la inspección en curso")
        return home.step(now, pose, view, HomeSignals(
            guard_blocked=self._guard_blocked, stuck_hint=signals.stuck_hint, free_side=signals.free_side,
            range_degraded=signals.range_degraded))

    def _finish_home(self, result: str) -> str:
        self.emergency_stop()
        if result == DONE_ARRIVED:
            self._say("EN_SALIDA")
            self._h.log("en la salida (posición ESTIMADA por odometría, sin encoders)")
            return "DONE:EN_SALIDA"
        self._say("SALIDA_NO_ENCONTRADA")
        reason = {FAIL_TIMEOUT: "TIEMPO_DE_VUELTA", FAIL_INTERNAL: "FALLO_INTERNO"}.get(result, "SIN_RUTA")
        self._h.log(f"no encuentro la salida ({reason}); sin encoders la deriva no está acotada")
        return f"FIN:SALIDA_NO_ENCONTRADA ({reason})"

    # ---- navegación (mapa, progreso, lado libre, frontera, ultrasonido degradado) ----
    def _nav_signals(self, now: float, pose: tuple[float, float, float], est: Any, seen: Any, view: ObstacleView
                     ) -> NavSignals:
        """Señales para el Explorer. Nunca lanza: sin información (None/False) si algo falla."""
        nav = self._cfg.nav
        blocked = (self._guard.consecutive_stops >= nav.guard_block_cycles
                   or self._guard.consecutive_vetoes >= nav.guard_veto_cycles)
        if blocked:
            self._guard.reset_vetoes()
            self.stats.guard_blocks += 1
        self._guard_blocked = blocked
        if self._nav is None:
            return NavSignals()
        signals = self._nav.observe(
            now, pose, distance_cm=view.distance_cm, quality=view.range_quality, invalid_streak=est.invalid_streak,
            vision=seen.vision, frame=getattr(seen, "frame", None), applied_speed_pct=self._applied_pct,
            memory_points=lambda: self._guard.memory.points(now))
        self.stats.nav_errors, self.stats.max_nav_cost_s = self._nav.errors, self._nav.max_cost_s
        self.stats.degraded_cycles += 1 if signals.range_degraded else 0
        self._note_degraded(signals.range_degraded)
        return signals

    def _note_degraded(self, degraded: bool) -> None:
        if degraded != self._degraded_logged:
            self._degraded_logged = degraded
            self._h.log("ultrasonido poco fiable: la visión manda, más lento" if degraded
                        else "ultrasonido recuperado")
            if degraded:
                self._say("SENSOR_DEGRADADO")  # una vez por activación

    def _track_maneuver(self, cmd: ExploreCommand) -> None:
        key = (cmd.state, cmd.action)
        if key != self._maneuver:
            self._maneuver = key
            if self._nav is not None:
                self._nav.reset_progress()

    def _applied_percent(self, cmd: ExploreCommand) -> float:
        if cmd.action != A_ADVANCE or cmd.speed <= 0:
            return 0.0
        return 100.0 * self._forward_speed(cmd)

    def _explorer_step(self, now: float, view: ObstacleView, candidate: bool, pose: tuple[float, float, float],
                       signals: NavSignals = NavSignals()) -> ExploreCommand:
        residue = self._post_residue
        self._post_residue = None
        if self._h.inspector.busy:
            residue = RESIDUE_CANDIDATE
        elif residue is None and candidate and not self._near_known(pose):
            residue = RESIDUE_CANDIDATE
        forced = self._force_dodge and self._pending is None and not self._h.inspector.busy
        cmd = self._explorer.step(ExploreInputs(
            now, view, residue, self._pending is not None, None, forced, stuck_hint=signals.stuck_hint,
            guard_blocked=self._guard_blocked, free_side=signals.free_side,
            preferred_heading_deg=signals.preferred_heading_deg, range_degraded=signals.range_degraded,
            position_cm=(pose[0], pose[1]), heading_deg=pose[2], arc_free_cm=self._arcs.get(now, pose)))
        if forced and cmd.state == S_DODGE:
            self._force_dodge = False  # la esquiva pedida ya empezó (solo se AÑADE; nunca desbloquea)
        return cmd

    def _after_command(self, cmd: ExploreCommand, view: ObstacleView, pose: tuple[float, float, float]) -> None:
        stats = self.stats
        stats.cycles += 1
        stats.states[cmd.state] = stats.states.get(cmd.state, 0) + 1
        if cmd.speech in ("OBSTACULO", "PRECIPICIO"):
            stats.dodges += 1
        if cmd.speech == "ATASCADO":
            stats.unstuck += 1
        stats.recoveries = max(stats.recoveries, cmd.recoveries)
        if cmd.clear_memory:  # paso «olvidar» de la recuperación: fuera la memoria cercana (y los vetos acumulados)
            forgotten = self._guard.memory.forget_near(pose, self._cfg.nav.forget_radius_cm,
                                                       self._cfg.nav.forget_keep_cm)
            self._guard.reset_vetoes()
            self._h.log(f"recuperación: olvido {forgotten} puntos de memoria cercana")
        if cmd.reason.startswith("SIN_AVISO"):
            self._h.log("sin 'aviso recibido' a tiempo: sigo buscando")
            self._pending = None
        if cmd.speech == "INSPECCIONANDO" and not self._h.inspector.busy:
            self.emergency_stop()
            self._say("INSPECCIONANDO")
            self._h.inspector.start(self._h.perception.fresh_frame(), pose, distance_cm=view.distance_cm,
                                    floor_doubt=view.cliff is not None, aim=self._last_aim)
        elif cmd.speech and cmd.speech not in ("INSPECCIONANDO", "FIN", AYUDA):  # FIN/AYUDA los dice ``_finish``
            self._say(cmd.speech)

    def _safe_distance(self) -> float | None:
        try:
            value = self._h.read_distance()
        except Exception as error:  # noqa: BLE001 - un eco roto es un dato inválido, no una parada
            self._h.log(f"aviso: fallo leyendo el ultrasonido ({type(error).__name__})")
            return None
        return value

    def _cliff_state(self) -> str | None:
        h = self._h
        if h.read_grayscale is None or h.cliff is None:
            return None
        try:
            h.cliff, verdict = h.cliff.update(tuple(h.read_grayscale()))
        except Exception as error:  # noqa: BLE001
            self._cliff_failures += 1
            if self._cliff_failures in (1, self._cfg.max_cliff_failures):  # sin inundar el log a 20 Hz
                self._h.log(f"aviso: fallo en los grises ({type(error).__name__}), {self._cliff_failures} seguidos")
            if self._cliff_failures >= self._cfg.max_cliff_failures:
                return CLIFF_NO_READING  # sin sensor no hay protección: se trata como precipicio
            return None
        self._cliff_failures = 0
        return verdict.reason if verdict.level is HazardLevel.STOP else None

    # ---- inspección ----
    def _handle_outcome(self, out: InspectOutcome, pose: tuple[float, float, float]) -> None:
        spot = out.residue_xy  # basura proyectada con la cámara calibrada; None: solo se conoce la pose del robot
        self._known.append(spot if spot is not None else (pose[0], pose[1]))
        if out.api_failed:
            self.stats.api_failures += 1
            self._say("API_FALLO")
        if not out.keep_moving:
            self._force_dodge = True  # solo puede AÑADIR una esquiva
        if not out.marked:
            self._post_residue = "DESCARTADO"
            if "suprimida" in out.note:
                self.stats.suppressed += 1
            self._h.log(f"inspección: no se marca ({out.note or (out.verdict.reason if out.verdict else '')})")
            return
        self.stats.incidents += 1
        self._incident_xy.append(spot if spot is not None else _projected(pose))
        self._tele_call("incident", incident_id=out.incident_id, method="proyeccion" if spot is not None else "pose_robot")
        self._incident_times.append(self._clock())
        self._say("BASURA", categoria=out.verdict.category if out.verdict else None)
        self._say("INFORME_ENVIADO")
        self._post_residue = "CONFIRMADO"
        self._pending = out.incident_id if self._cfg.wait_for_ack else None
        self._h.log(f"incidencia {out.incident_id} ({out.verdict.decision_label if out.verdict else '?'})")

    def _suppress_incident(self, pose: tuple[float, float, float]) -> str | None:
        now = self._clock()
        while self._incident_times and now - self._incident_times[0] > 60.0:
            self._incident_times.popleft()
        if len(self._incident_times) >= self._cfg.max_incidents_per_min:
            return f"más de {self._cfg.max_incidents_per_min} incidencias por minuto"
        gap = self._cfg.min_incident_gap_cm
        spot = _projected(pose)
        if any(_dist((spot[0], spot[1], 0.0), xy) < gap for xy in (*self._incident_xy, *self._registry_spots())):
            return f"ya hay una incidencia a menos de {gap:.0f} cm"
        return None

    def _registry_spots(self) -> list[tuple[float, float]]:
        """Residuos estimados de las incidencias abiertas del registro (incluye otras ejecuciones)."""
        getter = getattr(self._h.inspector, "recorded_locations", None)
        if getter is None:
            return []
        try:
            return [_projected(pose) for pose in getter()]
        except Exception as error:  # noqa: BLE001 - un registro ilegible no puede parar la búsqueda
            self._h.log(f"aviso: no se pudo leer el registro de incidencias ({type(error).__name__})")
            return []

    def _near_known(self, pose: tuple[float, float, float]) -> bool:
        radius = self._cfg.ignore_radius_cm
        return any(_dist(pose, xy) < radius for xy in self._known)

    def _poll_ack(self, now: float) -> None:
        if self._pending is None or now - self._last_ack_poll < self._cfg.ack_poll_s:
            return
        self._last_ack_poll = now
        try:
            if self._h.is_acknowledged(self._pending):
                self._pending = None
        except Exception as error:  # noqa: BLE001 - no poder leer la app = no hay aviso todavía
            self._h.log(f"aviso: no se pudo leer el estado de la app ({type(error).__name__})")

    # ---- actuadores ----
    def _apply(self, cmd: ExploreCommand) -> None:
        if self._arbiter():  # última comprobación justo antes de mover
            self.emergency_stop()
            self._record_telemetry(cmd, A_STOP, 0.0)
            return
        if self._cliff_active and cmd.action not in (A_STOP, A_BACK):
            # Enclavamiento final: con precipicio nada hacia delante, decida lo que decida Explorer/guardián/vuelta.
            cmd = replace(cmd, action=A_STOP, speed=0.0, reason=f"precipicio: parado ({cmd.reason[:60]})")
        try:
            applied = self._drive(cmd)
            self._record_telemetry(cmd, *applied)
            self._aim(cmd)
        except Exception as error:  # noqa: BLE001 - un fallo de backend = parada enclavada
            raise RuntimeError(f"FALLO_ACTUADOR {type(error).__name__}: {str(error)[:60]}") from error

    def _forward_speed(self, cmd: ExploreCommand) -> float:
        """Velocidad que de verdad se manda hacia delante (0 = parar). Por debajo de ``min_drive`` los motores no mueven
        el coche: solo el AVANCE de crucero se sube a ese mínimo; una fase lenta a propósito (``cmd.slow``: confirmar,
        reptar, giro a ciegas) o un giro lento se PARA en vez de subir al doble de lo pedido."""
        if cmd.speed <= 0.0:
            return 0.0
        speed = min(MAX_FORWARD_SPEED, cmd.speed)
        if speed >= self._cfg.min_drive:
            return speed
        return self._cfg.min_drive if cmd.action == A_ADVANCE and not cmd.slow else 0.0

    def _guarded_move(self, move: Callable[[], None]) -> bool:
        """Reconsulta el árbitro justo antes de la orden al motor (la ventana desde ``_apply`` es de milisegundos).
        Para que sea ATÓMICA con el motor haría falta consultarlo dentro del cerrojo de ``GatedDrive`` (search_hardware)."""
        if self._arbiter():
            self.emergency_stop()
            return False
        move()
        return True

    def _drive(self, cmd: ExploreCommand) -> tuple[str, float]:
        """Aplica la orden a los motores. Devuelve (acción, velocidad con signo) REALMENTE aplicadas (para la telemetría)."""
        h = self._h
        steer = max(-MAX_STEER_DEG, min(MAX_STEER_DEG, cmd.steer_deg))
        if self._last_steer is None or abs(steer - self._last_steer) >= 0.5:
            h.steering.set_steering(steer)
            self._last_steer = steer
        if cmd.action == A_BACK and cmd.speed > 0:
            back = min(cmd.speed, MAX_BACK_SPEED)
            if self._guarded_move(lambda: h.drive.drive_backward(back)):
                h.odometry.update(back, steer, True, reverse=True)  # velocidad con signo: la marcha atrás se integra
                return A_BACK, -back
            return A_STOP, 0.0
        speed = self._forward_speed(cmd) if cmd.action in (A_ADVANCE, A_TURN) else 0.0
        if speed <= 0.0:
            h.drive.stop()
            h.odometry.update(0.0, steer, False)
            return A_STOP, 0.0
        if self._guarded_move(lambda: h.drive.drive_forward(speed)):
            h.odometry.update(speed, steer, True)
            return cmd.action, speed
        return A_STOP, 0.0

    # ---- telemetría del banco (nunca afecta al control) ----
    def _tele_call(self, name: str, *args: Any, **kwargs: Any) -> None:
        tele = getattr(self._h, "telemetry", None)
        if tele is None:
            return
        try:
            getattr(tele, name)(*args, **kwargs)
        except Exception as error:  # noqa: BLE001 - la evidencia no puede parar los motores
            self._h.log(f"aviso: telemetría {name} falló ({type(error).__name__})")

    def _record_telemetry(self, cmd: ExploreCommand, action: str, speed: float, *, help_requested: bool = False,
                          force: bool = False) -> None:
        """Anota la orden REAL aplicada a motores (tras enclavamientos, mínimos y árbitro), no la pedida."""
        if getattr(self._h, "telemetry", None) is None:
            return
        self._tele_call(
            "record", action=action, speed=speed, steer=max(-MAX_STEER_DEG, min(MAX_STEER_DEG, cmd.steer_deg)),
            state=cmd.state, reason=cmd.reason, cliff=self._cliff_active,
            distance_cm=self._tele_ctx.get("distance_cm"), us_degraded=self._degraded_logged,
            por_huella=action == A_BACK and cmd.back_free, recoveries=self.stats.recoveries,
            help_requested=help_requested, battery_v=self._battery_volts, force=force)

    def _note_stop_applied(self) -> None:
        """Si hay una parada pedida (Ctrl+C, ESPACIO, panel, árbitro...) y acaba de aplicarse a motores, anota la latencia."""
        if getattr(self._h, "telemetry", None) is None:
            return
        latched = self._arbiter.latched
        if latched is None or latched is self._stop_logged:
            return
        self._stop_logged = latched
        now_fn = getattr(self._arbiter, "_monotonic", None)  # el árbitro mide con su propio reloj: solo la EDAD sirve
        try:
            age = float(now_fn()) - latched.at_monotonic if callable(now_fn) else 0.0
        except Exception:  # noqa: BLE001
            age = 0.0
        self._tele_call("stop_event", requested_age_s=age if math.isfinite(age) else 0.0, source=latched.source.value,
                        cliff=self._cliff_active)

    def _aim(self, cmd: ExploreCommand) -> None:
        aim = self._h.aim_camera
        if aim is None or cmd.camera is None:
            return
        if self._last_aim is None or max(abs(cmd.camera[0] - self._last_aim[0]),
                                         abs(cmd.camera[1] - self._last_aim[1])) >= 2.0:
            self._last_aim = cmd.camera
            aim(*cmd.camera)

    # ---- utilidades ----
    def _pan(self) -> float:
        return self._last_aim[0] if self._last_aim is not None else 0.0

    def _pose(self) -> tuple[float, float, float]:
        snap = self._h.odometry.snapshot()
        return map_pose(snap.x, snap.y, snap.theta_deg)

    def _say(self, event: str, **params: object) -> None:
        try:
            self._h.voice.say(event, **params)
        except Exception as error:  # noqa: BLE001 - la voz nunca para el control
            self._h.log(f"aviso: voz {event} falló ({type(error).__name__})")

    def _publish(self, cmd: ExploreCommand, view: ObstacleView, vision: Any, pose: tuple[float, float, float],
                 now: float) -> None:
        h = self._h
        self._refresh_nav_extra(now)
        self._write_state(pose, cmd.state)
        if h.publish is None:
            return
        h.publish({
            "mission_phase": "BUSQUEDA", "mission_reason": cmd.reason[:120], "phase_label": cmd.state,
            "exploracion": {"estado": cmd.state, "motivo": cmd.reason[:160]},
            "odometria": {"x_cm": pose[0], "y_cm": pose[1], "rumbo_deg": pose[2]},
            "distancia": {"cm": view.distance_cm, "calidad": view.range_quality},
            "obstaculo": {"veredicto": view.verdict, "factor": round(view.speed_factor, 2)},
            "vision": {"bloqueado": None if vision is None else vision.blocked,
                       "score": None if vision is None else round(vision.score, 2)},
            "navegacion": dict(self._nav_extra),
            "incidencia_pendiente": self._pending})

    def _write_state(self, pose: tuple[float, float, float], state: str) -> None:
        try:
            self._h.state_writer.publish(pose, state, self._pending, extra=self._nav_extra)
        except Exception as error:  # noqa: BLE001 - publicar telemetría nunca para el control
            self._h.log(f"aviso: no se pudo publicar el estado ({type(error).__name__})")

    def _refresh_nav_extra(self, now: float) -> None:
        """Telemetría de navegación; el mapa (y la fracción explorada, que recorre la rejilla) a ~1 Hz."""
        stats = self.stats
        extra = {"recuperaciones": stats.recoveries, "ultrasonido_degradado": self._degraded_logged,
                 "guardian_vetos": self._guard.vetoes}
        if self._h.battery_state is not None:  # contrato de la app: ``bateria`` es un número (V); el nivel va aparte
            extra["bateria"] = self._battery_volts
            extra["bateria_nivel"] = self._battery_level
        if self._home is not None:
            extra["vuelta_salida"] = self._home.reason
            extra["puntos_restantes"] = self._home.waypoints_left
        if self._nav is not None:
            snapshot = self._nav.map_snapshot(now)
            if snapshot is not None:
                stats.explored_fraction = self._nav.explored_fraction()
                self._publish_map(snapshot)
            extra["explorado"] = stats.explored_fraction
            extra["mapa"] = "robot_mapa.json"
        self._nav_extra = extra

    def _publish_map(self, snapshot: dict[str, Any]) -> None:
        publisher = getattr(self._h.state_writer, "publish_map", None)
        if publisher is None:
            return
        try:
            publisher(snapshot)
        except Exception as error:  # noqa: BLE001
            self._h.log(f"aviso: no se pudo publicar el mapa ({type(error).__name__})")


def _projected(pose: tuple[float, float, float]) -> tuple[float, float]:
    """Dónde estará el residuo (la cámara lo ve delante): la pose del mapa más RESIDUE_AHEAD_CM de rumbo."""
    heading = math.radians(pose[2])  # rumbo horario, y a la derecha: x = cos, y = sin
    return pose[0] + RESIDUE_AHEAD_CM * math.cos(heading), pose[1] + RESIDUE_AHEAD_CM * math.sin(heading)


def _dist(pose: tuple[float, float, float], xy: tuple[float, float]) -> float:
    return ((pose[0] - xy[0]) ** 2 + (pose[1] - xy[1]) ** 2) ** 0.5

