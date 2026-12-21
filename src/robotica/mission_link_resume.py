"""Reanudar la ronda tras perder el enlace con el móvil, sin terminal ni sudo.

Al perder el latido del panel el robot para igual que siempre (LINK_LOST en
``link_timeout_s``), desarma y queda en PAUSA DE ENLACE. Si la parada se confirmó, no se
enclava el supervisor externo por este motivo (el robot ya está desarmado y parado: el
supervisor no exige latidos sin ``armed``). Cuando el latido vuelve y se mantiene
``LINK_RESUME_STABLE_S`` seguidos, una persona pulsa INICIO en el panel y la misma ronda
sigue desde donde estaba (nuevo tramo con su presupuesto ``drive_s``).

SORTEO: SORTEAR aceptado cierra el tramo de línea (motores a 0, desarma) y abre un tramo con la política de maniobra
(``AvoidManeuverPolicy``) en el mismo bucle; si ve la línea, otro tramo con política de línea nueva. PAUSA durante la
maniobra: se corta, y al REANUDAR el tramo siguiente es de LÍNEA con política nueva (si el obstáculo sigue delante
vuelve a examinar y preguntar con el robot parado; si no, la línea perdida acaba en parada segura).

Nunca se reanuda solo: hace falta un INICIO nuevo, posterior a la pérdida, con el
supervisor listo y sin batería baja. Cualquier otra parada durante la pausa (PARADA del
panel, tecla, botón, Ctrl+C, supervisor) termina la misión como antes y entonces sí se
pasa la parada al supervisor. Como mucho ``link_resume_max`` reanudaciones por ronda.

La misma maquinaria sirve para la PAUSA MANUAL del panel (fuente ``PANEL``): el tramo termina con los
motores a 0 y el robot desarmado, SIN enclavar el árbitro ni avisar al supervisor, y espera un INICIO con
id ``reanudar-``. Diferencias con la pausa por enlace: no hay límite de pausas; la reanudación exige el
latido estable ahora mismo (como siempre) y que no haya ninguna parada pedida; CUALQUIER parada (incluida
LINK_LOST) termina la misión. ``drive_s`` no se consume durante la pausa (el tiempo ya gastado se arrastra
en ``_carried_drive_s``); el tramo nuevo empieza con política nueva (como tras perder el enlace).
"""

from __future__ import annotations

from math import isfinite
from typing import Any

from robotica.autonomy import MAX_SPEED, MIN_SPEED
from robotica.control_bus import MODES
from robotica.mission_commands import (
    CTX_PAUSED, FINISH_REQUEST, LEG_PAUSE_PREFIX, MODE_PAUSE_MOTIVE, RESTART_REQUEST,
)
from robotica.mission_state import MissionIntent, MissionIntentOperation, SupervisedMissionState
from robotica.stop_arbiter import StopSource

LINK_RESUME_STABLE_S = 1.0  # latido estable antes de aceptar el INICIO de reanudación
# Un CONTINUAR que llega con el enlace aún sin estabilizar (p. ej. el móvil acaba de volver o tuvo un
# diálogo abierto) espera hasta este tiempo a que se estabilice en vez de rechazarse al momento.
RESUME_GRACE_S = 3.0
LINK_LOST_OUTCOME = "STOPPED:LINK_LOST"
# El panel marca así el INICIO pulsado mientras muestra la pausa (botón REANUDAR): un INICIO
# de antes de la pérdida que llegue tarde (retransmisión) no reanuda.
RESUME_ID_PREFIX = "reanudar-"
MANUAL_PAUSE_OUTCOME = "PAUSED:MANUAL"
AVOID_REQUESTED_OUTCOME = "AVOID:REQUESTED"  # SORTEAR aceptado: cerrar el tramo de línea, abrir el de maniobra
AVOID_FINISHED_OUTCOME = "AVOID:FINISHED"  # la maniobra vio la línea: cerrar el tramo, abrir uno de línea
PAUSE_LINK = "LINK"
PAUSE_PANEL = "PANEL"
RESTART_OUTCOME = "RESTARTED"
# Motivos de pausa de la misión continua (``motivo_pausa`` de la instantánea).
MOTIVE_STOP, MOTIVE_LINK, MOTIVE_MANUAL, MOTIVE_BAY = "PARADA", "ENLACE", "MANUAL", "BAHIA"
# Paradas «blandas» de la misión: en continua no enclavan el árbitro, dejan una pausa con su motivo.
_SOFT_MOTIVES = {"STALL_DETECTED": "ATASCO", "STATION_NOT_REACHED": "TOPE_TRAMO",
                 "OBSTACLE_HOLD_TIMEOUT": "ESPERA_OBSTACULO", "EXAM_TIMEOUT": "EXAMEN"}


BAY_LEAVE_GAP_S = 0.5  # s de marcha fuera de la marca antes de aceptar otra bahía (misión continua)

class LinkResumeMixin:
    """Requiere de MissionRunner: _config, _arbiter, _bus, _hooks, _live, _state, _monotonic,
    _wall_clock, _wait, _should_exit, _event, _reject, _publish, _drive_and_stop,
    _safe_supervisor, _battery_is_low, _sample_battery_idle, _accepted_start_ids, y de CommandsMixin /
    ExamMixin / ExtrasMixin (_handle_commands, _exam_busy, _exam_reset_for_new_leg, _sample_sensors_idle)."""

    _link_resumes: int = 0
    _line_probe: Any = None  # política solo para clasificar grises al arrancar/reanudar
    _link_seen: int = 0  # eventos del árbitro al empezar el tramo

    def _link_pause_allowed(self, stopped: bool) -> bool:
        """En el cierre del tramo: ¿esta parada por enlace puede quedar en pausa?

        Solo si desde que empezó el tramo NO hubo ninguna otra petición de parada (una
        PARADA del panel, tecla o botón que llegue justo tras la pérdida de enlace manda).
        """
        latched = self._arbiter.latched
        return (stopped and latched is not None and latched.source is StopSource.LINK_LOST
                and self._other_stop_since(self._link_seen) is None
                and (self._config.continuous or self._link_resumes < self._config.link_resume_max)
                and self._config.patrol is None)

    def _drive_with_link_resume(self) -> str:
        self._link_resumes = 0
        self._carried_drive_s = 0.0
        avoid_policy = None  # política de maniobra del tramo en curso (None = tramo de línea)
        while True:
            self._link_seen = len(self._arbiter.history())
            outcome = self._drive_and_stop(policy=avoid_policy)
            if avoid_policy is not None:
                self._end_avoid_leg(outcome)
                avoid_policy = None
                if outcome == AVOID_FINISHED_OUTCOME:
                    continue  # tramo nuevo con política de línea nueva
            elif outcome == AVOID_REQUESTED_OUTCOME:
                avoid_policy = self._begin_avoid_leg()
                continue  # sin política (fallo) el árbitro ya tiene una parada y el tramo siguiente termina
            source = self._pause_source(outcome)
            if source is None:
                return self._unpaused_outcome(outcome)
            if self._wait_pause_resume(source):
                if source == PAUSE_LINK:
                    self._link_resumes += 1
                self._reset_after_link_resume()
                continue
            self._live.link_paused = self._live.link_resume_ready = self._live.paused = False
            stop_source = self._final_pause_source(source)
            self._safe_external_stop(stop_source.value, confirmada=True)  # ahora sí, como siempre
            return f"STOPPED:{stop_source.value}"

    def _pause_source(self, outcome: str) -> str | None:
        if outcome == LINK_LOST_OUTCOME and self._live.link_paused:
            return PAUSE_LINK
        if outcome == MANUAL_PAUSE_OUTCOME and self._live.paused and not self._arbiter():
            return PAUSE_PANEL
        return None

    def _unpaused_outcome(self, outcome: str) -> str:
        """Resultado del tramo cuando no queda en pausa (una PARADA que llegó justo con la PAUSA manda)."""
        if outcome != MANUAL_PAUSE_OUTCOME:
            return outcome
        self._live.paused = False
        latched = self._arbiter.latched
        return f"STOPPED:{latched.source.value}" if latched is not None else "INTERNAL_ERROR"

    def _final_pause_source(self, pause: str = PAUSE_LINK) -> StopSource:
        """La parada que terminó la pausa (PARADA, tecla, supervisor...) o LINK_LOST si nadie reanudó."""
        other = self._other_stop_since(self._link_seen, pause)
        if other is not None:
            return other
        if self._should_exit():
            self._arbiter.request(StopSource.OPERATOR_SIGNAL, "PROCESS_EXIT_DURING_PAUSE")
            return StopSource.OPERATOR_SIGNAL
        return StopSource.LINK_LOST if pause == PAUSE_LINK else StopSource.OPERATOR_SIGNAL

    def _reset_after_link_resume(self) -> None:
        """Estado del tramo limpio antes de volver a conducir (como entre bahías de la patrulla)."""
        live = self._live
        live.drive_ended = None
        live.motion_label = None
        live.hold_since = None
        live.station_hold_s = None
        live.hold_was_obstacle = False
        live.command = None
        live.link_lost_age_s = None
        live.stop_applied_ms = None
        live.paused = False
        self._exam_reset_for_new_leg()

    def _wait_pause_resume(self, source: str) -> bool:
        paused_at = self._monotonic()
        seen = self._link_seen
        if source == PAUSE_LINK:
            self._event("LINK_LOST_PAUSED")
        alive_before = self._link_alive_now()
        # Pausa manual: el latido ya era bueno al pausar, no hace falta esperar otro segundo.
        stable_since: float | None = paused_at - LINK_RESUME_STABLE_S if source == PAUSE_PANEL and alive_before else None
        while not self._should_exit():
            self._hooks.beat_control()
            self._hooks.notify_watchdog()
            if self._other_stop_since(seen, source) is not None:
                return False
            now = self._monotonic()
            alive = self._link_alive_now()
            if source == PAUSE_PANEL and alive_before and not alive:
                self._record("PAUSE_LINK_LOST")
            alive_before = alive
            stable_since = (stable_since if stable_since is not None else now) if alive else None
            stable = stable_since is not None and now - stable_since >= LINK_RESUME_STABLE_S
            self._live.link_resume_ready = stable
            for request in self._resume_ready(stable and self._link_alive_now(), now):
                if self._try_link_resume(request, paused_at, stable and self._link_alive_now(), source):
                    return True
            self._handle_commands(CTX_PAUSED)
            self._sample_battery_idle()
            self._sample_sensors_idle()
            self._publish()
            self._wait(self._config.tick_s)
        return False

    def _other_stop_since(self, seen: int, pause: str = PAUSE_LINK) -> StopSource | None:
        """Primera petición de parada desde ``seen``: en pausa de enlace, distinta de LINK_LOST; en manual, cualquiera."""
        for event in self._arbiter.history()[seen:]:
            if pause == PAUSE_PANEL or event.source is not StopSource.LINK_LOST:
                return event.source
        return None

    def _line_under_robot(self, resume: bool = False) -> bool:
        """Modo línea: lectura fresca de grises en reposo; False si ningún canal ve LÍNEA.

        LINE o MARK cuentan como «sobre la cinta». Sin ``read_grayscale``, sin la opción, sin política que
        clasifique o sin clasificación posible no se puede juzgar: True. Al REANUDAR basta que la última
        lectura en marcha viera cinta (el robot no se mueve en pausa).
        """
        if not self._config.require_line_at_start or self._hooks.read_grayscale is None:
            return True
        if self._config.continuous and self._mode != "LINEA":
            return True  # RECTO y RAMPA no exigen cinta bajo el robot
        probe = self._line_probe
        if probe is None:
            try:
                probe = self._line_probe = self._probe_policy()
            except Exception:  # noqa: BLE001 - sin sonda no se juzga
                return True
        classify = getattr(probe, "classify_gray", None)
        if not callable(classify):
            return True
        try:
            gray = tuple(self._hooks.read_grayscale())
            classes = classify(gray)
        except Exception as error:  # noqa: BLE001 - no se ve nada: no se arranca
            self._hooks.log(f"comprobación de línea fallida: {type(error).__name__}")
            return False
        self._last_gray = gray
        if classes is None:
            self._hooks.log("comprobación de línea: sin clasificación posible, se permite")
            return True
        if any(c in ("LINE", "MARK") for c in classes):
            return True
        return bool(resume and self._last_gray_seen_line)

    def _resume_ready(self, stable: bool, now: float) -> list[Any]:
        """Peticiones de INICIO a evaluar ya. Una de reanudar con el enlace VIVO pero aún sin estabilizar
        espera (hasta RESUME_GRACE_S) a que se estabilice; sin enlace vivo se evalúa (y se rechaza) al momento."""
        pending = getattr(self, "_resume_pending", [])
        requests = pending + list(self._bus.take_start_requests())
        if stable or not self._link_alive_now():
            self._resume_pending = []
            return requests
        ready, waiting = [], []
        for request in requests:
            received = getattr(request, "received_monotonic", now)
            young = isinstance(received, (int, float)) and now - received < RESUME_GRACE_S
            resume = str(getattr(request, "intent_id", "")).startswith(RESUME_ID_PREFIX)
            (waiting if resume and young else ready).append(request)
        self._resume_pending = waiting
        return ready

    def _link_alive_now(self) -> bool:
        age = self._bus.heartbeat_age()
        return age is not None and age <= self._config.link_timeout_s

    def _try_link_resume(self, request: Any, paused_at: float, stable: bool, source: str = PAUSE_LINK) -> bool:
        intent_id = request.intent_id
        if request.received_monotonic < paused_at:
            return self._reject(intent_id, "STALE_START")
        if not str(intent_id).startswith(RESUME_ID_PREFIX):
            return self._reject(intent_id, "NOT_A_RESUME")
        if intent_id in self._accepted_start_ids:
            return self._reject(intent_id, "INTENT_ID_USED")
        if not stable:
            return self._reject(intent_id, "LINK_NOT_STABLE")
        if self._exam_busy():
            return self._reject(intent_id, "EXAM_IN_PROGRESS")  # la foto se toma con los motores parados
        if self._config.require_supervisor:
            ready, reason = self._safe_supervisor()
            if not ready:
                return self._reject(intent_id, f"SUPERVISOR_NOT_READY:{reason}")
        if self._config.reject_start_on_low_battery and self._battery_is_low():
            return self._reject(intent_id, "BATTERY_LOW")
        if not self._line_under_robot(resume=True):
            return self._reject(intent_id, "NO_LINE_UNDER_ROBOT")
        if not self._release_pause(source, intent_id):
            return self._reject(intent_id, "STOP_REQUESTED_DURING_PAUSE")
        self._accepted_start_ids.add(intent_id)
        self._state = SupervisedMissionState(clock=self._wall_clock)
        self._state.submit(MissionIntent(intent_id, MissionIntentOperation.START, self._wall_clock(),
                                         _start_ttl()))
        self._live.link_paused = False
        self._live.paused = False
        self._live.link_resume_ready = False
        self._live.link_lost_age_s = None
        self._event(f"LINK_RESUMED:{intent_id}" if source == PAUSE_LINK else f"PAUSE_RESUMED:{intent_id}")
        return True

    def _release_pause(self, source: str, intent_id: str) -> bool:
        """Liberación atómica: si entre tanto llegó una PARADA no se libera nada y la pausa termina en parada."""
        if source == PAUSE_LINK:
            return self._arbiter.release_if_only(StopSource.LINK_LOST, self._link_seen,
                                                 confirmed_by=f"panel:{intent_id}")
        return not self._arbiter() and self._other_stop_since(self._link_seen, PAUSE_PANEL) is None


def _start_ttl():
    from robotica.mission_runner import START_TTL

    return START_TTL


def _runner_const(name: str) -> Any:
    from robotica import mission_runner

    return getattr(mission_runner, name)


class ContinuousMixin:
    """Misión continua (``MissionConfig.continuous``): solo termina con TERMINAR o Ctrl+C.

    Un tramo que no puede seguir (línea perdida, atasco, tope de tiempo, bahía, cambio de modo, PAUSA, pérdida de
    enlace o PARADA) deja el robot parado y la misión en pausa con su motivo; CONTINUAR (INICIO ``reanudar-``)
    abre un tramo nuevo. Solo las paradas «duras» (PARADA, tecla, botón, supervisor, enlace) enclavan el árbitro;
    para salir de la PARADA hace falta que el supervisor esté listo (rearme en el panel), el latido estable y un
    CONTINUAR: el árbitro se libera entonces con ``release_if_unchanged`` (una parada nueva nunca se borra).
    REINICIAR cierra la ronda y espera un INICIO nuevo. Los avisos de PARADA al supervisor externo no cambian.

    Requiere de MissionRunner: _config, _arbiter, _bus, _hooks, _live, _state, _monotonic, _wait, _should_exit,
    _event, _record, _reject, _publish, _drive_and_stop, _try_start, _idle_tick, y los mixins de órdenes/exámenes.
    """

    def _continuous_init(self, factories: dict[str, Any] | None, initial_mode: str | None) -> None:
        config = self._config
        mode = initial_mode or ("LINEA" if self._line_factory_given else ("RAMPA" if config.ramp else "RECTO"))
        if mode not in MODES:
            raise ValueError(f"modo inicial desconocido: {mode}")
        self._mode: str = mode
        self._mode_factories: dict[str, Any] = {k: v for k, v in (factories or {}).items() if k in MODES}
        self._mode_factories.setdefault(mode, lambda speed=None: self._policy_factory())
        self._speed_user: float | None = None
        self._pause_reason: str | None = None
        self._started_once = False
        self._notified_stop: Any = None  # parada ya comunicada al supervisor externo

    # --- política del tramo y velocidad ---------------------------------------------
    def _make_policy(self) -> Any:
        """Política del tramo: en continua la del modo actual con la velocidad del panel; si no, la de siempre."""
        if not self._config.continuous:
            return self._policy_factory()
        factory = self._mode_factories.get(self._mode)
        policy = factory(self._speed_user) if factory is not None else self._policy_factory()
        self._speed_to_policy(policy, self._speed_user)
        return policy

    def _probe_policy(self) -> Any:
        """Política que solo clasifica grises (comprobación de cinta al arrancar)."""
        factory = self._mode_factories.get("LINEA") if self._config.continuous else None
        return factory(None) if factory is not None else self._policy_factory()

    @staticmethod
    def _speed_to_policy(policy: Any, speed: float | None) -> float | None:
        setter = getattr(policy, "set_cruise_speed", None)
        if speed is None or not callable(setter):
            return None
        applied = setter(speed)
        return float(applied) if isinstance(applied, (int, float)) and isfinite(applied) else speed

    def _set_cruise_speed(self, value: Any) -> float | None:
        """Velocidad en caliente; None si no es válida. La política activa la recorta a su rango."""
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value)
                or not MIN_SPEED <= value <= MAX_SPEED):
            return None
        applied = float(value)
        try:
            applied = self._speed_to_policy(self._last_policy, applied) or applied
        except Exception as error:  # noqa: BLE001 - la política activa conserva su velocidad
            self._hooks.log(f"no se pudo cambiar la velocidad en caliente: {type(error).__name__}")
        self._speed_user = applied
        return applied

    def _mission_stop(self, reason: str) -> None:
        """Parada decidida por la misión: enclava el árbitro; en continua cierra el tramo con una pausa con motivo."""
        if not self._config.continuous:
            self._arbiter.request(StopSource.MISSION, reason)
            return
        if self._leg_exit is None:
            motive = _SOFT_MOTIVES.get(reason) or ("LINEA_PERDIDA" if reason.startswith("LINE_") else reason[:40])
            self._leg_exit = f"{LEG_PAUSE_PREFIX}{motive}"
            self._record(f"MISSION_PAUSED:{reason}")

    def _consume_leg_exit(self) -> str:
        outcome, self._leg_exit = self._leg_exit or "INTERNAL_ERROR", None
        return outcome

    def _policy_uses_gray(self, policy: Any) -> bool:
        if self._hooks.read_grayscale is None:
            return False
        return not self._config.continuous or hasattr(policy, "classify_gray")

    # --- instantánea ---------------------------------------------------------------------
    def _continuous_snapshot(self) -> dict[str, Any]:
        live, cont = self._live, self._config.continuous
        motive = self._pause_reason or (MOTIVE_LINK if live.link_paused else MOTIVE_MANUAL if live.paused else None)
        command = live.command
        speed = float(command.speed) if command is not None else 0.0
        policy_speed = getattr(self._last_policy, "cruise_speed", None)
        actual = self._speed_user if self._speed_user is not None else (
            float(policy_speed) if isinstance(policy_speed, (int, float)) else self._autonomy.cruise_speed)
        started = self._started_once or (not cont and self._rounds_started > 0)
        data: dict[str, Any] = {
            "modo": {"actual": self._mode, "disponibles": [m for m in MODES if m in self._mode_factories] if cont else [],
                     "pendiente": None},
            "velocidad": {"actual": round(actual, 3), "min": MIN_SPEED, "max": MAX_SPEED,
                          "auto": "RECUPERACION" if self._speed_reason(speed) == "RECUPERACION" else None},
            "continua": cont, "puede_continuar": motive is not None, "motivo_pausa": motive,
            "puede_reiniciar": bool(cont and self._started_once), "ha_empezado": bool(started),
        }
        if cont:
            data["can_finish"] = not self._finish_requested  # TERMINAR vale en cualquier estado
        return data

    # --- ciclo de vida -----------------------------------------------------------------------
    def _run_continuous(self) -> str:
        outcome = "EXITED_BEFORE_START"
        while True:
            number = self._round
            self._start_light_check()
            self._announce_waiting()
            if not self._wait_start_continuous():
                break
            self._started_once = True
            self._rounds_started = number
            self._start_round_record(number)
            self._recorder_call("start_round", number)
            result = self._continuous_session()
            restart = result == RESTART_OUTCOME
            outcome = result
            self._end_round_record(number, outcome)
            self._recorder_call("end_round")
            self._floor_pause()
            if not restart:
                break
            self._restart_round(number)
        self._rest_final(outcome)
        return self._outcome_with_rest_stop(outcome)

    def _restart_round(self, number: int) -> None:
        """REINICIAR: la ronda se cierra (evidencias) y la misión espera un INICIO nuevo, con políticas nuevas."""
        self._rounds_reported = number
        if self._on_round_end is not None:
            try:
                self._on_round_end(number, RESTART_OUTCOME, self.snapshot())
            except Exception as error:  # noqa: BLE001
                self._hooks.log(f"informe de ronda fallido: {type(error).__name__}")
        self._begin_round(number + 1)
        self._set_awaiting_confirmation(False)  # sin tecla R: el reinicio es del panel
        self._incident_unacked = False
        self._bus.expect_ack(False)
        self._started_once = False
        self._pause_reason = None
        self._leg_exit = None
        self._avoid_pending = False
        self._carried_drive_s = 0.0
        self._notified_stop = None
        self._event("RESTARTED")

    def _wait_start_continuous(self) -> bool:
        """Espera el primer INICIO (o el de después de un REINICIAR); una parada enclavada espera su rearme."""
        while not self._should_exit() and not self._finish_requested:
            latched = self._arbiter.latched
            if latched is not None:
                if latched.source is StopSource.OPERATOR_SIGNAL:
                    return False
                if self._wait_continue(MOTIVE_STOP) != "RESUME":
                    return False
                # Una sola pulsación: el CONTINUAR que rearma la parada también arranca la ronda.
                return self._start_after_rearm()
            for request in self._bus.take_start_requests():
                if self._try_start(request):
                    return True
            checked = self._light_checked_at
            if checked is None or self._monotonic() - checked >= _runner_const("LIGHT_CHECK_INTERVAL_S"):
                self._start_light_check()
            self._idle_tick()
        return False

    def _start_after_rearm(self) -> bool:
        """Arranca la ronda con el id del CONTINUAR que acaba de rearmar la parada previa al INICIO."""
        intent_id = getattr(self, "_last_resume_id", None) or "reanudar-rearme"
        self._state = SupervisedMissionState(clock=self._wall_clock)
        self._state.submit(MissionIntent(intent_id, MissionIntentOperation.START, self._wall_clock(), _start_ttl()))
        self._set_awaiting_confirmation(False)
        self._event(f"START_ACCEPTED:{intent_id}")
        self._progress.enter("EN_RUTA")
        return True

    def _continuous_session(self) -> str:
        """Tramos y pausas hasta TERMINAR, REINICIAR, Ctrl+C o un fallo que no se puede reanudar."""
        self._carried_drive_s = 0.0
        avoid_policy = None  # política de maniobra del tramo en curso (None = tramo del modo actual)
        self._leave_bay_gap_s = None
        while True:
            self._link_seen = len(self._arbiter.history())
            leave_gap_s, self._leave_bay_gap_s = self._leave_bay_gap_s, None
            outcome = self._drive_and_stop(leave_gap_s=leave_gap_s, policy=avoid_policy)
            if avoid_policy is not None:
                self._end_avoid_leg(outcome)
                avoid_policy = None
                if outcome == AVOID_FINISHED_OUTCOME:
                    continue
            elif outcome == AVOID_REQUESTED_OUTCOME:
                avoid_policy = self._begin_avoid_leg()
                continue
            final = self._after_leg(outcome)
            if final is not None:
                return final

    def _after_leg(self, outcome: str) -> str | None:
        """None = seguir con otro tramo; si no, el resultado final de la ronda."""
        latched = self._arbiter.latched
        if latched is not None and not self._live.link_paused:
            self._notified_stop = latched  # ya se comunicó al supervisor al cerrar el tramo
        if outcome == FINISH_REQUEST:
            return "ROUTE_COMPLETED"
        if outcome == RESTART_REQUEST:
            return RESTART_OUTCOME
        reason = self._leg_pause_reason(outcome)
        if reason is None:
            return outcome  # STOP_FAILED, INTERNAL_ERROR, Ctrl+C...: no se reanuda
        bay = outcome == "ROUTE_COMPLETED"
        if bay:
            if not self._arbiter():
                self._inspect_at_station()
            self._discard_stale_starts()
        result = self._wait_continue(reason)
        if result == "RESUME":
            self._after_resume(reason, bay)
            return None
        if result == "RESTART":
            return RESTART_OUTCOME
        return "ROUTE_COMPLETED" if result == "FINISH" else self._exit_outcome()

    def _leg_pause_reason(self, outcome: str) -> str | None:
        latched = self._arbiter.latched
        if latched is not None and latched.source in (StopSource.INTERNAL_ERROR, StopSource.OPERATOR_SIGNAL):
            return None
        if outcome.startswith(LEG_PAUSE_PREFIX):
            return outcome[len(LEG_PAUSE_PREFIX):]
        if outcome == "ROUTE_COMPLETED":
            return MOTIVE_BAY
        if outcome == LINK_LOST_OUTCOME and self._live.link_paused:
            return MOTIVE_LINK
        if outcome == MANUAL_PAUSE_OUTCOME and latched is None:
            return MOTIVE_MANUAL
        return MOTIVE_STOP if latched is not None else None

    def _after_resume(self, reason: str, bay: bool) -> None:
        self._reset_after_link_resume()
        if bay:
            self._live.final_state = None  # el resultado de la bahía ya está registrado; el panel vuelve a «en marcha»
            # El robot sigue encima de la marca: el tramo siguiente debe salir de ella antes de declarar otra bahía.
            self._leave_bay_gap_s = BAY_LEAVE_GAP_S
        if reason not in (MOTIVE_MANUAL, MODE_PAUSE_MOTIVE):
            self._carried_drive_s = 0.0  # tramo nuevo con presupuesto completo (PAUSA y cambio de modo lo arrastran)

    def _exit_outcome(self) -> str:
        live = self._live
        live.link_paused = live.link_resume_ready = live.paused = False
        source = self._final_pause_source(PAUSE_PANEL)
        self._safe_external_stop(source.value, confirmada=not self._motors_not_confirmed_stopped())
        return f"STOPPED:{source.value}"

    # --- pausa ---------------------------------------------------------------------------------
    def _wait_continue(self, reason: str) -> str:
        """Pausa hasta CONTINUAR (``RESUME``), REINICIAR (``RESTART``), TERMINAR (``FINISH``) o salir (``EXIT``)."""
        live = self._live
        paused_at = self._monotonic()
        self._pause_reason, live.paused = reason, True
        if reason == MOTIVE_LINK:
            self._event("LINK_LOST_PAUSED")
        alive = self._link_alive_now()
        stable_since: float | None = paused_at - LINK_RESUME_STABLE_S if alive else None
        try:
            while not self._should_exit():
                kind = self._pause_beat()
                now = self._monotonic()
                alive = self._link_alive_now()
                stable_since = (stable_since if stable_since is not None else now) if alive else None
                stable = stable_since is not None and now - stable_since >= LINK_RESUME_STABLE_S
                live.link_resume_ready = stable
                for request in self._resume_ready(stable and alive, now):
                    if self._try_continue(request, paused_at, stable and alive, kind):
                        return "RESUME"
                self._handle_commands(CTX_PAUSED)
                if self._finish_requested:
                    return "FINISH"
                if self._leg_exit == RESTART_REQUEST:
                    self._leg_exit = None
                    return "RESTART"
                self._sample_battery_idle()
                self._sample_sensors_idle()
                self._publish()
                self._wait(self._config.tick_s)
            return "EXIT"
        finally:
            self._pause_reason = None
            live.link_resume_ready = False
            if live.paused:
                live.paused = live.link_paused = False

    def _pause_beat(self) -> str:
        """Latido en pausa y tipo de pausa actual: una PARADA llegada durante la pausa la convierte en PARADA."""
        self._hooks.notify_watchdog()
        if not self._motors_not_confirmed_stopped():
            try:
                self._hooks.beat_control()
            except Exception as error:  # noqa: BLE001
                self._hooks.log(f"latido de control en pausa fallido: {type(error).__name__}")
        # Historial visto en este latido: CONTINUAR solo libera si nada nuevo llegó después (R1).
        self._pause_history_len = len(self._arbiter.history())
        latched = self._arbiter.latched
        kind = self._pause_reason or MOTIVE_STOP
        if latched is not None:
            other = self._other_stop_since(self._link_seen, PAUSE_LINK)
            if other is None and latched.source is StopSource.LINK_LOST:
                kind = MOTIVE_LINK
            else:
                kind = MOTIVE_STOP
                self._notify_stop_once(latched, other)
        self._pause_reason = kind
        return kind

    def _notify_stop_once(self, latched: Any, other: StopSource | None) -> None:
        if self._notified_stop is latched:
            return
        self._notified_stop = latched
        source = other or latched.source
        self._safe_external_stop(source.value, confirmada=not self._motors_not_confirmed_stopped())

    def _try_continue(self, request: Any, paused_at: float, stable: bool, kind: str) -> bool:
        """CONTINUAR: INICIO ``reanudar-`` con latido estable, supervisor listo y sin batería baja."""
        intent_id = request.intent_id
        problem = self._continue_problem(request, paused_at, stable)
        if problem is not None:
            return self._reject(intent_id, problem)
        # R1: una PARADA llegada después del último latido de pausa (aún sin avisar al supervisor)
        # nunca se libera con este CONTINUAR: hace falta otro latido (que la avisa) y su rearme.
        latched = self._arbiter.latched
        if latched is not None and kind != MOTIVE_LINK and (kind != MOTIVE_STOP or self._notified_stop is not latched):
            return self._reject(intent_id, "STOP_REQUESTED_DURING_PAUSE")
        observed = getattr(self, "_pause_history_len", len(self._arbiter.history()))
        if not self._release_stop(kind, observed, intent_id):
            return self._reject(intent_id, "STOP_REQUESTED_DURING_PAUSE")
        self._notified_stop = None
        self._accepted_start_ids.add(intent_id)
        self._last_resume_id = intent_id
        if self._started_once:
            self._state = SupervisedMissionState(clock=self._wall_clock)
            self._state.submit(MissionIntent(intent_id, MissionIntentOperation.START, self._wall_clock(),
                                             _start_ttl()))
        live = self._live
        live.link_paused = live.paused = live.link_resume_ready = False
        live.link_lost_age_s = None
        self._event(f"LINK_RESUMED:{intent_id}" if kind == MOTIVE_LINK else f"PAUSE_RESUMED:{intent_id}")
        if kind == MOTIVE_STOP:
            self._record(f"STOP_REARMED:{intent_id}")
        return True

    def _continue_problem(self, request: Any, paused_at: float, stable: bool) -> str | None:
        intent_id = request.intent_id
        if request.received_monotonic < paused_at:
            return "STALE_START"
        if not str(intent_id).startswith(RESUME_ID_PREFIX):
            return "NOT_A_RESUME"
        if intent_id in self._accepted_start_ids:
            return "INTENT_ID_USED"
        if not stable:
            return "LINK_NOT_STABLE"
        if self._exam_busy():
            return "EXAM_IN_PROGRESS"
        if self._motors_not_confirmed_stopped():
            return "MOTORS_NOT_CONFIRMED_STOPPED"
        if self._config.require_supervisor:
            ready, why = self._safe_supervisor()
            if not ready:
                return f"SUPERVISOR_NOT_READY:{why}"
        if self._config.reject_start_on_low_battery and self._battery_is_low():
            return "BATTERY_LOW"
        return None

    def _release_stop(self, kind: str, observed: int, intent_id: str) -> bool:
        """Libera el árbitro solo si nada nuevo llegó desde que se comprobó todo lo demás."""
        confirmed = f"panel:{intent_id}"
        if self._arbiter.latched is None:
            return len(self._arbiter.history()) == observed
        if kind == MOTIVE_LINK:
            return self._arbiter.release_if_only(StopSource.LINK_LOST, self._link_seen, confirmed_by=confirmed)
        return self._arbiter.release_if_unchanged(observed, confirmed_by=confirmed)
