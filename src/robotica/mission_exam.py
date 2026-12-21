"""Exámenes con el robot PARADO: por obstáculo, manual (botón EXAMINAR) y los de bahía.

Un examen es: 1 foto + modelo local + (si hay API) informe externo en segundo plano con los mismos
reintentos que la inspección de bahía. Reglas de seguridad:

* Solo se hace con los motores a 0. Mientras corre la foto + el modelo (``_exam_running``) el bucle
  de conducción NO deja pasar ninguna orden de avance (``_exam_gate``), aunque la política vea la vía libre.
* La IA y la API nunca mueven nada; la decisión del examen por obstáculo NO cambia la lógica de seguridad:
  ``SEGUIR`` solo pone ``obstacle_prompt`` en NONE y el robot sigue esperando la vía libre como siempre.
* El examen por obstáculo se hace UNA vez por espera (episodio de HOLD por obstáculo).
* La foto + el modelo corren en un hilo para que el bucle siga latiendo; la API, en ese mismo hilo
  ya sin bloquear el movimiento.

``obstacle_prompt``: NONE -> EXAMINING -> ASK -> (SEGUIR) NONE | (SORTEAR) AVOIDING.
SORTEAR no maniobra aquí: ``_command_avoid`` valida y el bucle (``_drive_with_link_resume``) cierra el tramo de
línea y abre un tramo con ``AvoidManeuverPolicy`` (avoid_maneuver.py).
"""

from __future__ import annotations

import threading
import time
from typing import Any

from robotica.autonomy import DriveCommand, MotionState
from robotica.mission_link_resume import AVOID_FINISHED_OUTCOME
from robotica.telemetry import ApiReportState

MAX_EXAMS = 10
EXAM_TIMEOUT_S = 20.0  # plazo máximo de foto + modelo (la captura ya tiene su timeout en dataset_capture)
EXAM_VIEWS_TIMEOUT_S = 45.0  # plazo del examen con varias vistas (5 fotos + 4 desplazamientos del servo)
EXAM_TIMEOUT_REASON = "EXAM_TIMEOUT"
EXAM_REASON = "EXAM_IN_PROGRESS"
AVOID_NOT_IMPLEMENTED = "AVOID_NOT_IMPLEMENTED"
PROMPT_NONE, PROMPT_EXAMINING, PROMPT_ASK, PROMPT_AVOIDING = "NONE", "EXAMINING", "ASK", "AVOIDING"
_API_VIEW_STATES = {"PENDING", "RETRYING", "AVAILABLE", "UNAVAILABLE"}


class ExamMixin:
    """Requiere de MissionRunner: _config, _hooks, _live, _bus, _arbiter, _monotonic, _wall_clock,
    _event, _record, _safe_publish, _api_lock, _api_cancels, _send_attempt, _will_retry, _offline,
    _wait_light_check, _floor_pause, _floor_call, _floor_watch_on, _floor_driving."""

    def _exam_init(self) -> None:
        self._exam_lock = threading.Lock()
        self._exams: list[dict[str, Any]] = []
        self._exam_threads: list[threading.Thread] = []
        self._exam_seq = 0
        self._exam_running: dict[str, str] | None = None  # {"id", "origin"} mientras corre foto + modelo
        self._prompt: dict[str, Any] = {"state": PROMPT_NONE, "exam_id": None}
        self._episode_examined = False
        self._exam_started_at = 0.0
        self._timed_out_ids: set[str] = set()
        # La vigilancia del suelo se pausa/reanuda SOLO desde el hilo de misión (el hilo del examen no
        # toca la cámara compartida mientras ``_check_floor`` la usa).
        self._exam_floor_paused = False
        self._avoid_pending = False  # SORTEAR aceptado: el bucle cierra el tramo y abre el de maniobra
        self._exam_multi_id: str | None = None  # id del examen en curso si es de varias vistas

    # --- instantánea -----------------------------------------------------------
    def exams_snapshot(self) -> list[dict[str, Any]]:
        with self._exam_lock:
            exams = list(self._exams)
        return [self._public_exam(exam) for exam in exams]

    def prompt_snapshot(self) -> dict[str, Any]:
        with self._exam_lock:
            return {"state": self._prompt["state"], "exam_id": self._prompt["exam_id"],
                    "avoid_enabled": bool(self._config.avoid_enabled)}

    def exam_running_snapshot(self) -> dict[str, str] | None:
        with self._exam_lock:
            return dict(self._exam_running) if self._exam_running else None

    def _public_exam(self, exam: dict[str, Any]) -> dict[str, Any]:
        public = {key: exam[key] for key in ("id", "origin", "at", "photo", "internet_at_capture")}
        public["local"] = dict(exam["local"])
        public["api"] = self._exam_api_view(exam)
        public["views"] = [self._public_view(view) for view in exam.get("views", ())]
        return public

    def _exam_api_view(self, exam: dict[str, Any]) -> dict[str, Any]:
        entry = exam.get("_entry")
        if entry is None:
            return {"state": "DISABLED", "reason": exam.get("api_reason"), "attempts": 0,
                    "next_at_s": None, "report": None}
        with self._api_lock:
            state, reason, attempts = entry["state"], entry.get("reason"), entry.get("attempts", 0)
            next_at, report = entry.get("_next_at"), entry.get("report")
            report = dict(report) if report else None
        state = state if state in _API_VIEW_STATES else "UNAVAILABLE"
        retry_in = None if next_at is None else round(max(0.0, next_at - time.monotonic()), 1)
        return {"state": state, "reason": reason, "attempts": attempts,
                "next_at_s": retry_in if state == "RETRYING" else None, "report": report}

    # --- estado ----------------------------------------------------------------
    def _exam_busy(self) -> bool:
        with self._exam_lock:
            return self._exam_running is not None

    def _set_prompt(self, state: str, exam_id: str | None) -> None:
        with self._exam_lock:
            self._prompt = {"state": state, "exam_id": exam_id}

    def _exam_reset_for_new_leg(self) -> None:
        """Tras una pausa o un tramo nuevo: la pregunta del obstáculo caduca y cada espera vuelve a examinarse."""
        self._episode_examined = False
        with self._exam_lock:
            self._prompt = {"state": PROMPT_NONE, "exam_id": None}

    def _exam_gate(self, command: DriveCommand) -> DriveCommand:
        """Mientras un examen toma la foto, los motores se quedan a 0 pase lo que pase.

        Se llama en cada ciclo del hilo de misión: aquí se vigila el plazo y se reanuda el suelo.
        """
        self._exam_check_timeout(stop_mission=True)
        self._exam_resume_floor()
        if command.speed != 0 and self._exam_busy():  # != 0: también marcha atrás (defensivo)
            return DriveCommand(0.0, 0.0, MotionState.HOLD, EXAM_REASON)
        return command

    def _exam_resume_floor(self) -> None:
        """Hilo de misión: al acabar la foto, reanuda la vigilancia del suelo si el tramo sigue en marcha."""
        if not self._exam_floor_paused or self._exam_busy():
            return
        self._exam_floor_paused = False
        if self._floor_driving:
            self._floor_call("resume")

    def _exam_timeout_s(self) -> float:
        return EXAM_VIEWS_TIMEOUT_S if self._exam_multi_id is not None else EXAM_TIMEOUT_S

    def _exam_check_timeout(self, *, stop_mission: bool) -> None:
        """Si el examen supera EXAM_TIMEOUT_S: se publica como fallido y (en marcha) se pide parada.

        NUNCA se suelta la compuerta de motores por timeout: ``_exam_running`` solo lo borra el propio hilo
        al terminar; mientras tanto el robot sigue parado y la misión termina con la parada MISSION.
        """
        with self._exam_lock:
            running = self._exam_running
            if (running is None or running["id"] in self._timed_out_ids
                    or self._monotonic() - self._exam_started_at < self._exam_timeout_s()):
                return
            origin, exam_id = running["origin"], running["id"]
            self._timed_out_ids.add(exam_id)
        exam = self._exam_record(origin, exam_id, None, _local("INCIDENCIA", None, 0.0, EXAM_TIMEOUT_REASON))
        exam["api_reason"] = EXAM_TIMEOUT_REASON
        with self._exam_lock:
            self._exams.insert(0, exam)
            del self._exams[MAX_EXAMS:]
            if self._prompt["exam_id"] == exam_id:
                self._prompt = {"state": PROMPT_NONE, "exam_id": None}
        self._record(f"EXAM_RESULT:{origin}:{exam_id}:{EXAM_TIMEOUT_REASON}")
        if stop_mission:
            self._mission_stop(EXAM_TIMEOUT_REASON)
        self._safe_publish()

    def _obstacle_exam_tick(self, command: DriveCommand) -> None:
        """Una vez por espera ante el obstáculo (a <= stop_cm) lanza el examen automático."""
        holding = command.state is MotionState.HOLD and (
            command.reason in _hold_reasons() or command.reason == EXAM_REASON)
        if not holding:
            self._episode_examined = False
            if self.prompt_snapshot()["state"] in (PROMPT_ASK, PROMPT_EXAMINING):
                self._set_prompt(PROMPT_NONE, None)  # el obstáculo ya no está: la pregunta no tiene sentido
            return
        if (not self._config.obstacle_exam or self._episode_examined
                or command.reason != "OBSTACLE_STOP_DISTANCE"):
            return
        self._episode_examined = True
        exam_id = self._next_exam_id("obs")
        if not self._config.obstacle_photo:
            self._set_prompt(PROMPT_ASK, exam_id)  # sin foto: solo la pregunta SEGUIR/SORTEAR
            self._record(f"OBSTACLE_ASK:{exam_id}")
            self._safe_publish()
            return
        self._set_prompt(PROMPT_EXAMINING, exam_id)  # antes del hilo: su resultado pasa a ASK
        if not self._start_exam("OBSTACULO", exam_id):
            self._set_prompt(PROMPT_NONE, None)

    # --- lanzar un examen --------------------------------------------------------
    def _next_exam_id(self, prefix: str) -> str:
        self._exam_seq += 1
        return f"{prefix}-{self._exam_seq}"

    def _start_exam(self, origin: str, exam_id: str) -> bool:
        """Foto + modelo + API en un hilo. False si ya hay uno en curso (nunca dos a la vez)."""
        with self._exam_lock:
            if self._exam_running is not None:
                return False
            self._exam_running = {"id": exam_id, "origin": origin}
            self._exam_multi_id = exam_id if self._views_wanted() else None  # el modo se fija al empezar
            self._exam_started_at = self._monotonic()
        self._event(f"EXAM_STARTED:{origin}:{exam_id}")
        if self._floor_watch_on and self._hooks.capture_photo is not None:
            self._floor_pause()  # hilo de misión: rpicam-still necesita la cámara libre
            self._exam_floor_paused = True
        thread = threading.Thread(target=self._exam_thread, args=(origin, exam_id), name="examen", daemon=True)
        try:
            thread.start()
        except Exception as error:  # noqa: BLE001 - sin hilo no hay examen, pero los motores no se quedan bloqueados
            with self._exam_lock:
                self._exam_running = None
                self._exam_multi_id = None
            self._exam_resume_floor()
            self._hooks.log(f"examen no iniciado: {type(error).__name__}")
            self._event(f"EXAM_START_FAILED:{origin}:{exam_id}")
            return False
        self._exam_threads = [t for t in self._exam_threads if t.is_alive()] + [thread]
        return True

    def join_exams(self, timeout_s: float = 5.0) -> None:
        """Espera acotada a los hilos de examen (cierre de la misión y pruebas)."""
        deadline = time.monotonic() + max(0.0, timeout_s)
        for thread in list(self._exam_threads):
            if thread is not threading.current_thread():
                thread.join(timeout=max(0.0, deadline - time.monotonic()))

    def _exam_thread(self, origin: str, exam_id: str) -> None:
        if self._exam_multi_id == exam_id:
            self._exam_thread_views(origin, exam_id)  # mission_views: varias vistas, cámara siempre de vuelta a la base
            return
        exam: dict[str, Any] | None = None
        requests: list[Any] = []
        try:
            exam, requests = self._exam_capture(origin, exam_id)
        except Exception as error:  # noqa: BLE001 - un examen roto nunca para nada
            self._hooks.log(f"examen fallido: {type(error).__name__}")
            exam = self._exam_record(origin, exam_id, None, _local("INCIDENCIA", None, 0.0,
                                                                    f"EXAM_ERROR:{type(error).__name__}"))
        cancel = None
        if exam is not None:
            cancel = self._exam_prepare_api(exam, requests)  # la entrada de API existe ya al publicar
        self._exam_finish_local(origin, exam_id, exam)
        if exam is not None and cancel is not None and not self._exam_was_timed_out(exam_id):
            self._exam_api_loop(exam["_entry"], requests[0], cancel)
            self._safe_publish()

    def _exam_was_timed_out(self, exam_id: str) -> bool:
        with self._exam_lock:
            return exam_id in self._timed_out_ids

    def _exam_capture(self, origin: str, exam_id: str) -> tuple[dict[str, Any], list[Any]]:
        hooks = self._hooks
        if hooks.capture_photo is None or hooks.classify is None:
            exam = self._exam_record(origin, exam_id, None, _local("INCIDENCIA", None, 0.0,
                                                                    "LOCAL_AI_NOT_CONFIGURED"))
            return exam, []
        from robotica.external_report import photo_basename
        from robotica.station_inspection import inspect_station

        self._wait_light_check()
        # La cámara del suelo ya está pausada por el hilo de misión (_start_exam) y la reanuda él.
        result = inspect_station(
            capture=hooks.capture_photo, classify=hooks.classify, photos=1, wait=lambda _s: None,
            clock=self._wall_clock, min_confidence=hooks.min_confidence, station_id=f"EXAMEN-{origin}",
            distance_obs=self._live.last_valid_observation, log_incident=None,
            prepare_report=hooks.prepare_report)
        path = str(result.photo) if getattr(result, "photo", None) else None
        photo = photo_basename(path) if path else None
        confidence = getattr(result, "confidence", 0.0)
        local = _local("OK" if str(getattr(result, "decision", "")) == "OK" else "INCIDENCIA",
                       getattr(result, "category", None),
                       float(confidence) if isinstance(confidence, (int, float)) else 0.0,
                       str(getattr(result, "reason", "") or ""))
        exam = self._exam_record(origin, exam_id, photo, local)
        requests = [r for r in (getattr(result, "report_requests", None) or ()) if r is not None]
        if not requests and getattr(result, "report_request", None) is not None:
            requests = [result.report_request]
        return exam, requests

    def _exam_record(self, origin: str, exam_id: str, photo: str | None, local: dict[str, Any]) -> dict[str, Any]:
        internet = self._offline.state
        if photo:
            self._offline.note_photo(photo)
        if internet == "SIN_INTERNET":
            self._offline.add_event("VEREDICTO_LOCAL", f"{local['decision']} {local['category'] or ''}".strip())
        return {"id": exam_id, "origin": origin, "at": self._wall_clock().isoformat(), "photo": photo,
                "local": local, "internet_at_capture": internet, "_entry": None, "api_reason": None}

    def _exam_finish_local(self, origin: str, exam_id: str, exam: dict[str, Any] | None) -> None:
        """Publica el veredicto local, libera los motores y, si era el examen del obstáculo, pregunta."""
        asked = False
        with self._exam_lock:
            if exam_id in self._timed_out_ids:
                exam = None  # ya se publicó como EXAM_TIMEOUT; el resultado tardío se descarta
            if exam is not None:
                self._exams.insert(0, exam)
                del self._exams[MAX_EXAMS:]
            self._exam_running = None
            self._exam_multi_id = None
            if (origin == "OBSTACULO" and self._prompt["exam_id"] == exam_id
                    and self._prompt["state"] == PROMPT_EXAMINING):
                self._prompt = {"state": PROMPT_ASK, "exam_id": exam_id}
                asked = True
        if exam is not None:
            self._record(f"EXAM_RESULT:{origin}:{exam_id}:{exam['local']['decision']}")
        if asked:
            self._record(f"OBSTACLE_ASK:{exam_id}")
        self._safe_publish()

    # --- API del examen (segundo plano, reutiliza el envío de la inspección) ----------
    def _exam_prepare_api(self, exam: dict[str, Any], requests: list[Any]) -> threading.Event | None:
        """Rellena la entrada de API ANTES de publicar el examen. Devuelve el cancel si hay que enviar."""
        if self._hooks.send_report is None:
            exam["api_reason"] = "API_NOT_CONFIGURED"
            return None
        if not requests:
            exam["api_reason"] = "NO_REPORT_REQUEST"
            exam["_entry"] = _failed_entry("NO_REPORT_REQUEST")
            return None
        from robotica.mission_runner import _new_photo_entry

        exam["_entry"] = _new_photo_entry(0, requests[0])
        cancel = threading.Event()
        with self._api_lock:  # los lectores del runner copian la lista (list(...)); aquí se serializa el alta
            self._api_cancels.append(cancel)
        return cancel

    def _exam_api_loop(self, entry: dict[str, Any], request: Any, cancel: threading.Event,
                       deadline: float | None = None) -> None:
        """``deadline`` común (varias vistas): la ventana de reintentos es una sola para todas, no una por foto."""
        from robotica.mission_runner import _photo_fields

        interval = self._config.api_retry_s
        if deadline is None:
            deadline = time.monotonic() + self._config.api_retry_window_s
        attempts = 0
        while True:
            attempts += 1
            state, report = self._send_attempt(request, round_id=self._round, position=0, attempt=attempts)
            if not self._will_retry(state, report, cancel, interval, deadline):
                self._exam_set_entry(entry, _photo_fields(state, self._stamped(state, report), attempts, None))
                break
            self._exam_set_entry(entry, _photo_fields(
                ApiReportState.RETRYING, self._stamped(ApiReportState.RETRYING, report), attempts,
                time.monotonic() + interval))
            self._safe_publish()
            if cancel.wait(interval) or time.monotonic() > deadline:
                self._exam_set_entry(entry, _photo_fields(
                    ApiReportState.UNAVAILABLE, self._stamped(ApiReportState.UNAVAILABLE, report), attempts, None))
                break
        self._safe_publish()

    def _exam_set_entry(self, entry: dict[str, Any], fields: dict[str, Any]) -> None:
        with self._api_lock:
            entry.update(fields)
        self._safe_publish()

    # --- examen de bahía en la lista ----------------------------------------------------
    def _register_bay_exam(self, result: Any, station_id: str, entry: dict[str, Any] | None) -> None:
        """La inspección de bahía también sale en ``exams`` (origen BAHIA); la API es la de su primera foto."""
        from robotica.external_report import photo_basename

        path = str(result.photo) if getattr(result, "photo", None) else None
        confidence = getattr(result, "confidence", 0.0)
        local = _local("OK" if str(getattr(result, "decision", "")) == "OK" else "INCIDENCIA",
                       getattr(result, "category", None),
                       float(confidence) if isinstance(confidence, (int, float)) else 0.0,
                       str(getattr(result, "reason", "") or ""))
        exam = self._exam_record("BAHIA", self._next_exam_id(f"bahia-r{self._round}"), photo_basename(path) if path else None, local)
        exam["_entry"] = entry
        if entry is None:
            exam["api_reason"] = "API_NOT_CONFIGURED" if self._hooks.send_report is None else "NO_REPORT_REQUEST"
        with self._exam_lock:
            self._exams.insert(0, exam)
            del self._exams[MAX_EXAMS:]
        self._start_bay_views()  # tras la inspección oficial, sin tocar su foto ni su veredicto

    # --- comandos del obstáculo ------------------------------------------------------------
    def _prompt_state(self) -> str:
        with self._exam_lock:
            return self._prompt["state"]

    def _note_avoid_phase(self, policy: Any) -> None:
        """Una vez por cambio de fase de la maniobra (``AVOID_PHASE:<fase>``); las políticas de línea no la tienen."""
        phase = getattr(policy, "maneuver_phase", None)
        if isinstance(phase, str) and phase != self._avoid_phase_seen:
            self._avoid_phase_seen = phase
            self._event(f"AVOID_PHASE:{phase}")

    def _begin_avoid_leg(self) -> Any | None:
        """Tras un SORTEAR aceptado y con el tramo de línea ya cerrado: política de la maniobra (o None si falla).

        La maniobra corre como un tramo más del bucle de conducción (armado, latidos, árbitro, pausa y
        pérdida de enlace siguen funcionando). ``obstacle_prompt`` pasa a AVOIDING durante el tramo.
        """
        exam_id = self.prompt_snapshot()["exam_id"]
        self._avoid_pending = False
        self._avoid_phase_seen = None
        # Un SORTEAR diferido o duplicado no puede lanzar una segunda maniobra.
        self._deferred_commands = [c for c in self._deferred_commands if getattr(c, "kind", None) != "SORTEAR"]
        try:
            policy = self._avoid_policy_factory()
        except Exception as error:  # noqa: BLE001 - sin maniobra no se mueve nada: parada
            from robotica.stop_arbiter import StopSource

            self._arbiter.request(StopSource.INTERNAL_ERROR, f"AVOID_ERROR:{type(error).__name__}")
            self._set_prompt(PROMPT_NONE, None)
            return None
        self._reset_after_link_resume()  # estado del tramo limpio (borra la pregunta del obstáculo)
        self._set_prompt(PROMPT_AVOIDING, exam_id)
        self._event(f"AVOID_STARTED:{getattr(policy, 'side', '')}")
        return policy

    def _end_avoid_leg(self, outcome: str) -> None:
        """Fin del tramo de maniobra: éxito (AVOID_DONE) o cualquier otra salida; la pregunta ya no tiene sentido."""
        self._set_prompt(PROMPT_NONE, None)
        if outcome == AVOID_FINISHED_OUTCOME:
            self._event("AVOID_DONE")

    def _command_follow(self, intent_id: str) -> str | None:
        """SEGUIR: «ya lo hemos retirado». Solo borra la pregunta; la vía libre la sigue decidiendo la política."""
        if self.prompt_snapshot()["state"] != PROMPT_ASK:
            return "NO_OBSTACLE_PROMPT"
        self._set_prompt(PROMPT_NONE, None)
        self._event(f"COMMAND_ACCEPTED:SEGUIR:{intent_id}")
        return None

    def _command_avoid(self, intent_id: str, context: str = "RUN") -> str | None:
        """SORTEAR: solo valida y marca la petición. El tramo de línea se cierra y la maniobra la corre el bucle."""
        if not self._config.avoid_enabled:
            return "AVOID_DISABLED"
        if context not in ("RUN", "HELD"):
            return "NOT_RUNNING"
        if self._config.patrol is not None:
            return "AVOID_UNAVAILABLE_IN_PATROL"
        prompt = self.prompt_snapshot()
        if prompt["state"] != PROMPT_ASK:
            return "NO_OBSTACLE_PROMPT"
        if not str(intent_id).startswith(f"sortear-{prompt['exam_id']}-"):
            return "AVOID_STALE_PROMPT"  # la orden no corresponde a la pregunta ASK vigente
        if self._avoid_policy_factory is None:
            return AVOID_NOT_IMPLEMENTED
        self._avoid_pending = True
        self._set_prompt(PROMPT_AVOIDING, prompt["exam_id"])
        self._event(f"COMMAND_ACCEPTED:SORTEAR:{intent_id}")
        return None


def _hold_reasons() -> frozenset[str]:
    from robotica.mission_runner import OBSTACLE_HOLD_REASONS

    return OBSTACLE_HOLD_REASONS


def _local(decision: str, category: str | None, confidence: float, reason: str) -> dict[str, Any]:
    return {"decision": decision, "category": category if isinstance(category, str) and category else None,
            "confidence": round(float(confidence), 3), "reason": reason[:80]}


def _failed_entry(reason: str) -> dict[str, Any]:
    return {"state": ApiReportState.UNAVAILABLE.value, "reason": reason, "attempts": 0, "report": None,
            "_next_at": None}
