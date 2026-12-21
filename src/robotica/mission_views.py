"""Examen con varias vistas (``--examen-vistas``): 5 fotos con el robot PARADO moviendo SOLO los servos de la cámara.

Poses (lógicas, relativas a la base ``pan_b``/``tilt_b`` de ``--camara-suelo``): FRENTE (la base), IZQUIERDA,
DERECHA, ARRIBA y ABAJO. Convención del repo (camera_servo): pan positivo = DERECHA del robot, tilt positivo =
ARRIBA; el signo físico y los límites medidos en banco ya los aplica ``RobotHatCameraServo`` (recorta a ellos).

Seguridad (todo se cumple dentro del hilo del examen, con ``_exam_running`` puesto => ``_exam_gate`` mantiene
los motores a 0 de principio a fin):

* Solo se mueven los servos de la cámara (nunca dirección ni motores) y solo mientras hay un examen en curso.
* La cámara vuelve SIEMPRE a la base en un ``finally``. Si la vuelta falla se pide ``StopSource.MISSION``
  (``CAMERA_RETURN_FAILED``) ANTES de soltar ``_exam_running``: el robot no vuelve a andar en esa misión.
* Antes de cada vista se comprueba la parada (árbitro enclavado, pausa, enlace perdido, plazo agotado): si hay
  parada no se hacen más fotos, se vuelve a la base y se cierra el examen. La parada nunca espera a este hilo.
* Plazo ``EXAM_VIEWS_TIMEOUT_S`` (mission_exam) con el mismo comportamiento que el examen de una foto.
* La IA y la API nunca mueven nada. La API se envía DESPUÉS de devolver la cámara y liberar los motores.

RIESGO A MEDIR EN BANCO (no forzado): las órdenes I2C del servo de la cámara salen del hilo del examen mientras el
hilo de misión puede hacer ``drive.stop()`` o leer el ADC. No hay un cerrojo de HAT en proceso en
``robot_hat_backend``/``steering_backend``/``camera_servo`` (``hat_lock`` es entre procesos); la parada del motor
nunca espera a este hilo. Comprobar en banco que una escritura concurrente no pierde un ``stop()``.

La referencia de suelo solo vale para FRENTE: el resto de poses se clasifican con ``hooks.classify_model``
(modelo sin referencia, ni veto ni umbral de suelo).
"""

from __future__ import annotations

import threading
import time
from typing import Any

from robotica.mission_exam import _failed_entry, _local

VIEW_FRENTE, VIEW_IZQUIERDA, VIEW_DERECHA, VIEW_ARRIBA, VIEW_ABAJO = (
    "FRENTE", "IZQUIERDA", "DERECHA", "ARRIBA", "ABAJO")
VIEW_POSES = (VIEW_FRENTE, VIEW_IZQUIERDA, VIEW_DERECHA, VIEW_ARRIBA, VIEW_ABAJO)
MODE_FRENTE, MODE_VARIAS = "FRENTE", "VARIAS"
API_FRENTE_Y_SOSPECHOSA, API_TODAS = "frente_y_sospechosa", "todas"
VIEW_PAN_OFFSET_DEG = 30.0  # IZQUIERDA = base - 30, DERECHA = base + 30 (pan positivo = derecha)
VIEW_TILT_UP_DEG = 25.0
VIEW_TILT_DOWN_DEG = -5.0
VIEW_SETTLE_S = 0.3  # el servo va a 60 °/s: se espera el asentamiento antes de cada foto
VIEWS_CLOSE_GRACE_S = 8.0  # cierre normal de la misión: se deja acabar un barrido en curso (acotado)
VIEWS_CLOSE_RETURN_S = 3.0  # tras avisar del cierre: tiempo para la vista en curso y la vuelta a la base
WATCHDOG_CHUNK_S = 0.2  # las esperas del cierre latidan al watchdog de systemd (WatchdogSec=1 s)
VIEWS_UNAVAILABLE = "VIEWS_UNAVAILABLE"
RETURN_FAILED_REASON = "CAMERA_RETURN_FAILED"
VIEW_NOT_SENT = "VIEW_NOT_SENT"
BAY_VIEWS_ORIGIN = "BAHIA_VISTAS"
_COMMAND_MODES = {"VISTAS_FRENTE": MODE_FRENTE, "VISTAS_VARIAS": MODE_VARIAS}


class ViewsMixin:
    """Requiere de MissionRunner y ExamMixin: _hooks, _arbiter, _live, _bus, _config, _event, _record,
    _offline, _exam_lock, _exam_multi_id, _exam_busy, _start_exam, _exam_record, _exam_finish_local."""

    def _views_init(self) -> None:
        self._views_mode = MODE_FRENTE
        self._views_closing = threading.Event()  # la misión se cierra: el barrido no hace más fotos
        self._views_driving = False  # el examen en curso empezó con un tramo en marcha

    # --- disponibilidad y modo --------------------------------------------------------
    def views_available(self) -> bool:
        return self._hooks.camera_servo is not None and self._hooks.camera_base is not None

    def _views_wanted(self) -> bool:
        """Sin tomar ``_exam_lock`` (se llama con él puesto): el modo es una cadena que se asigna de una vez."""
        return self.views_available() and self._views_mode == MODE_VARIAS

    def views_mode_snapshot(self) -> dict[str, Any]:
        return {"available": self.views_available(), "mode": self._views_mode, "poses": list(VIEW_POSES)}

    def _command_views(self, kind: str, intent_id: str) -> str | None:
        """Cambia el modo del PRÓXIMO examen; no mueve nada y el examen en curso sigue igual."""
        if not self.views_available():
            return VIEWS_UNAVAILABLE
        self._views_mode = _COMMAND_MODES[kind]
        self._event(f"COMMAND_ACCEPTED:{kind}:{intent_id}")
        return None

    def _views_close_wait(self) -> None:
        """Cierre de la misión (hilo de misión): espera acotada a que un barrido devuelva la cámara a la base.

        Se espera en trozos de 0,2 s latiendo al watchdog. Con parada enclavada el barrido se
        corta ya (``_views_closing``); en un cierre normal se le deja acabar ``VIEWS_CLOSE_GRACE_S`` y luego se corta.
        """
        if self._exam_multi_id is not None:
            if self._arbiter():  # parada enclavada (también la de señales y Ctrl+C): se corta ya
                self._views_closing.set()
            grace_end = time.monotonic() + VIEWS_CLOSE_GRACE_S
            while self._exam_busy() and time.monotonic() < grace_end:
                self._watchdog_join(WATCHDOG_CHUNK_S)
            self._views_closing.set()
            hard_end = time.monotonic() + VIEWS_CLOSE_RETURN_S
            while self._exam_busy() and time.monotonic() < hard_end:
                self._watchdog_join(WATCHDOG_CHUNK_S)
        end = time.monotonic() + 1.0
        while time.monotonic() < end and any(t.is_alive() for t in self._exam_threads
                                              if t is not threading.current_thread()):
            self._watchdog_join(WATCHDOG_CHUNK_S)

    def _watchdog_join(self, seconds: float) -> None:
        try:
            self._hooks.notify_watchdog()
        except Exception:  # noqa: BLE001 - el latido nunca rompe el cierre
            pass
        self.join_exams(seconds)

    def _views_poses(self) -> list[tuple[str, float, float]]:
        pan, tilt = self._hooks.camera_base
        return [(VIEW_FRENTE, pan, tilt), (VIEW_IZQUIERDA, pan - VIEW_PAN_OFFSET_DEG, tilt),
                (VIEW_DERECHA, pan + VIEW_PAN_OFFSET_DEG, tilt), (VIEW_ARRIBA, pan, tilt + VIEW_TILT_UP_DEG),
                (VIEW_ABAJO, pan, tilt + VIEW_TILT_DOWN_DEG)]

    # --- examen extra tras la inspección oficial de la bahía ---------------------------------
    def _start_bay_views(self) -> None:
        """Modo VARIAS: tras la inspección oficial, un examen extra ``BAHIA_VISTAS`` (no cambia la oficial)."""
        if not self._views_wanted():
            return
        if not self._start_exam(BAY_VIEWS_ORIGIN, self._next_exam_id(f"bahiavistas-r{self._round}")):
            self._record("BAY_VIEWS_NOT_STARTED")

    # --- hilo del examen --------------------------------------------------------------------
    def _exam_thread_views(self, origin: str, exam_id: str) -> None:
        exam: dict[str, Any] | None = None
        jobs: list[tuple[dict[str, Any], Any, Any]] = []
        try:
            exam = self._exam_capture_views(origin, exam_id)  # la cámara ya está de vuelta en la base al salir
        except Exception as error:  # noqa: BLE001 - un examen roto nunca para nada
            self._hooks.log(f"examen de vistas fallido: {type(error).__name__}")
            exam = self._exam_record(origin, exam_id, None, _local("INCIDENCIA", None, 0.0,
                                                                    f"EXAM_ERROR:{type(error).__name__}"))
            exam["views"] = []
        jobs = self._views_prepare_api(exam)
        self._exam_finish_local(origin, exam_id, exam)  # libera los motores
        try:
            if not self._exam_was_timed_out(exam_id):
                deadline = time.monotonic() + self._config.api_retry_window_s  # ventana TOTAL, no una por vista
                for entry, request, cancel in jobs:
                    self._exam_api_loop(entry, request, cancel, deadline)
                self._safe_publish()
        finally:  # fin o plazo vencido: ningún reintento queda vivo ni su cancel en la lista
            self._views_drop_cancels([cancel for _entry, _request, cancel in jobs])

    def _views_drop_cancels(self, cancels: list[Any]) -> None:
        for cancel in cancels:
            cancel.set()
        with self._api_lock:
            self._api_cancels[:] = [c for c in self._api_cancels if c not in cancels]

    def _exam_capture_views(self, origin: str, exam_id: str) -> dict[str, Any]:
        hooks = self._hooks
        if hooks.capture_photo is None or hooks.classify is None:
            exam = self._exam_record(origin, exam_id, None, _local("INCIDENCIA", None, 0.0, "LOCAL_AI_NOT_CONFIGURED"))
            exam["views"] = []
            return exam
        self._wait_light_check()
        self._event(f"VIEWS_STARTED:{origin}:{exam_id}")
        self._views_driving = self._driving()
        views: list[dict[str, Any]] = []
        try:
            for index, (pose, pan, tilt) in enumerate(self._views_poses()):
                if index > 0 and self._views_must_stop(exam_id):  # FRENTE (sin mover el servo) siempre se hace
                    self._record(f"VIEWS_ABORTED:{exam_id}:{len(views)}")
                    break
                view, servo_failed = self._take_view(origin, pose, pan, tilt)
                views.append(view)
                if servo_failed:  # servo roto: no se siguen moviendo poses, directo a la vuelta a base
                    self._record(f"VIEWS_ABORTED:{exam_id}:{len(views)}")
                    break
        finally:
            self._views_return_to_base()
        self._event(f"VIEWS_FINISHED:{origin}:{exam_id}")
        return self._views_exam(origin, exam_id, views)

    def _driving(self) -> bool:
        return self._live.drive_started is not None and self._live.drive_ended is None

    def _views_must_stop(self, exam_id: str) -> bool:
        """Entre vistas: plazo o cierre siempre; parada, pausa o enlace caído solo si el examen empezó con un tramo
        en marcha (con el robot ya parado en reposo/pausa un EXAMINAR debe poder hacer todas las vistas)."""
        if self._views_closing.is_set() or self._exam_was_timed_out(exam_id):
            return True
        if not self._views_driving:
            return False
        return bool(self._arbiter() or self._live.paused or self._live.link_paused or not self._link_alive())

    def _views_move(self, pan: float, tilt: float) -> None:
        if not self._exam_busy():  # defensa: los servos solo se mueven con la compuerta de motores puesta
            raise RuntimeError("camera moved outside an exam")
        servo = self._hooks.camera_servo
        servo.set_pan(pan)
        servo.set_tilt(tilt)

    def _views_return_to_base(self) -> None:
        """Cámara a la pose base. Si falla: parada MISSION antes de que el hilo suelte la compuerta de motores."""
        pan, tilt = self._hooks.camera_base
        servo = self._hooks.camera_servo
        failure: Exception | None = None
        for move, value in ((servo.set_pan, pan), (servo.set_tilt, tilt)):  # cada eje se intenta aunque falle el otro
            try:
                move(value)
            except Exception as error:  # noqa: BLE001 - cualquier fallo del servo cuenta
                failure = error
        if failure is None:
            return
        self._hooks.log(f"vuelta de la cámara a la base fallida: {type(failure).__name__}")
        self._record(f"{RETURN_FAILED_REASON}:{type(failure).__name__}")
        from robotica.stop_arbiter import StopSource

        try:
            self._arbiter.request(StopSource.MISSION, RETURN_FAILED_REASON)
        except Exception as error:  # noqa: BLE001 - no hay nada más que hacer que dejar rastro
            self._hooks.log(f"parada por cámara no aplicada: {type(error).__name__}")

    # --- una vista -----------------------------------------------------------------------------
    def _take_view(self, origin: str, pose: str, pan: float, tilt: float) -> tuple[dict[str, Any], bool]:
        """(vista, fallo_de_servo): si el servo falla no se siguen moviendo las demás poses."""
        servo_failed = False
        view = {"pose": pose, "pan_deg": None, "tilt_deg": None, "photo": None, "floor_reference": False,
                "local": _local("INCIDENCIA", None, 0.0, "VIEW_ERROR:NotTaken"),
                "_entry": None, "api_reason": VIEW_NOT_SENT, "_request": None,
                "internet_at_capture": self._offline.state}  # con o sin wifi al hacer la foto (panel)
        try:
            if pose != VIEW_FRENTE:
                try:
                    self._views_move(pan, tilt)
                except Exception:
                    servo_failed = True
                    raise
                time.sleep(VIEW_SETTLE_S)  # asentamiento del servo antes de la foto
            servo = self._hooks.camera_servo
            view["pan_deg"] = _angle(getattr(servo, "last_pan_deg", None), pan)
            view["tilt_deg"] = _angle(getattr(servo, "last_tilt_deg", None), tilt)
            self._classify_view(origin, pose, view)
        except Exception as error:  # noqa: BLE001 - una vista rota no impide las demás
            self._hooks.log(f"vista {pose} fallida: {type(error).__name__}")
            view["local"] = _local("INCIDENCIA", None, 0.0, f"VIEW_ERROR:{type(error).__name__}")
        return view, servo_failed

    def _classify_view(self, origin: str, pose: str, view: dict[str, Any]) -> None:
        from robotica.external_report import photo_basename
        from robotica.station_inspection import KIND_CAPTURE_FAILED, KIND_ERROR, inspect_station

        hooks = self._hooks
        # La referencia de suelo SOLO vale para FRENTE; el resto va con el modelo a secas (sin veto ni umbral de suelo).
        classify = hooks.classify if pose == VIEW_FRENTE else (hooks.classify_model or hooks.classify)
        used_reference = []

        def classify_and_note(photo: Any) -> Any:
            result = classify(photo)
            used_reference.append(getattr(result, "floor_reference", None) is not None)
            return result

        result = inspect_station(
            capture=hooks.capture_photo, classify=classify_and_note, photos=1, wait=lambda _s: None,
            clock=self._wall_clock, min_confidence=hooks.min_confidence, station_id=f"EXAMEN-{origin}-{pose}",
            distance_obs=self._live.last_valid_observation, log_incident=None, prepare_report=hooks.prepare_report)
        path = str(result.photo) if getattr(result, "photo", None) else None
        view["photo"] = photo_basename(path) if path else None
        confidence = getattr(result, "confidence", 0.0)
        reason = str(getattr(result, "reason", "") or "")
        votes = getattr(result, "votes", None) or ()
        if votes and votes[0].kind in (KIND_CAPTURE_FAILED, KIND_ERROR):  # el motivo real, no el agregado
            reason = _view_error_reason(votes[0].reason)
        elif path is None:
            reason = _view_error_reason(reason)
        view["local"] = _local("OK" if str(getattr(result, "decision", "")) == "OK" else "INCIDENCIA",
                               getattr(result, "category", None),
                               float(confidence) if isinstance(confidence, (int, float)) else 0.0, reason)
        view["floor_reference"] = pose == VIEW_FRENTE and any(used_reference)
        requests = [r for r in (getattr(result, "report_requests", None) or ()) if r is not None]
        if not requests and getattr(result, "report_request", None) is not None:
            requests = [result.report_request]
        view["_request"] = requests[0] if requests else None

    # --- agregado del examen -------------------------------------------------------------------
    def _views_exam(self, origin: str, exam_id: str, views: list[dict[str, Any]]) -> dict[str, Any]:
        front = next((v for v in views if v["pose"] == VIEW_FRENTE), None)
        worst = _most_suspicious(views)
        if worst is not None:
            local = _local("INCIDENCIA", worst["local"]["category"], worst["local"]["confidence"],
                           f"VISTA:{worst['pose']}:{worst['local']['reason']}")
        elif views:
            ref = front or views[0]
            local = _local("OK", ref["local"]["category"], ref["local"]["confidence"],
                           f"VISTA:{ref['pose']}:{ref['local']['reason']}")
        else:
            local = _local("INCIDENCIA", None, 0.0, "VIEWS_ABORTED")  # parada antes de la primera foto
        exam = self._exam_record(origin, exam_id, front["photo"] if front else None, local)
        for view in views:
            if view is not front and view["photo"]:
                self._offline.note_photo(view["photo"])
        exam["views"] = views
        exam["_suspicious"] = worst["pose"] if worst is not None else None
        return exam

    def _views_prepare_api(self, exam: dict[str, Any]) -> list[tuple[dict[str, Any], Any, Any]]:
        """Entradas de API de las vistas que se envían (ANTES de publicar). El examen toma la de FRENTE."""
        views = exam.get("views", [])
        send_all = getattr(self._hooks, "views_api", API_FRENTE_Y_SOSPECHOSA) == API_TODAS
        suspicious = exam.pop("_suspicious", None)
        jobs = []
        for view in views:
            if not (send_all or view["pose"] in (VIEW_FRENTE, suspicious)):
                continue
            cancel = self._exam_prepare_api(view, [view["_request"]] if view["_request"] is not None else [])
            if cancel is not None:
                jobs.append((view["_entry"], view["_request"], cancel))
        front = next((v for v in views if v["pose"] == VIEW_FRENTE), None)
        if front is None:  # sin vista de frente (parada antes de la primera foto): no hay informe que enviar
            if self._hooks.send_report is None:
                exam["api_reason"] = "API_NOT_CONFIGURED"
            else:
                exam["api_reason"], exam["_entry"] = "NO_REPORT_REQUEST", _failed_entry("NO_REPORT_REQUEST")
        else:
            exam["_entry"], exam["api_reason"] = front["_entry"], front["api_reason"]
        return jobs

    def _public_view(self, view: dict[str, Any]) -> dict[str, Any]:
        return {"pose": view["pose"], "pan_deg": view["pan_deg"], "tilt_deg": view["tilt_deg"],
                "photo": view["photo"], "local": dict(view["local"]), "api": self._exam_api_view(view),
                "floor_reference": bool(view["floor_reference"]),
                "internet_at_capture": view.get("internet_at_capture")}


def _most_suspicious(views: list[dict[str, Any]]) -> dict[str, Any] | None:
    """La vista INCIDENCIA de mayor confianza (a igualdad, la primera en el orden de las poses)."""
    bad = [v for v in views if v["local"]["decision"] == "INCIDENCIA"]
    if not bad:
        return None
    return max(bad, key=lambda v: v["local"]["confidence"])


def _angle(measured: Any, commanded: float) -> float:
    """Ángulo realmente aplicado (el servo recorta a sus límites) o, si no lo informa, el pedido."""
    value = measured if isinstance(measured, (int, float)) and not isinstance(measured, bool) else commanded
    return round(float(value), 1)


def _view_error_reason(reason: str) -> str:
    """``VIEW_ERROR:<Tipo>`` a partir del motivo de la inspección (MODEL_ERROR:<Tipo>, CAPTURE_ERROR:<Tipo>: ...)."""
    head, _, rest = reason.partition(":")
    kind = rest.strip().split(":", 1)[0].strip() if head in ("MODEL_ERROR", "CAPTURE_ERROR") else ""
    return f"VIEW_ERROR:{kind or 'CaptureFailed'}"
