"""Patrulla de varias bahías para ``MissionRunner`` (mixin).

Una patrulla encadena tramos: cada tramo es una conducción completa de
``_drive_and_stop`` (arma, conduce comprobando la parada y el enlace en cada ciclo,
para y desarma), así que NADA mueve el robot fuera de esa vía y el ``StopArbiter``
manda siempre. Tras cada bahía alcanzada el robot queda parado y desarmado mientras
se inspecciona (3 fotos, id ``<prefijo>-k``), se registra el resultado y se espera
(acotado) el informe de la API. Las incidencias se registran y la patrulla sigue;
el ``final_state`` agregado solo se publica al terminar. Una parada enclavada en
cualquier punto sale del bucle sin rearmar y deja la patrulla INTERRUMPIDA.

Con la patrulla activa el enlace del panel y el supervisor se vigilan TAMBIÉN con el
robot parado (inspección, espera de la API, espera de reconocimiento, cuenta atrás): si
fallan se enclava la parada y no se reanuda aunque el latido vuelva. Tras reconocer una
incidencia (``wait_ack_on_incident``) hace falta además un INICIO nuevo del panel; sin
incidencia, una pausa (``resume_delay_s``) con cuenta atrás visible antes del siguiente tramo.
"""

from __future__ import annotations

from math import ceil
from typing import Any

from robotica.patrol import (
    DECISION_INCIDENT,
    STATE_COMPLETE,
    BayResult,
    PatrolConfig,
    PatrolSummary,
    PatrolTracker,
)
from robotica.stop_arbiter import StopSource

ROUTE_COMPLETED = "ROUTE_COMPLETED"
PATROL_TIME_EXCEEDED = "PATROL_TIME_EXCEEDED"
PATROL_INCOMPLETE = "PATROL_INCOMPLETE"

START_TTL_S = 5.0  # igual que START_TTL del runner: un INICIO más viejo no vale
STAGE_LEG = "TRAYECTO"
STAGE_INSPECT = "INSPECCION"
STAGE_REPORT = "INFORME"
STAGE_ACK = "ACK"
STAGE_START = "INICIO"
STAGE_PAUSE = "PAUSA"
LABEL_WAIT_START = "ESPERANDO INICIO PARA SEGUIR"


class PatrolMixin:
    """Lógica de patrulla; se apoya en los métodos y atributos de ``MissionRunner``."""

    _config: Any
    _arbiter: Any
    _live: Any
    _bus: Any
    _monotonic: Any
    _patrol_tracker: PatrolTracker | None = None
    _patrol_current: int | None = None  # bahía en curso (None entre patrullas o en el tramo de salida)
    _patrol_active: bool = False
    _patrol_deadline: float | None = None
    _patrol_acked_bays: frozenset[int] = frozenset()  # bahías con incidencia ya reconocidas
    _patrol_stage: str | None = None
    _patrol_resume_in: int | None = None  # segundos de la cuenta atrás (None fuera de ella)
    _resume_since: float = 0.0  # un INICIO anterior a este instante no autoriza reanudar

    # --- ciclo de la patrulla -------------------------------------------------
    def _run_patrol(self) -> str:
        """Ejecuta la patrulla completa y deja el robot parado; devuelve el resultado de la ronda."""
        patrol: PatrolConfig = self._config.patrol
        tracker = PatrolTracker(patrol, self._monotonic)
        self._patrol_tracker = tracker
        self._patrol_acked_bays = frozenset()
        tracker.begin()
        self._patrol_deadline = self._monotonic() + patrol.max_total_s
        self._patrol_active = True
        try:
            outcome = self._patrol_sequence(patrol, tracker)
        finally:
            self._patrol_active = False
            self._patrol_current = None
            self._patrol_stage = self._patrol_resume_in = None
        return self._close_patrol(outcome, tracker)

    def _patrol_sequence(self, patrol: PatrolConfig, tracker: PatrolTracker) -> str:
        for number in range(1, patrol.bays + 1):
            outcome = self._patrol_bay(patrol, tracker, number)
            if outcome != ROUTE_COMPLETED:
                return outcome
        if patrol.return_to_exit:
            return self._patrol_exit(patrol, tracker)
        return ROUTE_COMPLETED

    def _patrol_bay(self, patrol: PatrolConfig, tracker: PatrolTracker, number: int) -> str:
        self._patrol_current = number
        self._patrol_stage = STAGE_LEG
        leg_started = tracker.leg_started()
        outcome = self._patrol_leg(patrol, first=number == 1)
        if outcome != ROUTE_COMPLETED:
            return outcome
        leg_s = max(0.0, self._monotonic() - leg_started)
        inspect_started = self._monotonic()
        self._patrol_stage = STAGE_INSPECT
        self._inspect_bay(tracker.station_id(number))
        inspect_s = max(0.0, self._monotonic() - inspect_started)
        position = self._odometry_now()
        extra = {} if position is None else {"distance_cm": round(position.distancia_cm, 1),
                                             "pos_cm": position.pos_cm}
        result = tracker.bay_done(number, self._live.inspection, leg_s, inspect_s, **extra)
        return self._finish_bay(patrol, result)

    def _finish_bay(self, patrol: PatrolConfig, result: BayResult) -> str:
        """Tras inspeccionar: informe de la API, reconocimiento + INICIO o pausa; todo vigilado."""
        self._patrol_watch()
        if self._arbiter.latched is not None:
            return self._stopped_outcome()
        self._patrol_stage = STAGE_REPORT
        self._await_api_report()
        self._api_thread = None
        if self._arbiter():
            return self._stopped_outcome()
        if patrol.wait_ack_on_incident and result.decision == DECISION_INCIDENT:
            resumed = self._ack_bay_incident(result, self._has_next_leg(patrol, result.n))
        elif self._has_next_leg(patrol, result.n):
            resumed = self._resume_countdown(patrol.resume_delay_s)
        else:
            resumed = True
        self._patrol_stage = None
        return ROUTE_COMPLETED if resumed else self._stopped_outcome()

    def _stopped_outcome(self) -> str:
        latched = self._arbiter.latched
        return f"STOPPED:{latched.source.value}" if latched else "STOPPED"

    @staticmethod
    def _has_next_leg(patrol: PatrolConfig, number: int) -> bool:
        return number < patrol.bays or patrol.return_to_exit

    def _ack_bay_incident(self, result: BayResult, needs_start: bool = True) -> bool:
        """Espera el reconocimiento y después un INICIO NUEVO: el ack solo no mueve el robot."""
        self._incident_unacked = True
        self._bus.expect_ack(True)
        self._patrol_stage = STAGE_ACK
        self._event(f"WAITING_INCIDENT_ACK:{result.station_id}")
        self._publish()
        acknowledged = self._wait_incident_ack()
        self._live.final_state = None  # el estado final es único y se decide al terminar
        if not acknowledged:
            return False
        self._patrol_acked_bays = self._patrol_acked_bays | {result.n}
        return self._await_resume_start() if needs_start else True

    def _await_resume_start(self) -> bool:
        """Robot parado y desarmado hasta un INICIO recibido después del reconocimiento."""
        self._resume_since = self._monotonic()
        self._patrol_stage = STAGE_START
        self._event("WAITING_RESUME_START")
        while not (self._should_exit() or self._arbiter()):
            for request in self._bus.take_start_requests():
                if self._try_resume(request):
                    return True
            self._idle_tick()
        return False

    def _try_resume(self, request: Any) -> bool:
        """Mismas condiciones que el INICIO normal: reciente, enlace vivo, supervisor listo, id nuevo."""
        intent_id, now = request.intent_id, self._monotonic()
        if request.received_monotonic < self._resume_since:
            return self._reject(intent_id, "STALE_START")
        if now - request.received_monotonic >= START_TTL_S:
            return self._reject(intent_id, "INTENT_EXPIRED")
        if intent_id in self._accepted_start_ids:
            return self._reject(intent_id, "INTENT_ID_USED")
        age = self._bus.heartbeat_age()
        if age is None or age > self._config.link_timeout_s:
            return self._reject(intent_id, "LINK_NOT_ALIVE")
        if self._config.require_supervisor:
            ready, reason = self._safe_supervisor()
            if not ready:
                return self._reject(intent_id, f"SUPERVISOR_NOT_READY:{reason}")
        self._accepted_start_ids.add(intent_id)
        self._event(f"RESUME_ACCEPTED:{intent_id}")
        return True

    def _resume_countdown(self, delay_s: float) -> bool:
        """Pausa con el robot parado; cualquier parada enclavada (o salida) la cancela."""
        if delay_s <= 0:
            return True
        deadline = self._monotonic() + delay_s
        self._patrol_stage = STAGE_PAUSE
        last: int | None = None
        try:
            while not (self._should_exit() or self._arbiter()):
                remaining = deadline - self._monotonic()
                if remaining <= 0:
                    return True
                seconds = ceil(round(remaining, 3))
                if seconds != last:
                    last, self._patrol_resume_in = seconds, seconds
                    self._hooks.log(f"REANUDA EN {seconds} s")
                self._idle_tick()
            return False
        finally:
            self._patrol_resume_in = None

    def _patrol_watch(self, external_stop: bool = True) -> bool:
        """Con la patrulla activa, enclava LINK_LOST/SUPERVISOR también con el robot parado.

        Devuelve True si hay una parada enclavada. Una vez enclavada no se libera: aunque el
        latido vuelva, la patrulla queda INTERRUMPIDA.
        """
        if not self._patrol_active:
            return False
        if not self._arbiter():
            self._check_link_and_supervisor()
            latched = self._arbiter.latched
            if latched is not None and external_stop:
                self._safe_external_stop(latched.source.value)
        return bool(self._arbiter())

    def _patrol_wait_label(self) -> str | None:
        """Etiqueta de fase mientras se espera INICIO o corre la cuenta atrás (None en otro caso)."""
        if not self._patrol_active:
            return None
        if self._patrol_resume_in is not None:
            return f"REANUDA EN {self._patrol_resume_in} s"
        return LABEL_WAIT_START if self._patrol_stage == STAGE_START else None

    def _patrol_exit(self, patrol: PatrolConfig, tracker: PatrolTracker) -> str:
        """Tramo extra hasta la marca de salida, sin inspección."""
        self._patrol_current = None
        self._patrol_stage = STAGE_LEG
        leg_started = tracker.leg_started()
        outcome = self._patrol_leg(patrol, first=False)
        if outcome != ROUTE_COMPLETED:
            return outcome
        tracker.exit_reached(max(0.0, self._monotonic() - leg_started))
        self._event("PATROL_EXIT_REACHED")
        return ROUTE_COMPLETED

    def _patrol_leg(self, patrol: PatrolConfig, *, first: bool) -> str:
        """Un tramo: comprobación previa de la parada y conducción con política nueva."""
        reason = self._stop_reason()
        if reason is not None:
            latched = self._arbiter.latched
            if latched is not None:
                self._safe_external_stop(latched.source.value)
            return reason
        self._reset_leg_state()
        outcome = self._drive_and_stop(None if first else patrol.min_gap_s)
        if outcome == ROUTE_COMPLETED and self._arbiter():
            return self._stopped_outcome()
        return outcome

    def _reset_leg_state(self) -> None:
        live = self._live
        live.drive_ended = None
        live.motion_label = None
        live.hold_since = None
        live.station_hold_s = None
        live.hold_was_obstacle = False

    def _check_patrol_deadline(self) -> None:
        """Límite total de la patrulla: enclava una parada MISSION (la ejecuta el bucle de conducción)."""
        deadline = self._patrol_deadline
        if not self._patrol_active or deadline is None or self._arbiter():
            return
        if self._monotonic() >= deadline:
            self._arbiter.request(StopSource.MISSION, PATROL_TIME_EXCEEDED)

    # --- cierre ---------------------------------------------------------------
    def _close_patrol(self, outcome: str, tracker: PatrolTracker) -> str:
        summary = tracker.finish(STATE_COMPLETE if outcome == ROUTE_COMPLETED else outcome)
        self._apply_patrol_final_state(summary)
        self._discard_stale_starts()
        complete = summary.estado == STATE_COMPLETE
        if outcome == ROUTE_COMPLETED and not complete:
            outcome = PATROL_INCOMPLETE
        self._enter_stopped("MISSION_COMPLETE" if complete else outcome)
        return ROUTE_COMPLETED if complete else outcome

    def _apply_patrol_final_state(self, summary: PatrolSummary) -> None:
        """Estado final agregado: abierta si alguna bahía con incidencia sigue sin reconocer."""
        if summary.incidents:
            self._apply_final_state(self._patrol_incident_state(summary))
        elif summary.clean:
            self._apply_final_state("BAHIA_LIMPIA")

    def _patrol_incident_state(self, summary: PatrolSummary) -> str:
        incident_bays = {bay.n for bay in summary.bays if bay.decision == DECISION_INCIDENT}
        if self._config.patrol.wait_ack_on_incident and incident_bays <= self._patrol_acked_bays:
            return "INCIDENCIA_REVISADA"
        return "INCIDENCIA_ABIERTA"

    # --- telemetría -----------------------------------------------------------
    def _patrol_snapshot(self) -> dict[str, Any] | None:
        tracker = self._patrol_tracker
        if tracker is None:
            return None
        return {**tracker.summary().to_dict(), "bahia_actual": self._patrol_current,
                "tramo": self._patrol_stage}

    def _patrol_reset(self) -> None:
        self._patrol_tracker = None
        self._patrol_current = None
        self._patrol_deadline = None
        self._patrol_stage = self._patrol_resume_in = None
