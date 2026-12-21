"""Controlador de rondas exclusivamente lógico para las simulaciones de H2.

No importa SDK del fabricante, GPIO ni HAT. Sus resultados son registros de
estado para pruebas: no accionan motores, no prueban una parada física y no
autorizan una ronda real.
"""

from __future__ import annotations

from collections.abc import Callable
from datetime import datetime, timedelta

from robotica.contracts import (
    CommandOperation,
    CommandResult,
    ControllerPhase,
    ControllerStatus,
    RoundRequest,
)


class SimulatedRoundController:
    """Máquina de estados determinista para probar el puerto ``RoundController``.

    ``clock`` se inyecta para que el vencimiento se pueda probar sin esperas.
    La inhibición también es exclusivamente lógica y no representa ningún
    relé, corte de alimentación ni confirmación de inmovilidad.
    """

    def __init__(self, *, clock: Callable[[], datetime]) -> None:
        self._clock = clock
        self._phase = ControllerPhase.IDLE
        self._active_request: RoundRequest | None = None
        self._started_at: datetime | None = None
        self._inhibited = False
        self._history: list[CommandResult] = []
        # Identificadores ya aceptados: una autorización caducada o cancelada
        # no se reutiliza; una ronda nueva necesita un identificador nuevo.
        self._used_request_ids: set[str] = set()
        self._now()  # Falla pronto si el reloj no devuelve una hora con zona.

    @property
    def history(self) -> tuple[CommandResult, ...]:
        """Instantánea inmutable de los resultados lógicos registrados."""
        return tuple(self._history)

    def set_inhibited(self, inhibited: bool) -> None:
        """Activa o retira una inhibición puramente lógica.

        Activarla descarta cualquier solicitud activa para que el estado no pueda
        aparentar una ronda autorizada. Un STOP ya solicitado no se puede retirar.
        """
        if not isinstance(inhibited, bool):
            raise ValueError("inhibited debe ser booleano")
        if self._phase is ControllerPhase.STOPPED:
            return
        self._inhibited = inhibited
        if inhibited:
            self._active_request = None
            self._started_at = None
            self._phase = ControllerPhase.INHIBITED
        elif self._phase is ControllerPhase.INHIBITED:
            self._phase = ControllerPhase.IDLE

    def request_round(self, request: RoundRequest) -> CommandResult:
        """Acepta una solicitud si el estado lógico permite registrarla."""
        if not isinstance(request, RoundRequest):
            raise ValueError("request debe ser RoundRequest")
        now = self._now()
        self._expire_if_needed(now)

        if self._phase is ControllerPhase.STOPPED:
            return self._record(CommandOperation.REQUEST_ROUND, request.request_id, False, "STOPPED", now)
        if self._inhibited:
            return self._record(CommandOperation.REQUEST_ROUND, request.request_id, False, "INHIBITED", now)
        if self._phase is ControllerPhase.ACTIVE:
            return self._record(CommandOperation.REQUEST_ROUND, request.request_id, False, "ROUND_ACTIVE", now)
        if request.request_id in self._used_request_ids:
            return self._record(CommandOperation.REQUEST_ROUND, request.request_id, False, "REQUEST_ID_USED", now)

        self._used_request_ids.add(request.request_id)
        self._active_request = request
        self._started_at = now
        self._phase = ControllerPhase.ACTIVE
        return self._record(CommandOperation.REQUEST_ROUND, request.request_id, True, "ACCEPTED", now)

    def cancel_round(self, *, request_id: str, reason: str) -> CommandResult:
        """Cancela solo la solicitud activa con el identificador indicado."""
        now = self._now()
        self._expire_if_needed(now)
        if not isinstance(request_id, str) or not request_id.strip():
            raise ValueError("request_id debe ser texto no vacío")
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("reason debe ser texto no vacío")

        if self._phase is ControllerPhase.ACTIVE and self._active_request is not None:
            if self._active_request.request_id == request_id:
                self._active_request = None
                self._started_at = None
                self._phase = ControllerPhase.IDLE
                return self._record(CommandOperation.CANCEL_ROUND, request_id, True, reason, now)
        return self._record(CommandOperation.CANCEL_ROUND, request_id, False, "NO_ACTIVE_MATCH", now)

    def get_status(self) -> ControllerStatus:
        """Devuelve una fase lógica; no afirma nada sobre el robot físico."""
        now = self._now()
        self._expire_if_needed(now)
        active_id = self._active_request.request_id if self._phase is ControllerPhase.ACTIVE else None
        return ControllerStatus(
            active_request_id=active_id,
            logical_stop_requested=self._phase is ControllerPhase.STOPPED,
            phase=self._phase,
            observed_at=now,
        )

    def stop(self, *, reason: str | None = None) -> CommandResult:
        """Enclava STOP lógico antes de validar o registrar datos que puedan fallar."""
        self._active_request = None
        self._started_at = None
        self._inhibited = False
        self._phase = ControllerPhase.STOPPED
        if reason is None:
            reason = "STOP_REQUESTED"
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("reason debe ser texto no vacío")
        now = self._now()
        return self._record(CommandOperation.STOP, None, True, reason, now)

    def _expire_if_needed(self, now: datetime) -> None:
        if self._phase is not ControllerPhase.ACTIVE or self._active_request is None:
            return
        assert self._started_at is not None
        elapsed = now - self._started_at
        if elapsed < timedelta(0) or elapsed >= self._active_request.ttl:
            self._active_request = None
            self._started_at = None
            self._phase = ControllerPhase.EXPIRED

    def _now(self) -> datetime:
        now = self._clock()
        if not isinstance(now, datetime) or now.tzinfo is None or now.utcoffset() is None:
            raise ValueError("clock debe devolver datetime con zona horaria")
        return now

    def _record(
        self,
        operation: CommandOperation,
        correlation_id: str | None,
        accepted: bool,
        reason: str,
        recorded_at: datetime,
    ) -> CommandResult:
        result = CommandResult(operation, correlation_id, accepted, reason, recorded_at)
        self._history.append(result)
        return result
