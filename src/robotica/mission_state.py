"""Estado lógico puro para la misión supervisada de H3.

Este módulo no abre red, no lee sensores y no crea ningún objeto de la
HAT. Modela únicamente las intenciones de ``INICIO``/``PARADA`` que una
interfaz local podría entregar a un proceso futuro. ``SAFE_STOPPED`` es un
estado lógico: no demuestra que el robot esté inmóvil, ni sustituye el corte
físico o la autorización humana pendientes.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from datetime import datetime, timedelta
from enum import Enum


class MissionIntentOperation(str, Enum):
    """Intenciones permitidas por el contrato de supervisión."""

    START = "INICIO"
    STOP = "PARADA"


class MissionPhase(str, Enum):
    """Estados lógicos, sin equivalencia con estados de actuadores."""

    IDLE = "IDLE"
    ACTIVE = "ACTIVE"
    SAFE_STOPPED = "SAFE_STOPPED"


def _require_text(name: str, value: object) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} debe ser texto no vacío")
    return value.strip()


def _require_aware_time(name: str, value: object) -> datetime:
    if not isinstance(value, datetime) or value.tzinfo is None or value.utcoffset() is None:
        raise ValueError(f"{name} debe incluir zona horaria")
    return value


@dataclass(frozen=True)
class MissionIntent:
    """Mensaje supervisado y caducable; no contiene ninguna orden de motor."""

    intent_id: str
    operation: MissionIntentOperation
    issued_at: datetime
    ttl: timedelta

    def __post_init__(self) -> None:
        _require_text("intent_id", self.intent_id)
        if not isinstance(self.operation, MissionIntentOperation):
            raise ValueError("operation debe ser MissionIntentOperation")
        _require_aware_time("issued_at", self.issued_at)
        if not isinstance(self.ttl, timedelta) or self.ttl <= timedelta(0):
            raise ValueError("ttl debe ser un timedelta positivo")

    def is_fresh(self, *, now: datetime) -> bool:
        """Solo acepta una ventana temporal presente y estrictamente anterior al TTL."""

        _require_aware_time("now", now)
        age = now - self.issued_at
        return timedelta(0) <= age < self.ttl


@dataclass(frozen=True)
class MissionStatus:
    """Instantánea apta para futura telemetría, sin afirmar hechos físicos."""

    phase: MissionPhase
    active_start_id: str | None
    local_link_connected: bool
    reason: str
    observed_at: datetime

    def __post_init__(self) -> None:
        if not isinstance(self.phase, MissionPhase):
            raise ValueError("phase debe ser MissionPhase")
        if self.phase is MissionPhase.ACTIVE:
            _require_text("active_start_id", self.active_start_id)
        elif self.active_start_id is not None:
            raise ValueError("solo ACTIVE lleva active_start_id")
        if not isinstance(self.local_link_connected, bool):
            raise ValueError("local_link_connected debe ser booleano")
        _require_text("reason", self.reason)
        _require_aware_time("observed_at", self.observed_at)


@dataclass(frozen=True)
class MissionIntentResult:
    """Resultado lógico trazable de procesar una intención."""

    intent_id: str | None
    operation: MissionIntentOperation | None
    accepted: bool
    reason: str
    recorded_at: datetime

    def __post_init__(self) -> None:
        if self.intent_id is not None:
            _require_text("intent_id", self.intent_id)
        if self.operation is not None and not isinstance(self.operation, MissionIntentOperation):
            raise ValueError("operation debe ser MissionIntentOperation o None")
        if not isinstance(self.accepted, bool):
            raise ValueError("accepted debe ser booleano")
        _require_text("reason", self.reason)
        _require_aware_time("recorded_at", self.recorded_at)


class SupervisedMissionState:
    """Gestiona intenciones lógicas sin reanudar una misión por sí solo.

    Una pérdida de enlace y una ``PARADA`` entran en ``SAFE_STOPPED``. La
    reconexión conserva ese estado. Un mecanismo de rearme, la validación de
    usuario y la parada física pertenecen a decisiones y componentes futuros.
    """

    def __init__(self, *, clock: Callable[[], datetime]) -> None:
        if not callable(clock):
            raise ValueError("clock debe ser invocable")
        self._clock = clock
        self._now()  # Rechaza relojes ingenuos antes de modificar estado.
        self._phase = MissionPhase.IDLE
        self._active_start_id: str | None = None
        self._local_link_connected = True
        self._reason = "IDLE"
        self._used_start_ids: set[str] = set()
        self._stop_ids: set[str] = set()

    def _now(self) -> datetime:
        return _require_aware_time("clock()", self._clock())

    def status(self) -> MissionStatus:
        return MissionStatus(
            phase=self._phase,
            active_start_id=self._active_start_id,
            local_link_connected=self._local_link_connected,
            reason=self._reason,
            observed_at=self._now(),
        )

    def _result(
        self,
        *,
        intent: MissionIntent | None,
        accepted: bool,
        reason: str,
        now: datetime,
    ) -> MissionIntentResult:
        return MissionIntentResult(
            intent_id=intent.intent_id if intent is not None else None,
            operation=intent.operation if intent is not None else None,
            accepted=accepted,
            reason=reason,
            recorded_at=now,
        )

    def _enter_safe_stopped(self, reason: str) -> None:
        self._phase = MissionPhase.SAFE_STOPPED
        self._active_start_id = None
        self._reason = reason

    def submit(self, intent: MissionIntent) -> MissionIntentResult:
        """Aplica una intención; ``PARADA`` prioriza el estado seguro lógico."""

        if not isinstance(intent, MissionIntent):
            raise ValueError("intent debe ser MissionIntent")
        now = self._now()

        if intent.operation is MissionIntentOperation.STOP:
            already_stopped = intent.intent_id in self._stop_ids
            self._stop_ids.add(intent.intent_id)
            self._enter_safe_stopped("STOP_REQUESTED")
            return self._result(
                intent=intent,
                accepted=True,
                reason="STOP_ALREADY_REQUESTED" if already_stopped else "STOP_REQUESTED",
                now=now,
            )

        # Cada id de inicio visto queda consumido, incluso si llega caducado o
        # en un estado inseguro; así no puede reintentarse tras un cambio de
        # enlace o de estado.
        if intent.intent_id in self._used_start_ids:
            return self._result(intent=intent, accepted=False, reason="INTENT_ID_USED", now=now)
        self._used_start_ids.add(intent.intent_id)

        if not intent.is_fresh(now=now):
            return self._result(intent=intent, accepted=False, reason="INTENT_EXPIRED", now=now)
        if not self._local_link_connected:
            self._enter_safe_stopped("LINK_UNAVAILABLE")
            return self._result(intent=intent, accepted=False, reason="LINK_UNAVAILABLE", now=now)
        if self._phase is not MissionPhase.IDLE:
            return self._result(intent=intent, accepted=False, reason="INVALID_STATE", now=now)

        self._phase = MissionPhase.ACTIVE
        self._active_start_id = intent.intent_id
        self._reason = "START_ACCEPTED"
        return self._result(intent=intent, accepted=True, reason="START_ACCEPTED", now=now)

    def set_link_connected(self, connected: bool) -> MissionIntentResult:
        """Registra enlace local; desconexión nunca reanuda ni controla motores."""

        if not isinstance(connected, bool):
            raise ValueError("connected debe ser booleano")
        now = self._now()
        self._local_link_connected = connected
        if not connected:
            self._enter_safe_stopped("LINK_LOST")
            return self._result(intent=None, accepted=True, reason="LINK_LOST", now=now)

        # Reconectar solo actualiza la observación del enlace. El rearme es
        # deliberadamente externo a este contrato para no reanudar por accidente.
        if self._phase is MissionPhase.SAFE_STOPPED:
            self._reason = "LINK_RESTORED_NO_AUTO_RESUME"
            reason = "LINK_RESTORED_NO_AUTO_RESUME"
        else:
            reason = "LINK_RESTORED"
        return self._result(intent=None, accepted=True, reason=reason, now=now)
