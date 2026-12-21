"""Buzón seguro entre hilos entre el panel web y el bucle de la misión.

El panel solo deposita **intenciones** (``INICIO``, ``PARADA``, reconocimiento de
incidencia) y latidos, y lee
la última instantánea publicada. Nunca envía órdenes de motor. ``PARADA`` se
aplica en el acto sobre el árbitro de paradas, sin esperar al bucle de la
misión; ``INICIO`` queda en cola para que la misión lo valide.

Este módulo no abre red, no toca hardware y no escribe archivos.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass
import math
import re
import threading
import time
from typing import Any

from robotica.stop_arbiter import StopArbiter, StopSource

_ID_PATTERN = re.compile(r"[A-Za-z0-9_-]{1,64}")
MAX_PENDING_STARTS = 4
MAX_PENDING_COMMANDS = 8
# Mandos con valor (misión continua): modo y velocidad; solo cuenta el último pendiente de cada clase.
MODES = ("LINEA", "RAMPA", "RECTO", "SORTEAR")
MIN_PANEL_SPEED = 0.20
MAX_PANEL_SPEED = 1.0
# Órdenes del panel que NO mueven nada: la misión decide si las acepta según su estado.
COMMAND_KINDS = frozenset({"PAUSA", "EXAMINAR", "SORTEAR", "SEGUIR", "VISTAS_FRENTE", "VISTAS_VARIAS", "TERMINAR",
                          "REINICIAR"})


@dataclass(frozen=True)
class StartRequest:
    intent_id: str
    received_monotonic: float


@dataclass(frozen=True)
class Command:
    kind: str
    intent_id: str
    received_monotonic: float
    value: Any = None  # MODO: el modo; VELOCIDAD: la fracción de potencia


@dataclass(frozen=True)
class BusReply:
    accepted: bool
    reason: str


class ControlBus:
    def __init__(self, *, arbiter: StopArbiter, monotonic: Callable[[], float] = time.monotonic) -> None:
        self._arbiter = arbiter
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._snapshot: dict[str, Any] = {"mission_phase": "IDLE", "mission_reason": "NOT_STARTED"}
        self._pending_starts: list[StartRequest] = []
        self._pending_commands: list[Command] = []
        self._last_heartbeat: float | None = None
        self._ack_expected = False  # la misión espera que alguien revise una incidencia
        self._ack_pending = False
        self._ack_at: float | None = None
        self._ramp_expected = False  # el robot está parado ante algo y el modo rampa está activo
        self._ramp_pending = False

    # --- lado del panel -------------------------------------------------
    def submit_start(self, intent_id: str) -> BusReply:
        if not isinstance(intent_id, str) or not _ID_PATTERN.fullmatch(intent_id):
            return BusReply(False, "INVALID_INTENT_ID")
        with self._lock:
            if len(self._pending_starts) >= MAX_PENDING_STARTS:
                return BusReply(False, "TOO_MANY_PENDING_STARTS")
            self._pending_starts.append(StartRequest(intent_id, self._monotonic()))
        return BusReply(True, "START_QUEUED")

    def submit_command(self, kind: str, intent_id: str) -> BusReply:
        """PAUSA, EXAMINAR, SORTEAR, SEGUIR, VISTAS_FRENTE, VISTAS_VARIAS o TERMINAR: solo se encolan; la misión valida si procede."""
        if not isinstance(kind, str) or kind not in COMMAND_KINDS:
            return BusReply(False, "INVALID_COMMAND")
        if not isinstance(intent_id, str) or not _ID_PATTERN.fullmatch(intent_id):
            return BusReply(False, "INVALID_INTENT_ID")
        with self._lock:
            if len(self._pending_commands) >= MAX_PENDING_COMMANDS:
                return BusReply(False, "TOO_MANY_PENDING_COMMANDS")
            self._pending_commands.append(Command(kind, intent_id, self._monotonic()))
        return BusReply(True, "COMMAND_QUEUED")

    def submit_mode(self, mode: str, intent_id: str) -> BusReply:
        """Cambio de modo (LINEA, RAMPA o RECTO); la misión decide si procede."""
        if not isinstance(mode, str) or mode not in MODES:
            return BusReply(False, "INVALID_MODE")
        return self._submit_valued("MODO", mode, intent_id)

    def submit_speed(self, speed: float, intent_id: str) -> BusReply:
        """Velocidad en caliente (0,20-1,00); la misión la aplica a la política activa y a las siguientes."""
        valid = (isinstance(speed, (int, float)) and not isinstance(speed, bool) and math.isfinite(speed)
                 and MIN_PANEL_SPEED <= speed <= MAX_PANEL_SPEED)
        if not valid:
            return BusReply(False, "INVALID_SPEED")
        return self._submit_valued("VELOCIDAD", float(speed), intent_id)

    def _submit_valued(self, kind: str, value: Any, intent_id: str) -> BusReply:
        if not isinstance(intent_id, str) or not _ID_PATTERN.fullmatch(intent_id):
            return BusReply(False, "INVALID_INTENT_ID")
        with self._lock:
            # El último valor manda: un deslizador no debe llenar la cola.
            self._pending_commands = [c for c in self._pending_commands if c.kind != kind]
            self._pending_commands.append(Command(kind, intent_id, self._monotonic(), value))
        return BusReply(True, "COMMAND_QUEUED")

    def submit_stop(self, intent_id: str) -> BusReply:
        """La parada se aplica aunque el identificador sea inválido."""
        valid = isinstance(intent_id, str) and _ID_PATTERN.fullmatch(intent_id) is not None
        self._arbiter.request(StopSource.PANEL, f"PANEL_STOP:{intent_id}" if valid else "PANEL_STOP")
        return BusReply(True, "STOP_LATCHED")

    def post_ack(self, now_monotonic: float) -> BusReply:
        """Reconoce («revisada») la incidencia abierta; solo si la misión la espera.

        ``now_monotonic`` queda anotado como instante del reconocimiento. No mueve nada:
        la misión consume el aviso con ``take_ack`` y sigue parada.
        """
        with self._lock:
            if not self._ack_expected:
                return BusReply(False, "NOTHING_TO_ACK")
            self._ack_pending = True
            self._ack_at = float(now_monotonic)
        return BusReply(True, "ACK_QUEUED")

    def post_ramp(self) -> BusReply:
        """«Es una rampa: subir». Solo se acepta si la misión lo ofrece (parada ante algo)."""
        with self._lock:
            if not self._ramp_expected:
                return BusReply(False, "RAMP_NOT_AVAILABLE")
            self._ramp_pending = True
        return BusReply(True, "RAMP_QUEUED")

    def expect_ramp(self, expected: bool) -> None:
        """La misión declara en cada ciclo si ofrece la subida; al dejar de ofrecerla se descarta."""
        with self._lock:
            self._ramp_expected = bool(expected)
            if not expected:
                self._ramp_pending = False

    def take_ramp(self) -> bool:
        """True una sola vez por cada confirmación aceptada."""
        with self._lock:
            if not (self._ramp_expected and self._ramp_pending):
                return False
            self._ramp_pending = False
            return True

    def heartbeat(self) -> BusReply:
        with self._lock:
            self._last_heartbeat = self._monotonic()
        return BusReply(True, "HEARTBEAT_RECORDED")

    def latest(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._snapshot)

    # --- lado de la misión ----------------------------------------------
    def publish(self, snapshot: Mapping[str, Any]) -> None:
        with self._lock:
            self._snapshot = dict(snapshot)

    def take_start_requests(self) -> tuple[StartRequest, ...]:
        with self._lock:
            pending, self._pending_starts = tuple(self._pending_starts), []
            return pending

    def take_commands(self) -> tuple[Command, ...]:
        """Vacía la cola de órdenes (PAUSA, EXAMINAR, SORTEAR, SEGUIR) en orden de llegada."""
        with self._lock:
            pending, self._pending_commands = tuple(self._pending_commands), []
            return pending

    def expect_ack(self, expected: bool) -> None:
        """La misión declara si espera un reconocimiento; al dejar de esperarlo se descarta lo pendiente."""
        with self._lock:
            self._ack_expected = bool(expected)
            if not expected:
                self._ack_pending = False

    def take_ack(self) -> bool:
        """True una sola vez por cada reconocimiento aceptado; deja de esperar otro."""
        with self._lock:
            if not (self._ack_expected and self._ack_pending):
                return False
            self._ack_expected = False
            self._ack_pending = False
            return True

    def heartbeat_age(self) -> float | None:
        """Segundos desde el último latido del panel, o ``None`` si nunca llegó."""
        with self._lock:
            last = self._last_heartbeat
        return None if last is None else max(0.0, self._monotonic() - last)
