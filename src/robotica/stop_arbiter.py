"""Árbitro de paradas lógicas: cualquier fuente para y la parada queda enclavada.

Reúne en un único punto las peticiones de parada de Ctrl+C, del panel web, de la
pérdida de enlace, del supervisor externo o de un error interno. La primera
petición enclava la parada; las siguientes se registran sin liberarla. Solo un
rearme explícito, con el nombre de quien confirma, la libera. Nada se rearma
solo: ni volver a recibir latido ni reconectar.

Es una parada **lógica** dentro del proceso de control. La parada que no depende
de este proceso es el supervisor externo (``deploy/supervisor``) y la física es
el interruptor de la HAT.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
import threading
import time


class StopSource(str, Enum):
    OPERATOR_SIGNAL = "OPERATOR_SIGNAL"  # Ctrl+C, SIGTERM o SIGHUP en el proceso
    PANEL = "PANEL"  # botón PARADA del panel web
    LINK_LOST = "LINK_LOST"  # el panel dejó de enviar latido
    SUPERVISOR = "SUPERVISOR"  # el supervisor externo enclavó la parada
    INTERNAL_ERROR = "INTERNAL_ERROR"  # excepción o estado imposible en el control
    MISSION = "MISSION"  # la propia misión decide detenerse (fin, sensor, tiempo)
    KEYBOARD = "KEYBOARD"  # tecla ESPACIO, P o S en la terminal
    HAT_BUTTON = "HAT_BUTTON"  # botón USR de la HAT (GPIO25), leído por la misión


@dataclass(frozen=True)
class StopEvent:
    source: StopSource
    reason: str
    at_monotonic: float


class StopArbiter:
    """Parada enclavada y segura entre hilos; ``arbiter()`` devuelve si hay parada.

    Es compatible con el parámetro ``stop_requested`` de ``execute_terminal_drive``
    y de otros bucles: basta con pasar la instancia.
    """

    def __init__(self, *, monotonic: Callable[[], float] = time.monotonic) -> None:
        self._monotonic = monotonic
        self._lock = threading.RLock()  # reentrante: un manejador de señal puede pedir parada con el cerrojo tomado
        self._latched: StopEvent | None = None
        self._history: list[StopEvent] = []

    def request(self, source: StopSource, reason: str) -> StopEvent:
        """Registra una petición; la primera enclava la parada. Nunca lanza por el motivo."""
        if not isinstance(source, StopSource):
            source = StopSource.INTERNAL_ERROR
        text = reason.strip() if isinstance(reason, str) and reason.strip() else "UNSPECIFIED"
        with self._lock:
            event = StopEvent(source, text, self._safe_now())
            self._history.append(event)
            if self._latched is None:
                self._latched = event
            return event

    def __call__(self) -> bool:
        with self._lock:
            return self._latched is not None

    @property
    def latched(self) -> StopEvent | None:
        with self._lock:
            return self._latched

    def history(self) -> tuple[StopEvent, ...]:
        with self._lock:
            return tuple(self._history)

    def rearm(self, *, confirmed_by: str) -> bool:
        """Libera la parada solo con confirmación nominal. No arranca nada."""
        if not isinstance(confirmed_by, str) or not confirmed_by.strip():
            return False
        with self._lock:
            self._latched = None
            return True

    def release_if_only(self, source: StopSource, since: int, *, confirmed_by: str) -> bool:
        """Libera la parada SOLO si la enclavada y todas las peticiones desde ``since`` son de
        ``source``; comprobación y liberación bajo el mismo cerrojo (una PARADA que llegue a la
        vez nunca se borra). No arranca nada."""
        if not isinstance(confirmed_by, str) or not confirmed_by.strip():
            return False
        with self._lock:
            if self._latched is None or self._latched.source is not source:
                return False
            if any(event.source is not source for event in self._history[max(0, since):]):
                return False
            self._latched = None
            return True

    def release_if_unchanged(self, events_seen: int, *, confirmed_by: str) -> bool:
        """Rearma SOLO si no hubo ninguna petición nueva desde que se vieron ``events_seen``; comprobación y
        liberación bajo el mismo cerrojo (una PARADA que llegue justo antes de soltar nunca se borra)."""
        if not isinstance(confirmed_by, str) or not confirmed_by.strip():
            return False
        with self._lock:
            if len(self._history) != events_seen:
                return False
            self._latched = None
            return True

    def _safe_now(self) -> float:
        try:
            return float(self._monotonic())
        except Exception:
            return float("nan")
