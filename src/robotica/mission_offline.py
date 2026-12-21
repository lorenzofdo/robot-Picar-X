"""Estado de Internet para el panel (sección SIN CONEXIÓN) y eventos del enlace con el móvil.

El estado se deriva de dos fuentes, ninguna toca motores:

* los resultados de la API externa (TIMEOUT / NETWORK_ERROR => SIN_INTERNET; AVAILABLE => OK);
* una sonda TCP opcional (``probe``) que corre en un hilo daemon cada ``PROBE_INTERVAL_S`` con su
  propio timeout (1 s en la CLI). Solo se arranca si hay API configurada. Se necesitan
  ``PROBE_FAILS_TO_LOSE`` fallos seguidos de la sonda para dar Internet por perdido (un fallo
  suelto del Wi-Fi no cambia nada); un acierto lo recupera al instante.

Sin API configurada el estado es ``SIN_API`` y nunca cambia. ``last_photo_before_loss`` es la última
foto capturada con Internet no perdido antes del paso a SIN_INTERNET.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from datetime import datetime, timezone
import threading
from typing import Any

PROBE_INTERVAL_S = 5.0
PROBE_FAILS_TO_LOSE = 2
MAX_OFFLINE_EVENTS = 30
NETWORK_REASONS = frozenset({"TIMEOUT", "NETWORK_ERROR"})

INTERNET_OK = "OK"
INTERNET_LOST = "SIN_INTERNET"
INTERNET_UNKNOWN = "DESCONOCIDO"
INTERNET_NO_API = "SIN_API"

# Evento de la misión (historial) -> eventos del panel [(kind, detail)].
_LINK_EVENTS: tuple[tuple[str, tuple[tuple[str, str], ...]], ...] = (
    ("LINK_LOST_PAUSED", (("ENLACE_PERDIDO", ""), ("ENLACE_PAUSA", "ENLACE"))),
    ("LINK_RESUMED:", (("ENLACE_REANUDADO", "ENLACE"),)),
    ("PAUSED:", (("ENLACE_PAUSA", "MANUAL"),)),
    ("PAUSE_RESUMED:", (("ENLACE_REANUDADO", "MANUAL"),)),
    ("PAUSE_LINK_LOST", (("ENLACE_PERDIDO", "EN_PAUSA"),)),
    ("STOPPED:LINK_LOST", (("ENLACE_PERDIDO", "PARADA"),)),
)


def link_events_for(event: object) -> tuple[tuple[str, str], ...]:
    """Eventos de enlace (kind, detalle) que corresponden a un evento del historial de la misión."""
    if not isinstance(event, str):
        return ()
    for prefix, kinds in _LINK_EVENTS:
        if event.startswith(prefix):
            return kinds
    return ()


class OfflineTracker:
    """Estado de Internet, eventos y última foto previa a la pérdida. Seguro entre hilos."""

    def __init__(self, *, api_configured: bool | Callable[[], bool], probe: Callable[[], bool] | None = None,
                 wall_clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
                 on_change: Callable[[str], None] | None = None,
                 probe_interval_s: float = PROBE_INTERVAL_S) -> None:
        self._lock = threading.Lock()
        # Puede ser una función: los ganchos de la API se pueden poner después de construir la misión.
        self._api_fn: Callable[[], bool] = api_configured if callable(api_configured) else (lambda: bool(api_configured))
        self._probe = probe
        self._wall_clock = wall_clock
        self._on_change = on_change
        self._interval = probe_interval_s
        self._state = INTERNET_UNKNOWN
        self._since: str | None = None
        self._events: deque[dict[str, str]] = deque(maxlen=MAX_OFFLINE_EVENTS)
        self._last_photo_ok: dict[str, str] | None = None  # última foto con Internet no perdido
        self._before_loss: dict[str, str] | None = None
        self._probe_fails = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def _api_configured(self) -> bool:
        return bool(self._api_fn())

    # --- consulta ------------------------------------------------------------
    @property
    def state(self) -> str:
        with self._lock:
            return self._state if self._api_configured else INTERNET_NO_API

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {"internet": self._state if self._api_configured else INTERNET_NO_API, "since": self._since,
                    "last_photo_before_loss": dict(self._before_loss) if self._before_loss else None,
                    "events": [dict(event) for event in reversed(self._events)]}

    # --- eventos -------------------------------------------------------------
    def add_event(self, kind: str, detail: str = "") -> None:
        with self._lock:
            self._add(kind, detail)

    def _add(self, kind: str, detail: str) -> None:
        self._events.append({"at": self._wall_clock().isoformat(), "kind": kind, "detail": str(detail)[:120]})

    # --- fuentes de estado ---------------------------------------------------
    def note_photo(self, name: str | None) -> None:
        """Foto capturada ahora: si Internet no está perdido, es la candidata «antes de perder»."""
        if not name:
            return
        with self._lock:
            if self._state != INTERNET_LOST:
                self._last_photo_ok = {"photo": str(name), "at": self._wall_clock().isoformat()}

    def note_api_attempt(self, attempt: int) -> None:
        if self._api_configured:
            self.add_event("API_INTENTO", f"intento {attempt}")

    def note_api_result(self, available: bool, reason: str | None, attempt: int) -> None:
        """Resultado de un intento de la API: AVAILABLE => OK; TIMEOUT/NETWORK_ERROR => SIN_INTERNET."""
        if not self._api_configured:
            return
        if available:
            self.add_event("API_OK", f"intento {attempt}")
            self._set(INTERNET_OK)
            return
        self.add_event("API_FALLO", f"{reason or 'SIN_MOTIVO'} (intento {attempt})")
        if reason in NETWORK_REASONS:
            self._set(INTERNET_LOST)

    def note_probe(self, reachable: bool) -> None:
        if not self._api_configured:
            return
        if reachable:
            self._probe_fails = 0
            self._set(INTERNET_OK)
            return
        self._probe_fails += 1
        if self._probe_fails >= PROBE_FAILS_TO_LOSE:
            self._set(INTERNET_LOST)

    def _set(self, new_state: str) -> None:
        change: str | None = None
        with self._lock:
            old = self._state
            if new_state == old:
                return
            self._state = new_state
            if new_state == INTERNET_LOST:
                self._since = self._wall_clock().isoformat()
                self._before_loss = dict(self._last_photo_ok) if self._last_photo_ok else None
                self._add("INTERNET_PERDIDO", "")
                change = "INTERNET_LOST"
            else:
                self._since = None if new_state == INTERNET_OK else self._since
                if old == INTERNET_LOST:
                    self._add("INTERNET_RECUPERADO", "")
                    change = "INTERNET_RECOVERED"
        if change is not None and self._on_change is not None:
            try:
                self._on_change(change)
            except Exception:  # noqa: BLE001 - la voz u otro observador nunca rompen el estado
                pass

    # --- sonda en hilo -------------------------------------------------------
    def poll_probe_once(self) -> None:
        """Una pasada de la sonda (el hilo la repite; los tests la llaman directamente)."""
        probe = self._probe
        if probe is None or not self._api_configured:
            return
        try:
            reachable = bool(probe())
        except Exception:  # noqa: BLE001 - una sonda rota cuenta como sin alcance
            reachable = False
        self.note_probe(reachable)

    def start(self) -> None:
        if self._probe is None or not self._api_configured or (self._thread is not None and self._thread.is_alive()):
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="sonda-internet", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            self.poll_probe_once()
            self._stop.wait(self._interval)

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.5)  # el hilo es daemon: si una sonda lenta sigue, no retiene el cierre


def make_tcp_probe(host: str, port: int = 443, timeout_s: float = 1.0) -> Callable[[], bool]:
    """Sonda TCP al host del proveedor de la API: conecta y cierra (no envía nada)."""
    import socket

    resolved: list[str] = []  # IP resuelta una vez (en el hilo de la sonda) y reutilizada

    def resolve() -> str | None:
        """getaddrinfo no tiene timeout: se lanza en un hilo auxiliar y se espera como mucho timeout_s."""
        box: list[str] = []

        def work() -> None:
            try:
                info = socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)
                if info:
                    box.append(str(info[0][4][0]))
            except OSError:
                pass

        worker = threading.Thread(target=work, name="sonda-dns", daemon=True)
        worker.start()
        worker.join(timeout=timeout_s)
        return box[0] if box else None

    def probe() -> bool:
        if not resolved:
            address = resolve()
            if address is None:
                return False  # sin resolución cuenta como fallo
            resolved.append(address)
        try:
            with socket.create_connection((resolved[0], port), timeout=timeout_s):
                return True
        except OSError:
            resolved.clear()  # por si la IP cambió: se vuelve a resolver en la próxima pasada
            return False

    return probe
