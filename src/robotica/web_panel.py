"""Servidor HTTP local del panel web de H3 (solo biblioteca estándar).

El panel nunca envía órdenes de motor: solo deposita **intenciones** (``INICIO``,
``PARADA``) y latidos en el :class:`~robotica.control_bus.ControlBus` y lee la
última instantánea publicada por la misión.

Seguridad mínima: token compartido en la cabecera ``X-Panel-Token`` para todas
las rutas ``/api/*``. Excepción deliberada: ``POST /api/parada`` aplica la
parada aunque el token o el cuerpo sean inválidos, porque parar nunca debe
bloquearse. La parada es **lógica**; la que no depende de este proceso es el
supervisor externo y la física es el interruptor de la HAT.
"""

from __future__ import annotations

from collections.abc import Callable
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import hmac
import json
import logging
import math
import os
import re
import secrets
import socket
import stat
import sys
from pathlib import Path
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlsplit

from robotica.control_bus import BusReply, ControlBus
from robotica.rearm_request import valid_name as _valid_rearm_name
from robotica.web_map_page import MAP_HTML
from robotica.web_panel_page import PAGE_HTML

# Silencio de la pestaña con el mando tras el que otra puede tomarlo (> límite de enlace 0,5 s).
CONTROLLER_RELEASE_S = 2.0
LOGGER = logging.getLogger(__name__)
MAX_BODY_BYTES = 1024
MAX_DRAIN_BYTES = 65536
TOKEN_HEADER = "X-Panel-Token"
_POST_ROUTES = ("/api/inicio", "/api/parada", "/api/latido", "/api/revisada", "/api/rampa", "/api/mapa/estado",
                "/api/panel-intervalos", "/api/pausa", "/api/examinar", "/api/sortear", "/api/seguir",
                "/api/vistas_frente", "/api/vistas_varias", "/api/rearmar", "/api/terminar",
                "/api/reiniciar", "/api/modo", "/api/velocidad")
_GET_ROUTES = ("/", "/api/estado", "/api/foto", "/api/incidencias", "/mapa", "/api/mapa",
               "/api/mapa/incidencias", "/api/mapa/foto", "/api/mapa/exportar.csv",
               "/api/mapa/exportar.geojson", "/api/misiones")
MAX_PHOTO_BYTES = 3 * 1024 * 1024
MAX_REPORT_BYTES = 8 * 1024 * 1024
MAX_SUMMARY_BYTES = 64 * 1024
MAX_INCIDENTS = 10
MAX_MISSIONS = 20
MAX_BAYS_PER_MISSION = 20
MAX_FIELD_CHARS = 64
# Intervalos medidos por el navegador (H3-05): un lote cada ~5 s, con tope de lotes por sesión.
MAX_INTERVAL_RECORDS = 5000
INTERVAL_KEYS = frozenset({"n", "media_ms", "p50_ms", "p95_ms", "max_ms", "perdidas", "nominal_ms"})
MAX_INTERVAL_COUNT = 1000
MAX_INTERVAL_MS = 60_000.0
MAX_NOMINAL_MS = 10_000
_PHOTO_SUFFIXES = (".jpg", ".jpeg")
_NAMED_PHOTO_SUFFIXES = {".jpg": "image/jpeg", ".jpeg": "image/jpeg", ".png": "image/png"}
_PHOTO_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,80}$")
# Orden de panel -> clase de mando del bus. PAUSA la puede dar cualquier pestaña con token (como PARADA).
_COMMAND_ROUTES = {"/api/pausa": ("PAUSA", False), "/api/examinar": ("EXAMINAR", True),
                   "/api/sortear": ("SORTEAR", True), "/api/seguir": ("SEGUIR", True),
                   # Modo de fotos del examen (una o varias vistas): solo el mando; no mueve nada al pulsar.
                   "/api/vistas_frente": ("VISTAS_FRENTE", True), "/api/vistas_varias": ("VISTAS_VARIAS", True),
                   # Cierre ordenado tras el final de la misión: solo el mando; la misión decide si lo acepta
                   # (MISSION_NOT_FINISHED si aún no ha terminado). No mueve nada.
                   "/api/terminar": ("TERMINAR", True),
                   # Misión continua: vuelve a esperar INICIO como misión nueva (la misión para antes si se mueve).
                   "/api/reiniciar": ("REINICIAR", True)}
# Mandos con valor (modo, velocidad): ruta -> (método del bus, clave del cuerpo, motivo si el tipo no vale).
_VALUE_ROUTES = {"/api/modo": ("submit_mode", "modo", "INVALID_MODE"),
                 "/api/velocidad": ("submit_speed", "velocidad", "INVALID_SPEED")}
# Nombre de rearme: un único criterio (rearm_request.valid_name, el mismo del supervisor).
valid_rearm_name = _valid_rearm_name
_MISSION_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


SOCKET_TIMEOUT_S = 5
MAX_CONNECTIONS = 32
CSP = ("default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
       "connect-src 'self'; img-src 'self' blob:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
REPORT_CSP = ("default-src 'none'; script-src 'none'; style-src 'unsafe-inline'; "
              "img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")


# El móvil corta conexiones al cambiar de app o activar el modo avión.
_CLIENT_DISCONNECT_ERRORS = (ConnectionError, TimeoutError, socket.timeout)


class _BoundedThreadingServer(ThreadingHTTPServer):
    """Limita las conexiones simultáneas: muchas conexiones lentas no agotan hilos ni fds."""

    daemon_threads = True

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        self._slots = threading.BoundedSemaphore(MAX_CONNECTIONS)
        super().__init__(*args, **kwargs)

    def process_request(self, request: Any, client_address: Any) -> None:
        if not self._slots.acquire(blocking=False):
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except Exception:
            self._slots.release()
            raise

    def process_request_thread(self, request: Any, client_address: Any) -> None:
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._slots.release()

    def handle_error(self, request: Any, client_address: Any) -> None:
        """Sin trazas por desconexiones del móvil; una línea de aviso para el resto.

        El ``handle_error`` de socketserver imprime la traza completa en stderr. Aquí
        no se registra la línea de petición (podría llevar ?clave=<token>).
        """
        error = sys.exc_info()[1]
        host = client_address[0] if client_address else "?"
        if isinstance(error, _CLIENT_DISCONNECT_ERRORS):
            LOGGER.debug("Panel web: el cliente %s cerró la conexión (%s)", host, type(error).__name__)
            return
        name = type(error).__name__ if error is not None else "?"
        LOGGER.warning("Panel web: error %s al atender a %s", name, host)


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


class WebPanelServer:
    """Envuelve ``ThreadingHTTPServer``; ``start()`` lanza un hilo daemon."""

    def __init__(
        self,
        bus: ControlBus,
        *,
        host: str,
        port: int,
        token: str,
        on_heartbeat: Callable[[], None] | None = None,
        clock: Callable[[], datetime] = _utc_now,
        latest_photo: Callable[[], Path | None] | None = None,
        recent_incidents: Callable[[], list[dict]] | None = None,
        waste_map: Any = None,
        missions_dir: Path | Callable[[], Path | None] | None = None,
        intervals_path: Path | Callable[[], Path | None] | None = None,
        monotonic: Callable[[], float] = time.monotonic,
        on_rearm: Callable[[str], BusReply] | None = None,
        photo_lookup: Callable[[str], Path | None] | None = None,
    ) -> None:
        if not isinstance(token, str) or not token.strip():
            raise ValueError("El token del panel no puede estar vacío.")
        self._bus = bus
        self._token = token.encode("utf-8")
        self._on_heartbeat = on_heartbeat
        self._client_lock = threading.Lock()
        self._controller: str | None = None
        self._controller_seen = 0.0
        self._monotonic = monotonic
        # None: aún no se sabe; False: el último latido no llegó a panel.hb (el supervisor
        # disparará PANEL_SIN_LATIDO con la misión armada).
        self._beat_ok: bool | None = None
        self._clock = clock
        # Aleatorio por arranque: la página detecta así una misión/servidor nuevo.
        self._instance_id = secrets.token_hex(8)
        self._latest_photo = latest_photo
        self._on_rearm = on_rearm
        self._photo_lookup = photo_lookup
        self._recent_incidents = recent_incidents
        self.waste_map = waste_map  # web_map.WasteMapSource o None (mapa sin datos)
        self._missions_dir = missions_dir
        self._intervals_path = intervals_path  # JSONL de sesión con los lotes del navegador
        self._intervals_lock = threading.Lock()
        self._intervals_count = 0
        self._httpd = _BoundedThreadingServer((host, port), _make_handler(self))
        self._thread: threading.Thread | None = None

    @property
    def address(self) -> tuple[str, int]:
        host, port = self._httpd.server_address[:2]
        return str(host), int(port)

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._serve, name="web-panel", daemon=True)
        self._thread.start()

    def _serve(self) -> None:
        self._httpd.serve_forever(poll_interval=0.05)

    def stop(self) -> None:
        if self._thread is not None:
            self._httpd.shutdown()
            self._thread.join(timeout=5)
            self._thread = None
        self._httpd.server_close()

    # --- lógica independiente de HTTP ---------------------------------
    def token_ok(self, supplied: str | None) -> bool:
        if not supplied:
            return False
        return hmac.compare_digest(supplied.encode("utf-8", "replace"), self._token)

    @property
    def instance_id(self) -> str:
        return self._instance_id

    def state_payload(self) -> dict[str, Any]:
        payload = dict(self._bus.latest())
        payload["server_time"] = self._clock().astimezone().isoformat()
        payload["instance_id"] = self._instance_id
        if self._beat_ok is not None:
            payload["latido_supervisor_ok"] = self._beat_ok
        return payload

    def photo_bytes(self, name: str | None = None) -> tuple[int, bytes, str]:
        """(estado HTTP, imagen, tipo MIME). Sin nombre: la última foto. Con nombre ya validado:
        ``photo_lookup`` decide el archivo; el cliente nunca aporta una ruta."""
        if name is None:
            getter = self._latest_photo
        else:
            lookup = self._photo_lookup
            getter = (lambda: lookup(name)) if lookup is not None else None
        if getter is None:
            return 404, b"", ""
        try:
            path = getter()
            if path is None:
                return 404, b"", ""
            suffix = path.suffix.lower()
            allowed = _NAMED_PHOTO_SUFFIXES if name is not None else {s: "image/jpeg" for s in _PHOTO_SUFFIXES}
            if suffix not in allowed:
                return 404, b"", ""
            mime = allowed[suffix]
            fd = os.open(path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_BINARY", 0))
            with os.fdopen(fd, "rb") as handle:
                info = os.fstat(handle.fileno())
                if not stat.S_ISREG(info.st_mode):
                    return 404, b"", ""
                if info.st_size > MAX_PHOTO_BYTES:
                    return 413, b"", ""
                data = handle.read(MAX_PHOTO_BYTES + 1)
        except Exception:
            LOGGER.warning("Panel web: no se pudo leer la foto pedida.")
            return 404, b"", ""
        if len(data) > MAX_PHOTO_BYTES:
            return 413, b"", ""
        return 200, data, mime

    def incidents_payload(self) -> dict[str, Any]:
        """Últimas incidencias con campos en lista blanca (sin rutas ni hashes)."""
        if self._recent_incidents is None:
            return {"incidencias": []}
        try:
            items = list(self._recent_incidents())[-MAX_INCIDENTS:]
            clean = [_public_incident(item) for item in reversed(items)]
        except Exception:
            LOGGER.warning("Panel web: fallo al leer las incidencias.")
            return {"incidencias": [], "error": "INCIDENCIAS_NO_DISPONIBLES"}
        return {"incidencias": clean}

    def _resolved_missions_dir(self) -> Path | None:
        raw = self._missions_dir() if callable(self._missions_dir) else self._missions_dir
        if raw is None:
            return None
        try:
            folder = Path(raw)
            if folder.is_symlink() or not folder.is_dir():
                return None
            return folder.resolve()
        except OSError:
            return None

    def missions_payload(self) -> dict[str, Any]:
        """Últimas misiones en ``missions_dir`` con campos en lista blanca (solo lectura)."""
        root = self._resolved_missions_dir()
        if root is None:
            return {"missions": []}
        items: list[dict[str, Any]] = []
        try:
            with os.scandir(root) as entries:
                for entry in entries:
                    if not _MISSION_ID_RE.fullmatch(entry.name):
                        continue
                    if entry.is_symlink() or not entry.is_dir(follow_symlinks=False):
                        continue
                    summary = _load_mission_summary(Path(entry.path), entry.name, root)
                    if summary is not None:
                        items.append(summary)
        except OSError:
            LOGGER.warning("Panel web: fallo al explorar el directorio de misiones.")
            return {"missions": []}
        items.sort(key=_mission_sort_key, reverse=True)
        return {"missions": items[:MAX_MISSIONS]}

    def mission_report_bytes(self, mission_id: str) -> tuple[int, bytes]:
        """(estado HTTP, HTML UTF-8) del informe de una misión validada."""
        if not _valid_mission_id(mission_id):
            return 400, b""
        root = self._resolved_missions_dir()
        if root is None:
            return 404, b""
        try:
            mission_folder = root / mission_id
            if mission_folder.is_symlink() or not mission_folder.is_dir():
                return 404, b""
            resolved_folder = mission_folder.resolve()
            if not resolved_folder.is_relative_to(root):
                return 404, b""
            report_path = resolved_folder / "informe.html"
            if report_path.is_symlink():
                return 404, b""
            resolved_report = report_path.resolve()
            if not resolved_report.is_relative_to(root):
                return 404, b""
            return _read_regular_file(report_path, MAX_REPORT_BYTES)
        except OSError:
            LOGGER.warning("Panel web: no se pudo leer el informe de la misión.")
            return 404, b""

    def _other_controller(self, client: str) -> bool:
        """True si otra pestaña tiene el mando y sigue latiendo. Llamar con ``_client_lock``.

        El mando caduca si su pestaña calla ``CONTROLLER_RELEASE_S``: para entonces la misión ya
        se ha pausado por enlace perdido, y otra pestaña (el mismo móvil tras recargar o cerrar,
        u otro móvil) puede latir y pulsar REANUDAR. Sin caducidad el robot quedaría sin mando.
        """
        now = self._monotonic()
        if client == self._controller:
            self._controller_seen = now
            return False
        if self._controller is not None and now - self._controller_seen > CONTROLLER_RELEASE_S:
            LOGGER.info("Panel web: la pestaña con el mando dejó de latir; mando libre.")
            self._controller = None
        return self._controller is not None

    def handle_heartbeat(self, client: str = "") -> BusReply:
        with self._client_lock:
            if self._other_controller(client):
                return BusReply(False, "OTHER_CONTROLLER")
            return self._record_heartbeat()

    def _record_heartbeat(self) -> BusReply:
        reply = self._bus.heartbeat()
        if self._on_heartbeat is not None:
            try:
                result = self._on_heartbeat()
            except Exception:
                LOGGER.exception("Fallo en on_heartbeat del panel; el servidor sigue activo.")
                result = False
            if isinstance(result, bool):  # HeartbeatWriter.beat devuelve True/False
                self._set_beat_ok(result)
        return reply

    def _set_beat_ok(self, ok: bool) -> None:
        previous, self._beat_ok = self._beat_ok, ok
        if previous is ok:
            return
        if not ok:
            LOGGER.warning("Panel web: no se pudo escribir panel.hb; el supervisor no ve el latido del panel.")
        elif previous is False:
            LOGGER.info("Panel web: panel.hb vuelve a escribirse.")

    def handle_start(self, body: Any, client: str = "") -> BusReply:
        # Un INICIO autenticado demuestra que el mismo panel sigue alcanzando al
        # robot. Registrar ese latido antes de encolar la intención evita que el
        # bucle de misión consuma INICIO entre el clic y el primer latido periódico
        # del navegador. Si la pestaña deja de latir después, el límite normal de
        # enlace sigue aplicando la parada.
        intent_id = body.get("id") if isinstance(body, dict) else None
        # Un espectador puede parar, pero no mantener vivo el mando de otra pestaña.
        # El mando caduca si su pestaña deja de latir (ver _other_controller). No sustituye al token.
        with self._client_lock:
            if self._other_controller(client):
                return BusReply(False, "OTHER_CONTROLLER")
            self._record_heartbeat()
            reply = self._bus.submit_start(intent_id)
            if reply.accepted:
                self._controller, self._controller_seen = client, self._monotonic()
            return reply

    def handle_command(self, kind: str, body: Any, client: str, *, needs_control: bool) -> tuple[int, BusReply]:
        """PAUSA/EXAMINAR/SORTEAR/SEGUIR/TERMINAR: solo deposita una intención; nunca mueve el robot."""
        submit = getattr(self._bus, "submit_command", None)
        if not callable(submit):
            return 503, BusReply(False, "COMMANDS_UNAVAILABLE")
        intent_id = body.get("id") if isinstance(body, dict) else None
        if needs_control:
            with self._client_lock:
                if self._other_controller(client):
                    return 400, BusReply(False, "OTHER_CONTROLLER")
                reply = submit(kind, intent_id)
        else:
            reply = submit(kind, intent_id)
        return (200 if reply.accepted else 400), reply

    def handle_value_command(self, path: str, body: Any, client: str) -> tuple[int, BusReply]:
        """MODO/VELOCIDAD: valida el tipo y delega el rango en el bus; sin método del bus, 503 UNAVAILABLE."""
        method, key, invalid = _VALUE_ROUTES[path]
        submit = getattr(self._bus, method, None)
        if not callable(submit):
            return 503, BusReply(False, "UNAVAILABLE")
        if not isinstance(body, dict):
            return 400, BusReply(False, invalid)
        value = body.get(key)
        numeric = isinstance(value, (int, float)) and not isinstance(value, bool)
        if not (isinstance(value, str) if key == "modo" else numeric):
            return 400, BusReply(False, invalid)
        intent_id = body.get("intent_id", body.get("id"))
        with self._client_lock:
            if self._other_controller(client):
                return 400, BusReply(False, "OTHER_CONTROLLER")
            reply = submit(value, intent_id)
        return (200 if reply.accepted else 400), reply

    def handle_rearm(self, body: Any) -> tuple[int, BusReply]:
        """Pide el rearme al supervisor con un nombre; el supervisor (root) decide."""
        if self._on_rearm is None:
            return 503, BusReply(False, "REARM_UNAVAILABLE")
        name = body.get("nombre") if isinstance(body, dict) else None
        if not isinstance(name, str) or name != name.strip() or not valid_rearm_name(name):
            return 400, BusReply(False, "INVALID_NAME")
        if body.get("confirmo") is not True:
            return 400, BusReply(False, "CONFIRMATION_REQUIRED")
        try:
            reply = self._on_rearm(name)
        except Exception:
            LOGGER.warning("Panel web: fallo al pedir el rearme.")
            return 500, BusReply(False, "REARM_FAILED")
        return (200 if reply.accepted else 409), reply

    def handle_intervals(self, body: Any) -> tuple[int, BusReply]:
        """Guarda un lote de intervalos medidos en el navegador; solo informa, nunca mueve el robot."""
        batch = _valid_interval_batch(body)
        if batch is None:
            return 400, BusReply(False, "INTERVALOS_INVALIDOS")
        raw = self._intervals_path() if callable(self._intervals_path) else self._intervals_path
        if raw is None:
            return 503, BusReply(False, "INTERVALOS_NO_DISPONIBLES")
        entry = {"recibido_en": self._clock().astimezone().isoformat(), "instance_id": self._instance_id, **batch}
        with self._intervals_lock:
            if self._intervals_count >= MAX_INTERVAL_RECORDS:
                return 429, BusReply(False, "LIMITE_REGISTROS")
            try:
                _append_jsonl(Path(raw), entry)
            except OSError:
                LOGGER.warning("Panel web: no se pudo escribir el registro de intervalos.")
                return 500, BusReply(False, "ERROR_ESCRITURA")
            self._intervals_count += 1
        return 200, BusReply(True, "OK")

    def handle_ack(self) -> tuple[int, BusReply]:
        """Confirma la revisión de la bahía; nunca mueve el robot. 503 si el bus no lo soporta."""
        post_ack = getattr(self._bus, "post_ack", None)
        if not callable(post_ack):
            return 503, BusReply(False, "ACK_NOT_SUPPORTED")
        reply = post_ack(time.monotonic())
        return (200 if reply.accepted else 409), reply

    def handle_ramp(self) -> tuple[int, BusReply]:
        """Confirma que lo que hay delante es la rampa (modo rampa). 503 si el bus no lo soporta."""
        post_ramp = getattr(self._bus, "post_ramp", None)
        if not callable(post_ramp):
            return 503, BusReply(False, "RAMP_NOT_SUPPORTED")
        reply = post_ramp()
        return (200 if reply.accepted else 409), reply

    def handle_stop(self, body: Any, *, token_valid: bool) -> BusReply:
        intent_id = body.get("id") if isinstance(body, dict) else None
        reply = self._bus.submit_stop(intent_id)
        if not token_valid:
            return BusReply(reply.accepted, "STOP_LATCHED_INVALID_TOKEN")
        return reply


def _bounded_number(value: Any, maximum: float) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) and 0.0 <= number <= maximum else None


def _valid_interval_batch(body: Any) -> dict[str, Any] | None:
    """Lote exacto {n, media_ms, p50_ms, p95_ms, max_ms, perdidas, nominal_ms} con números acotados."""
    if not isinstance(body, dict) or set(body) != INTERVAL_KEYS:
        return None
    counts = (body["n"], body["perdidas"])
    if any(isinstance(v, bool) or not isinstance(v, int) or not 0 <= v <= MAX_INTERVAL_COUNT for v in counts):
        return None
    nominal = body["nominal_ms"]
    if isinstance(nominal, bool) or not isinstance(nominal, int) or not 1 <= nominal <= MAX_NOMINAL_MS:
        return None
    times = {key: _bounded_number(body[key], MAX_INTERVAL_MS) for key in ("media_ms", "p50_ms", "p95_ms", "max_ms")}
    if any(v is None for v in times.values()) or not times["p50_ms"] <= times["p95_ms"] <= times["max_ms"]:
        return None
    return {"n": body["n"], "perdidas": body["perdidas"], "nominal_ms": nominal,
            **{key: round(value, 1) for key, value in times.items()}}


def _append_jsonl(path: Path, entry: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
    with os.fdopen(fd, "a", encoding="utf-8", newline="\n") as handle:
        handle.write(json.dumps(entry, ensure_ascii=False, sort_keys=True) + "\n")


def _text(value: Any) -> str | None:
    if value is None:
        return None
    return str(value)[:MAX_FIELD_CHARS]


def _int_or_zero(value: Any) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        return 0
    return max(0, value)


def _valid_mission_id(mission_id: Any) -> bool:
    return (isinstance(mission_id, str)
            and "\x00" not in mission_id
            and "%" not in mission_id
            and "/" not in mission_id
            and "\\" not in mission_id
            and ".." not in mission_id
            and bool(_MISSION_ID_RE.fullmatch(mission_id)))


def _read_regular_file(path: Path, max_bytes: int) -> tuple[int, bytes]:
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_BINARY", 0)
    try:
        fd = os.open(path, flags)
    except OSError:
        return 404, b""
    with os.fdopen(fd, "rb") as handle:
        info = os.fstat(handle.fileno())
        if not stat.S_ISREG(info.st_mode):
            return 404, b""
        if info.st_size > max_bytes:
            return 413, b""
        data = handle.read(max_bytes + 1)
    if len(data) > max_bytes:
        return 413, b""
    return 200, data


def _has_valid_report(mission_folder: Path, root: Path) -> bool:
    try:
        report_path = mission_folder / "informe.html"
        if report_path.is_symlink():
            return False
        resolved = report_path.resolve()
        if not resolved.is_relative_to(root):
            return False
        info = report_path.stat(follow_symlinks=False)
        return stat.S_ISREG(info.st_mode) and info.st_size <= MAX_REPORT_BYTES
    except OSError:
        return False


def _public_bay(item: Any) -> dict[str, Any] | None:
    if not isinstance(item, dict):
        return None
    return {
        "station_id": _text(item.get("station_id")),
        "round": _int_or_zero(item.get("round")),
        "final_state": _text(item.get("final_state")),
        "local_decision": _text(item.get("local_decision")),
    }


def _load_mission_summary(folder: Path, folder_name: str, root: Path) -> dict[str, Any] | None:
    try:
        resolved_folder = folder.resolve()
        if not resolved_folder.is_relative_to(root):
            return None
        summary_path = resolved_folder / "resumen.json"
        if summary_path.is_symlink() or not summary_path.resolve().is_relative_to(root):
            return None
        status, raw_bytes = _read_regular_file(summary_path, MAX_SUMMARY_BYTES)
        if status != 200:
            return None
        parsed = json.loads(raw_bytes.decode("utf-8"))
    except (OSError, UnicodeDecodeError, ValueError):
        return None
    if not isinstance(parsed, dict):
        return None
    raw_id = parsed.get("mission_id")
    mission_id = raw_id if _valid_mission_id(raw_id) and raw_id == folder_name else folder_name
    raw_bays = parsed.get("bays")
    bays: list[dict[str, Any]] = []
    if isinstance(raw_bays, list):
        for entry in raw_bays[:MAX_BAYS_PER_MISSION]:
            clean_bay = _public_bay(entry)
            if clean_bay is not None:
                bays.append(clean_bay)
    report_ok = _has_valid_report(resolved_folder, root)
    return {
        "mission_id": mission_id,
        "started_at": _text(parsed.get("started_at")),
        "ended_at": _text(parsed.get("ended_at")),
        "outcome": _text(parsed.get("outcome")),
        "simulated": bool(parsed.get("simulated", False)),
        "rounds_completed": _int_or_zero(parsed.get("rounds_completed")),
        "rounds_total": _int_or_zero(parsed.get("rounds_total")),
        "bays": bays,
        "photos_total": _int_or_zero(parsed.get("photos_total")),
        "incidents_total": _int_or_zero(parsed.get("incidents_total")),
        "api_calls_total": _int_or_zero(parsed.get("api_calls_total")),
        "api_calls_ok": _int_or_zero(parsed.get("api_calls_ok")),
        "api_calls_failed": _int_or_zero(parsed.get("api_calls_failed")),
        "has_report_html": bool(parsed.get("has_report_html", True)) and report_ok,
    }


def _mission_sort_key(item: dict[str, Any]) -> tuple[str, str, str]:
    return (
        str(item.get("mission_id") or ""),
        str(item.get("ended_at") or ""),
        str(item.get("started_at") or ""),
    )


def _public_incident(item: dict) -> dict[str, Any]:
    confidence = item.get("confidence")
    return {
        "id": _text(item.get("incident_id")),
        "hora": _text(item.get("created_at")),
        "estacion": _text(item.get("station_id")),
        "categoria": _text(item.get("category")),
        "confianza": float(confidence) if isinstance(confidence, (int, float)) else None,
        "estado": _text(item.get("status")),
    }


def build_panel(
    bus: ControlBus,
    *,
    host: str,
    port: int,
    token: str,
    on_heartbeat: Callable[[], None] | None = None,
    latest_photo: Callable[[], Path | None] | None = None,
    recent_incidents: Callable[[], list[dict]] | None = None,
    waste_map: Any = None,
    missions_dir: Path | Callable[[], Path | None] | None = None,
    intervals_path: Path | Callable[[], Path | None] | None = None,
    on_rearm: Callable[[str], BusReply] | None = None,
    photo_lookup: Callable[[str], Path | None] | None = None,
) -> WebPanelServer:
    return WebPanelServer(bus, host=host, port=port, token=token, on_heartbeat=on_heartbeat,
                          latest_photo=latest_photo, recent_incidents=recent_incidents,
                          waste_map=waste_map, missions_dir=missions_dir, intervals_path=intervals_path,
                          on_rearm=on_rearm, photo_lookup=photo_lookup)


def _make_handler(panel: WebPanelServer) -> type[BaseHTTPRequestHandler]:
    class PanelHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "RoboticaPanel"
        sys_version = ""
        timeout = SOCKET_TIMEOUT_S  # un cliente lento no retiene un hilo indefinidamente

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return  # no inundar stderr con cada petición

        def log_error(self, format: str, *args: Any) -> None:  # noqa: A002
            # No se registra la línea de petición: podría contener ?clave=<token>.
            code = args[0] if args and isinstance(args[0], int) else "?"
            LOGGER.warning("Panel web: error %s en una petición de %s", code, self.client_address[0])

        # --- respuestas ---
        def _send(self, status: int, body: bytes, content_type: str, *, csp: str = CSP) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", csp)
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Referrer-Policy", "no-referrer")
            if self.close_connection:
                self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, status: int, data: Any) -> None:
            raw = json.dumps(data, default=str, ensure_ascii=False).encode("utf-8")
            self._send(status, raw, "application/json; charset=utf-8")

        def _reply(self, status: int, accepted: bool, reason: str) -> None:
            self._json(status, {"accepted": accepted, "reason": reason})

        def _token_valid(self) -> bool:
            return panel.token_ok(self.headers.get(TOKEN_HEADER))

        def _drain_body(self) -> None:
            """Descarta (con tope) el cuerpo no usado para que el cierre no parezca un reinicio."""
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                return
            if length > 0:
                self.rfile.read(min(length, MAX_DRAIN_BYTES))

        def _consume_small_body(self) -> bool:
            """Lee un cuerpo pequeño no usado; si es inválido o grande, responde y cierra."""
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                length = -1
            if length < 0 or length > MAX_BODY_BYTES:
                self.close_connection = True
                if length > 0:
                    self.rfile.read(min(length, MAX_DRAIN_BYTES))
                self._reply(413 if length > MAX_BODY_BYTES else 400, False,
                            "CUERPO_DEMASIADO_GRANDE" if length > MAX_BODY_BYTES else "LONGITUD_INVALIDA")
                return False
            if length:
                self.rfile.read(length)
            return True

        def _wrong_route(self, allowed: tuple[str, ...], path: str) -> None:
            self.close_connection = True
            self._drain_body()
            if path in _GET_ROUTES + _POST_ROUTES and path not in allowed:
                self._reply(405, False, "METODO_NO_PERMITIDO")
            else:
                self._reply(404, False, "RUTA_DESCONOCIDA")

        # --- métodos ---
        def do_GET(self) -> None:
            raw_target = self.path.split("?", 1)[0].split("#", 1)[0]
            path = urlsplit(self.path).path
            if path == "/":
                self._send(200, PAGE_HTML.encode("utf-8"), "text/html; charset=utf-8")
            elif path == "/api/estado":
                if self._token_valid():
                    self._json(200, panel.state_payload())
                else:
                    self._reply(403, False, "TOKEN_INVALIDO")
            elif path == "/api/incidencias":
                if self._token_valid():
                    self._json(200, panel.incidents_payload())
                else:
                    self._reply(403, False, "TOKEN_INVALIDO")
            elif path == "/api/misiones":
                if self._token_valid():
                    self._json(200, panel.missions_payload())
                else:
                    self._reply(403, False, "TOKEN_INVALIDO")
            elif path.startswith("/api/misiones/") or raw_target.startswith("/api/misiones/"):
                self._get_mission_report(raw_target, path)
            elif path == "/api/foto":
                self._get_photo()
            elif path == "/mapa":
                self._send(200, MAP_HTML.encode("utf-8"), "text/html; charset=utf-8")
            elif path.startswith("/api/mapa") and path in _GET_ROUTES:
                self._get_map(path)
            else:
                self._wrong_route(_GET_ROUTES, path)

        def _get_map(self, path: str) -> None:
            if not self._token_valid():
                self._reply(403, False, "TOKEN_INVALIDO")
                return
            source = panel.waste_map
            if source is None:
                self._reply(503, False, "MAPA_NO_DISPONIBLE")
                return
            if path == "/api/mapa":
                self._json(200, source.track_payload())
            elif path == "/api/mapa/incidencias":
                self._json(200, source.incidents_payload())
            elif path == "/api/mapa/foto":
                ids = parse_qs(urlsplit(self.path).query).get("id", [None])
                status, data = source.photo_bytes(ids[0])
                if status == 200:
                    self._send(200, data, "image/jpeg")
                else:
                    self._reply(status, False, "FOTO_NO_DISPONIBLE")
            elif path == "/api/mapa/exportar.csv":
                self._send(200, source.csv_bytes(), "text/csv; charset=utf-8")
            else:
                self._send(200, source.geojson_bytes(), "application/geo+json; charset=utf-8")

        def _get_mission_report(self, raw_target: str, path: str) -> None:
            if not self._token_valid():
                self._reply(403, False, "TOKEN_INVALIDO")
                return
            if "%" in raw_target or "\x00" in raw_target or ".." in raw_target or "\\" in raw_target:
                self._reply(400, False, "ID_MISION_INVALIDO")
                return
            prefix = "/api/misiones/"
            suffix = "/informe"
            if not path.startswith(prefix) or not path.endswith(suffix):
                self._reply(404, False, "RUTA_DESCONOCIDA")
                return
            mission_id = path[len(prefix):-len(suffix)]
            if not _valid_mission_id(mission_id):
                self._reply(400, False, "ID_MISION_INVALIDO")
                return
            status, data = panel.mission_report_bytes(mission_id)
            if status == 200:
                self._send(200, data, "text/html; charset=utf-8", csp=REPORT_CSP)
            elif status == 413:
                self._reply(413, False, "INFORME_DEMASIADO_GRANDE")
            elif status == 400:
                self._reply(400, False, "ID_MISION_INVALIDO")
            else:
                self._reply(404, False, "INFORME_NO_DISPONIBLE")

        def _get_photo(self) -> None:
            if not self._token_valid():
                self._reply(403, False, "TOKEN_INVALIDO")
                return
            query = parse_qs(urlsplit(self.path).query, keep_blank_values=True)
            name = None
            if "nombre" in query:
                values = query["nombre"]
                name = values[0] if len(values) == 1 else ""
                if not _PHOTO_NAME_RE.fullmatch(name) or ".." in name or \
                        Path(name).suffix.lower() not in _NAMED_PHOTO_SUFFIXES:
                    self._reply(400, False, "NOMBRE_FOTO_INVALIDO")
                    return
            status, data, mime = panel.photo_bytes(name)
            if status == 200:
                self._send(200, data, mime)
            else:
                self._reply(status, False, "FOTO_NO_DISPONIBLE" if status == 404 else "FOTO_DEMASIADO_GRANDE")

        def do_POST(self) -> None:
            path = urlsplit(self.path).path
            if path not in _POST_ROUTES:
                self._wrong_route(_POST_ROUTES, path)
                return
            valid = self._token_valid()
            if path == "/api/parada":
                self._post_stop(valid)
            elif not valid:
                self.close_connection = True
                self._drain_body()
                self._reply(403, False, "TOKEN_INVALIDO")
            elif path == "/api/latido":
                # El cuerpo no se usa, pero hay que leerlo: si se queda en la
                # conexión persistente, se tomaría como el inicio de la siguiente petición.
                if not self._consume_small_body():
                    return
                reply = panel.handle_heartbeat(self._panel_client())
                self._reply(200, reply.accepted, reply.reason)
            elif path in _COMMAND_ROUTES:
                kind, needs_control = _COMMAND_ROUTES[path]
                body, status, reason = self._read_json()
                if status:
                    self._reply(status, False, reason)
                else:
                    code, reply = panel.handle_command(kind, body, self._panel_client(), needs_control=needs_control)
                    self._reply(code, reply.accepted, reply.reason)
            elif path in _VALUE_ROUTES:
                body, status, reason = self._read_json()
                if status:
                    self._reply(status, False, reason)
                else:
                    code, reply = panel.handle_value_command(path, body, self._panel_client())
                    self._reply(code, reply.accepted, reply.reason)
            elif path == "/api/rearmar":
                body, status, reason = self._read_json()
                if status:
                    self._reply(status, False, reason)
                else:
                    code, reply = panel.handle_rearm(body)
                    self._reply(code, reply.accepted, reply.reason)
            elif path == "/api/revisada":
                if not self._consume_small_body():
                    return
                status, reply = panel.handle_ack()
                self._reply(status, reply.accepted, reply.reason)
            elif path == "/api/rampa":
                if not self._consume_small_body():
                    return
                status, reply = panel.handle_ramp()
                self._reply(status, reply.accepted, reply.reason)
            elif path == "/api/panel-intervalos":
                body, status, reason = self._read_json()
                if status:
                    self._reply(status, False, reason)
                else:
                    code, reply = panel.handle_intervals(body)
                    self._reply(code, reply.accepted, reply.reason)
            elif path == "/api/mapa/estado":
                body, status, reason = self._read_json()
                if status:
                    self._reply(status, False, reason)
                elif panel.waste_map is None:
                    self._reply(503, False, "MAPA_NO_DISPONIBLE")
                else:
                    code, data = panel.waste_map.close_incident(body)
                    self._json(code, data)
            else:
                self._post_start()

        def _method_not_allowed(self) -> None:
            self.close_connection = True
            self._drain_body()
            self._reply(405, False, "METODO_NO_PERMITIDO")

        do_PUT = do_DELETE = do_PATCH = do_HEAD = do_OPTIONS = _method_not_allowed

        # --- cuerpo ---
        def _read_json(self) -> tuple[Any, int, str]:
            """Devuelve (cuerpo, estado_http_error, motivo); estado 0 = correcto."""
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self.close_connection = True
                return None, 400, "LONGITUD_INVALIDA"
            if length < 0:
                self.close_connection = True
                return None, 400, "LONGITUD_INVALIDA"
            if length > MAX_BODY_BYTES:
                self.close_connection = True
                # Vaciar (con tope) lo enviado evita que el cierre se vea como un reinicio de conexión.
                self.rfile.read(min(length, MAX_DRAIN_BYTES))
                return None, 413, "CUERPO_DEMASIADO_GRANDE"
            ctype = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
            raw = self.rfile.read(length) if length else b""
            if ctype != "application/json":
                return None, 400, "CONTENT_TYPE_NO_JSON"
            try:
                return json.loads(raw.decode("utf-8")), 0, ""
            except (UnicodeDecodeError, ValueError):
                return None, 400, "JSON_INVALIDO"

        def _panel_client(self) -> str:
            # Compatibilidad con clientes sin JS que no envían identificador de pestaña.
            tag = self.headers.get("X-Panel-Client", "")
            return "tab:" + tag if re.fullmatch(r"[a-zA-Z0-9_-]{1,64}", tag) else "ip:" + self.client_address[0]

        def _post_start(self) -> None:
            body, status, reason = self._read_json()
            if status:
                self._reply(status, False, reason)
                return
            reply = panel.handle_start(body, self._panel_client())
            self._reply(200 if reply.accepted else 400, reply.accepted, reply.reason)

        def _post_stop(self, token_valid: bool) -> None:
            """Enclava la parada ANTES de leer nada: un cuerpo lento o ausente no la retrasa."""
            reply = panel.handle_stop(None, token_valid=token_valid)
            self.close_connection = True
            try:
                self._drain_body()
            except Exception:
                pass
            self._reply(200, reply.accepted, reply.reason)

    return PanelHandler
