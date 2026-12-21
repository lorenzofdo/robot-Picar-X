"""Servidor HTTP de la app de incidencias para el personal de limpieza (solo biblioteca estándar).

Es un proceso APARTE de la misión (puerto 8091 por defecto). Nunca envía órdenes de
motor ni toca el bus de control: lee ``datos/incidencias.jsonl`` y escribe solo el
estado de la app mediante :class:`~robotica.app_store.AppStore`.

Seguridad: cada persona tiene su token personal en la cabecera ``X-App-Token``
(resuelto con :class:`~robotica.app_users.AppUsers`); toda ruta ``/api/*`` sin token
válido responde 401. Sin CORS, con CSP, cuerpo máximo de 1024 B y fotos solo desde
carpetas permitidas (symlinks resueltos, .jpg/.jpeg, <= 3 MB). ``/api/foto`` solo la sirve a los
responsables asignados y a ``OPERADOR`` (403 al resto) y comprueba su SHA-256 (409 si cambió).
Demasiados tokens inválidos desde una IP (por defecto 20 por minuto) dan 429.

AVISO: las fotos de las incidencias también se envían a la API externa de apoyo
(:mod:`robotica.doubt_judge`); en la zona vigilada no debe haber personas. Por defecto la app
escucha solo en 127.0.0.1; para la LAN hay que pedir ``--host 0.0.0.0`` y la red debe ser privada
(wifi WPA2): los tokens viajan en claro (HTTP).
"""

from __future__ import annotations

import hashlib
import json
import logging
import math
import os
import stat
import threading
import time
from collections import deque
from collections.abc import Callable, Sequence
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlsplit

from robotica.app_store import (
    CODE_BAD_NOTE,
    CODE_BAD_USER,
    CODE_FORBIDDEN,
    CODE_IO,
    CODE_NOT_FOUND,
    CODE_OK,
    CODE_STATE,
    AppResult,
    AppStore,
)
from robotica.app_users import OPERATOR, AppUsers
from robotica.incident_app_page import PAGE_HTML
from robotica.zones import ZoneMap
from robotica.web_panel import (
    CSP,
    MAX_BODY_BYTES,
    MAX_DRAIN_BYTES,
    SOCKET_TIMEOUT_S,
    _BoundedThreadingServer,
)

LOGGER = logging.getLogger(__name__)
TOKEN_HEADER = "X-App-Token"
DEFAULT_PORT = 8091
MAX_PHOTO_BYTES = 3 * 1024 * 1024
MAX_STATE_BYTES = 4096  # el estado ampliado (unos 400 B) cabe de sobra
MAP_FILENAME = "robot_mapa.json"  # nombre fijo, junto a robot_estado.json
MAX_MAP_BYTES = 64 * 1024
MAX_MAP_CELLS = 4000
MAX_MAP_DIM_CM = 100_000.0
MAX_ID_CHARS = 80
DEFAULT_LIMIT = 200  # incidencias que devuelve /api/incidencias por defecto (las más recientes)
MAX_LIMIT = 1000
MAX_FAILED_ATTEMPTS = 20  # tokens inválidos por IP y ventana
FAILED_WINDOW_S = 60.0
MAX_TRACKED_IPS = 1024
_PHOTO_SUFFIXES = (".jpg", ".jpeg")
_REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PHOTO_DIRS = (_REPO_ROOT / "capturas", _REPO_ROOT / "datos")
_GET_ROUTES = ("/", "/api/yo", "/api/incidencias", "/api/mapa", "/api/mapa_busqueda", "/api/foto")
_POST_ROUTES = ("/api/aviso", "/api/recogida", "/api/descartar")
_HTTP_BY_CODE = {CODE_OK: 200, CODE_NOT_FOUND: 404, CODE_FORBIDDEN: 403, CODE_STATE: 409,
                 CODE_BAD_NOTE: 400, CODE_BAD_USER: 400, CODE_IO: 500}
_ROBOT_KEYS = ("x_cm", "y_cm", "rumbo_deg")
_PHOTO_ERRORS = {403: "solo los responsables asignados y el operador ven la foto",
                 404: "foto no disponible", 409: "la foto ha cambiado desde que se anotó",
                 413: "foto demasiado grande"}


def _parse_limit(values: list[str] | None) -> int | None:
    """Valor de ``?limite=``: por defecto DEFAULT_LIMIT; entero 1..MAX_LIMIT (más alto se recorta); si no, None."""
    if values is None:
        return DEFAULT_LIMIT
    if len(values) != 1 or not values[0].isascii() or not values[0].isdigit():
        return None
    number = int(values[0])
    return min(number, MAX_LIMIT) if number >= 1 else None


class FailedAttemptLimiter:
    """Límite simple de intentos fallidos por IP en una ventana deslizante (hilo-seguro)."""

    def __init__(self, max_attempts: int = MAX_FAILED_ATTEMPTS, window_s: float = FAILED_WINDOW_S,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._max = max_attempts
        self._window = window_s
        self._clock = clock
        self._lock = threading.Lock()
        self._failures: dict[str, deque[float]] = {}

    def _recent(self, ip: str) -> deque[float]:
        queue = self._failures.get(ip)
        if queue is None:
            return deque()
        horizon = self._clock() - self._window
        while queue and queue[0] <= horizon:
            queue.popleft()
        if not queue:
            self._failures.pop(ip, None)
        return queue

    def blocked(self, ip: str) -> bool:
        with self._lock:
            return len(self._recent(ip)) >= self._max

    def fail(self, ip: str) -> None:
        with self._lock:
            if ip not in self._failures and len(self._failures) >= MAX_TRACKED_IPS:
                for old in [k for k in list(self._failures) if not self._recent(k)]:
                    self._failures.pop(old, None)
                if len(self._failures) >= MAX_TRACKED_IPS:
                    self._failures.pop(next(iter(self._failures)))  # tabla llena: se descarta la más antigua
            queue = self._failures.setdefault(ip, deque())
            queue.append(self._clock())
            while len(queue) > self._max:
                queue.popleft()


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


def _finite(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class _TooBig(Exception):
    """El fichero supera el límite o no es un fichero regular."""


def _read_regular(path: Path, limit: int) -> bytes:
    """Lee un fichero regular de <= limit bytes con un solo open (sin TOCTOU).

    O_NONBLOCK evita colgarse con un FIFO; O_NOFOLLOW rechaza symlinks; fstat descarta
    dispositivos y ficheros grandes. Lanza OSError (p. ej. FileNotFoundError) o _TooBig.
    """
    flags = (os.O_RDONLY | getattr(os, "O_NONBLOCK", 0) | getattr(os, "O_NOFOLLOW", 0)
             | getattr(os, "O_BINARY", 0))
    fd = os.open(path, flags)
    with os.fdopen(fd, "rb") as handle:
        info = os.fstat(handle.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_size > limit:
            raise _TooBig(path.name)
        data = handle.read(limit + 1)
    if len(data) > limit:
        raise _TooBig(path.name)
    return data


def _count(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and 0 <= value <= 10**9


def _extra_state(data: dict[str, Any]) -> dict[str, Any]:
    """Campos opcionales del estado ampliado; los inválidos se omiten."""
    extra: dict[str, Any] = {}
    for key in ("recuperaciones", "guardian_vetos"):
        if _count(data.get(key)):
            extra[key] = data[key]
    fraction = data.get("explorado")
    if _finite(fraction) and 0 <= fraction <= 1:
        extra["explorado"] = float(fraction)
    if isinstance(data.get("ultrasonido_degradado"), bool):
        extra["ultrasonido_degradado"] = data["ultrasonido_degradado"]
    battery = data.get("bateria")
    if _finite(battery) and 0 <= battery <= 1000:
        extra["bateria"] = float(battery)
    if isinstance(data.get("mapa"), str):
        extra["mapa"] = data["mapa"][:64]
    return extra


def read_robot_state(path: Path | None) -> dict[str, Any] | None:
    """Estado publicado por la misión ({x_cm, y_cm, rumbo_deg, estado, hora, ...}) o None."""
    if path is None:
        return None
    try:
        data = json.loads(_read_regular(path, MAX_STATE_BYTES).decode("utf-8"))
    except (OSError, ValueError, _TooBig):
        return None
    if not isinstance(data, dict) or not all(_finite(data.get(k)) for k in _ROBOT_KEYS):
        return None
    clean: dict[str, Any] = {k: float(data[k]) for k in _ROBOT_KEYS}
    for key in ("estado", "hora"):
        value = data.get(key)
        clean[key] = str(value)[:64] if value is not None else None
    clean.update(_extra_state(data))
    return clean


def _coord(value: object) -> bool:
    return _finite(value) and abs(value) <= MAX_MAP_DIM_CM  # type: ignore[operator]


def _point(value: object) -> bool:
    return isinstance(value, list) and len(value) == 2 and all(_coord(v) for v in value)


def _valid_cells(cells: object) -> list[list[float]] | None:
    if not isinstance(cells, list) or len(cells) > MAX_MAP_CELLS:
        return None
    clean: list[list[float]] = []
    for cell in cells:
        if (not isinstance(cell, list) or len(cell) != 3 or not _coord(cell[0]) or not _coord(cell[1])
                or isinstance(cell[2], bool) or cell[2] not in (1, -1)):
            return None
        clean.append([float(cell[0]), float(cell[1]), int(cell[2])])
    return clean


def sanitize_search_map(data: object) -> dict[str, Any] | None:
    """Valida y normaliza el mapa de búsqueda; None si algo no cumple el formato."""
    if not isinstance(data, dict):
        return None
    dims = [data.get(k) for k in ("width_cm", "height_cm", "cell_cm")]
    if not all(_finite(v) and 0 < v <= MAX_MAP_DIM_CM for v in dims):
        return None
    cells = _valid_cells(data.get("cells"))
    target = data.get("target")
    if cells is None or not (target is None or _point(target)) or not _count(data.get("blacklist", 0)):
        return None
    return {"width_cm": float(dims[0]), "height_cm": float(dims[1]), "cell_cm": float(dims[2]),
            "cells": cells, "target": [float(v) for v in target] if target else None,
            "blacklist": data.get("blacklist", 0)}


def read_search_map(path: Path | None) -> tuple[str, dict[str, Any] | None]:
    """('ok', mapa) | ('ausente', None) | ('invalido', None). Solo lee el fichero fijo dado."""
    if path is None:
        return "ausente", None
    try:
        raw = _read_regular(path, MAX_MAP_BYTES)
    except FileNotFoundError:
        return "ausente", None
    except (OSError, _TooBig) as error:
        LOGGER.warning("App incidencias: no se pudo leer %s (%s).", path.name, type(error).__name__)
        return "invalido", None
    try:
        clean = sanitize_search_map(json.loads(raw.decode("utf-8")))
    except (UnicodeDecodeError, ValueError, RecursionError):
        return "invalido", None
    return ("ok", clean) if clean is not None else ("invalido", None)


class IncidentAppServer:
    """Envuelve el servidor acotado; ``start()`` lanza un hilo daemon."""

    def __init__(self, store: AppStore, users: AppUsers, *, host: str = "127.0.0.1",
                 port: int = DEFAULT_PORT, robot_state_path: str | Path | None = None,
                 photo_dirs: Sequence[str | Path] | None = None,
                 zones: ZoneMap | None = None,
                 clock: Callable[[], datetime] = _utc_now,
                 max_failed_attempts: int = MAX_FAILED_ATTEMPTS,
                 failed_window_s: float = FAILED_WINDOW_S) -> None:
        self.store = store
        # El mapa se pasa aparte: AppStore no lo expone; sin él se usa el suyo (solo lectura).
        self.zones: ZoneMap = zones if zones is not None else store._zones
        self.users = users  # AppUsers cachea su archivo por mtime: no se relee en cada petición
        self.limiter = FailedAttemptLimiter(max_failed_attempts, failed_window_s)
        self._clock = clock
        self._robot_state_path = Path(robot_state_path) if robot_state_path else None
        self._search_map_path = (self._robot_state_path.parent / MAP_FILENAME
                                 if self._robot_state_path else None)
        dirs = DEFAULT_PHOTO_DIRS if photo_dirs is None else tuple(Path(d) for d in photo_dirs)
        self._photo_dirs = tuple(d.resolve() for d in dirs)
        self._httpd = _BoundedThreadingServer((host, port), _make_handler(self))
        self._thread: threading.Thread | None = None

    @property
    def address(self) -> tuple[str, int]:
        host, port = self._httpd.server_address[:2]
        return str(host), int(port)

    def start(self) -> None:
        if self._thread is None:
            self._thread = threading.Thread(target=lambda: self._httpd.serve_forever(poll_interval=0.05),
                                            name="incident-app", daemon=True)
            self._thread.start()

    def serve_forever(self) -> None:
        self._httpd.serve_forever(poll_interval=0.2)

    def stop(self) -> None:
        if self._thread is not None:
            self._httpd.shutdown()
            self._thread.join(timeout=5)
            self._thread = None
        self._httpd.server_close()

    def request_shutdown(self) -> None:
        """Pide parar desde otro hilo (p. ej. un manejador de señal)."""
        threading.Thread(target=self._httpd.shutdown, daemon=True).start()

    # --- lógica independiente de HTTP ---
    def now(self) -> datetime:
        return self._clock()

    def incidents_payload(self, user: str, *, only_mine: bool, limit: int = DEFAULT_LIMIT) -> dict[str, Any]:
        """Las ``limit`` incidencias más recientes (la más nueva primero) y si hay más."""
        items, total = self.store.list_page(viewer=user, limit=limit,
                                            only_assigned_to=user if only_mine else None)
        return {"incidencias": list(reversed(items)), "total": total, "limite": limit,
                "hay_mas": total > len(items), "lectura_truncada": self.store.truncated,
                "generado": self.now().astimezone().isoformat(),
                "robot": read_robot_state(self._robot_state_path)}

    def search_map(self) -> tuple[str, dict[str, Any] | None]:
        return read_search_map(self._search_map_path)

    def act(self, action: str, user: str, incident_id: str, note: object) -> tuple[int, dict[str, Any]]:
        """Aplica aviso/recogida/descartar y traduce el AppResult a (HTTP, cuerpo)."""
        now = self.now()
        if action == "aviso":
            result = self.store.acknowledge(incident_id, by=user, now=now)
        elif action == "recogida":
            result = self.store.collect(incident_id, by=user, now=now, note=note)
        else:
            result = self.store.dismiss(incident_id, by=user, now=now, note=note)
        return _result_response(result, self.store.get(incident_id, viewer=user))

    def photo_bytes(self, incident_id: str, user: str | None) -> tuple[int, bytes]:
        """(HTTP, JPEG). El cliente solo elige la incidencia, nunca la ruta.

        403 si ``user`` no es un responsable asignado ni OPERADOR; 409 si la foto cambió desde
        que se anotó (SHA-256). Es la misma foto que se envía a la API externa de apoyo.
        """
        ref = self.store.photo_ref(incident_id)
        if ref is None:
            return 404, b""
        if user is None or not (user == OPERATOR or user in ref.assignees):
            return 403, b""
        try:
            path = Path(ref.path).resolve()
            if path.suffix.lower() not in _PHOTO_SUFFIXES or not self._is_allowed(path):
                return 404, b""
            return _read_limited(path, ref.sha256)
        except (OSError, ValueError):
            LOGGER.warning("App incidencias: no se pudo leer una foto.")
            return 404, b""

    def _is_allowed(self, path: Path) -> bool:
        return any(path.is_relative_to(base) for base in self._photo_dirs)


def _read_limited(path: Path, expected_sha256: str | None = None) -> tuple[int, bytes]:
    # O_NONBLOCK: un FIFO puesto en lugar de la foto no debe colgar el hilo en open().
    flags = (os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_NONBLOCK", 0)
             | getattr(os, "O_BINARY", 0))
    with os.fdopen(os.open(path, flags), "rb") as handle:
        info = os.fstat(handle.fileno())
        if not stat.S_ISREG(info.st_mode):
            return 404, b""
        if info.st_size > MAX_PHOTO_BYTES:
            return 413, b""
        data = handle.read(MAX_PHOTO_BYTES + 1)
    if len(data) > MAX_PHOTO_BYTES:
        return 413, b""
    if expected_sha256 and hashlib.sha256(data).hexdigest() != expected_sha256:
        return 409, b""  # la foto cambió desde que se anotó la incidencia
    return 200, data


def _result_response(result: AppResult, item: dict | None) -> tuple[int, dict[str, Any]]:
    status = _HTTP_BY_CODE.get(result.code, 500)
    body: dict[str, Any] = {"ok": result.ok, "codigo": result.code, "motivo": result.reason,
                            "estado": result.state}
    if result.ok:
        body["incidencia"] = item
    return status, body


def _make_handler(app: IncidentAppServer) -> type[BaseHTTPRequestHandler]:
    class AppHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "RoboticaApp"
        sys_version = ""
        timeout = SOCKET_TIMEOUT_S

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def log_error(self, format: str, *args: Any) -> None:  # noqa: A002
            code = args[0] if args and isinstance(args[0], int) else "?"
            LOGGER.warning("App incidencias: error %s de %s", code, self.client_address[0])

        def _send(self, status: int, body: bytes, content_type: str) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", CSP)
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Referrer-Policy", "no-referrer")
            if self.close_connection:
                self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, status: int, data: Any) -> None:
            raw = json.dumps(data, default=str, ensure_ascii=False).encode("utf-8")
            self._send(status, raw, "application/json; charset=utf-8")

        def _error(self, status: int, code: str, reason: str, *, close: bool = False) -> None:
            if close:
                self.close_connection = True
            self._json(status, {"ok": False, "codigo": code, "motivo": reason})

        def _drain(self) -> None:
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                return
            if length > 0:
                self.rfile.read(min(length, MAX_DRAIN_BYTES))

        rate_limited = False

        def _user(self) -> str | None:
            ip = str(self.client_address[0])
            self.rate_limited = app.limiter.blocked(ip)
            if self.rate_limited:
                return None
            user = app.users.resolve(self.headers.get(TOKEN_HEADER))
            if user is None:
                app.limiter.fail(ip)
            return user

        def _unauthorized(self) -> None:
            self._drain()
            if self.rate_limited:
                self._error(429, "DEMASIADOS_INTENTOS", "Demasiados intentos fallidos; espera un minuto",
                            close=True)
                return
            self._error(401, "NO_AUTORIZADO", "Abre el enlace con tu clave personal (?clave=...)", close=True)

        def _wrong_route(self, allowed: tuple[str, ...], path: str) -> None:
            self._drain()
            known = path in _GET_ROUTES + _POST_ROUTES and path not in allowed
            self._error(405 if known else 404, "METODO" if known else "RUTA", "ruta no disponible", close=True)

        def do_GET(self) -> None:
            parts = urlsplit(self.path)
            if parts.path == "/":
                self._send(200, PAGE_HTML.encode("utf-8"), "text/html; charset=utf-8")
                return
            if parts.path not in _GET_ROUTES:
                if parts.path.startswith("/api/") and self._user() is None:
                    self._unauthorized()
                else:
                    self._wrong_route(_GET_ROUTES, parts.path)
                return
            user = self._user()
            if user is None:
                self._unauthorized()
            else:
                self._get_api(parts.path, parse_qs(parts.query), user)

        def _get_api(self, path: str, query: dict[str, list[str]], user: str) -> None:
            if path == "/api/yo":
                alias = app.zones.alias_of(user) or user
                self._json(200, {"usuario": user, "alias": alias, "es_operador": user == OPERATOR})
            elif path == "/api/mapa":
                self._json(200, app.zones.to_dict())
            elif path == "/api/mapa_busqueda":
                self._get_search_map()
            elif path == "/api/incidencias":
                limit = _parse_limit(query.get("limite"))
                if limit is None:
                    self._error(400, "LIMITE_INVALIDO", f"limite debe ser un entero entre 1 y {MAX_LIMIT}")
                    return
                self._json(200, app.incidents_payload(user, only_mine=query.get("mias") == ["1"], limit=limit))
            else:
                self._get_photo(query, user)

        def _get_search_map(self) -> None:
            status, data = app.search_map()
            if data is not None:
                self._json(200, data)
            elif status == "ausente":
                self._error(404, "MAPA_AUSENTE", "el robot aún no ha publicado un mapa")
            else:
                self._error(422, "MAPA_INVALIDO", "el mapa publicado no es válido")

        def _get_photo(self, query: dict[str, list[str]], user: str) -> None:
            ids = query.get("id", [])
            if len(ids) != 1 or not ids[0] or len(ids[0]) > MAX_ID_CHARS:
                self._error(400, "ID_INVALIDO", "falta el identificador de la incidencia")
                return
            status, data = app.photo_bytes(ids[0], user)
            if status == 200:
                self._send(200, data, "image/jpeg")
            else:
                self._error(status, "FOTO", _PHOTO_ERRORS.get(status, "foto no disponible"))

        def do_POST(self) -> None:
            path = urlsplit(self.path).path
            user = self._user() if path.startswith("/api/") else None
            if path.startswith("/api/") and user is None:
                self._unauthorized()
            elif path not in _POST_ROUTES or user is None:
                self._wrong_route(_POST_ROUTES, path)
            else:
                self._post_action(path.rsplit("/", 1)[1], user)

        def _post_action(self, action: str, user: str) -> None:
            body, status, reason = self._read_json()
            if status:
                self._error(status, "CUERPO", reason)
                return
            incident_id = body.get("id") if isinstance(body, dict) else None
            if not isinstance(incident_id, str) or not incident_id or len(incident_id) > MAX_ID_CHARS:
                self._error(400, "ID_INVALIDO", "falta el identificador de la incidencia")
                return
            http, data = app.act(action, user, incident_id, body.get("nota"))
            self._json(http, data)

        def _read_json(self) -> tuple[Any, int, str]:
            """(cuerpo, estado HTTP de error, motivo); estado 0 = correcto."""
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                length = -1
            if length < 0 or length > MAX_BODY_BYTES:
                self.close_connection = True
                if length > 0:
                    self.rfile.read(min(length, MAX_DRAIN_BYTES))
                return None, (413 if length > 0 else 400), "cuerpo demasiado grande o longitud inválida"
            raw = self.rfile.read(length) if length else b""
            ctype = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
            if ctype != "application/json":
                return None, 400, "el cuerpo debe ser application/json"
            try:
                return json.loads(raw.decode("utf-8")), 0, ""
            except (UnicodeDecodeError, ValueError):
                return None, 400, "JSON inválido"

        def _method_not_allowed(self) -> None:
            self._drain()
            self._error(405, "METODO", "método no permitido", close=True)

        do_PUT = do_DELETE = do_PATCH = do_HEAD = do_OPTIONS = _method_not_allowed

    return AppHandler
