"""Servidor HTTP del modo MANDO (solo biblioteca estándar), con la seguridad de web_panel.py.

Ninguna ruta mueve motores: todo pasa por el ``TeleopController``. Token compartido en la
cabecera ``X-Panel-Token`` para todo ``/api/*`` salvo ``POST /api/parada``, que aplica la parada
siempre (token o cuerpo inválidos incluidos). Respuestas de las órdenes: ``{"aceptada", "motivo"}``.

Seguridad de red: el token viaja en claro por HTTP, así que el mando solo debe usarse en una wifi
privada con WPA2 (nunca en una red abierta o compartida). Cada IP tiene un máximo de conexiones
simultáneas y el total deja margen, para que ninguna IP agote los hilos y ``/api/parada`` siempre
pueda entrar. Al cerrarse, las conexiones keep-alive aún vivas no pueden conducir (``CERRADO``).
"""

from __future__ import annotations

import hmac
import json
import logging
import math
import re
import secrets
import threading
from collections import Counter
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import urlsplit

from robotica.web_panel import (CSP, MAX_BODY_BYTES, MAX_CONNECTIONS, MAX_DRAIN_BYTES, SOCKET_TIMEOUT_S,
                                TOKEN_HEADER, _BoundedThreadingServer)

LOGGER = logging.getLogger(__name__)
_GET_ROUTES = ("/", "/api/estado", "/api/fotograma", "/api/inspeccion/foto")
_POST_ROUTES = ("/api/mando", "/api/camara", "/api/parada", "/api/rearmar", "/api/inspeccionar")
_CLIENT_RE = re.compile(r"[A-Za-z0-9_-]{1,32}")
MAX_ANGLE_DEG = 360.0
STOP_REASON_DEFAULT = "PARADA_REMOTA"
STOP_REASON_NO_TOKEN = "PARADA_REMOTA_SIN_TOKEN"
REARM_CONFIRMED_BY = "MANDO_WEB"
MIN_TOKEN_LENGTH = 16
MAX_CONNECTIONS_PER_IP = 8
TOTAL_CONNECTION_MARGIN = 16  # por encima de lo que usa el panel de la misión
MAX_SEQ = 2 ** 53


class _BadValue(ValueError):
    """Entrada no válida: se responde 400 VALOR_INVALIDO."""


class _Closing(Exception):
    """El servidor se está cerrando: no se aceptan órdenes de conducción ni de cámara."""


def _number(body: dict[str, Any], key: str, low: float, high: float) -> float:
    value = body.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise _BadValue(key)
    try:
        number = float(value)
    except OverflowError:  # un entero enorme no cabe en float: entrada inválida, no un fallo interno
        raise _BadValue(key) from None
    if not math.isfinite(number) or not low <= number <= high:
        raise _BadValue(key)
    return number


def _optional_seq(body: dict[str, Any]) -> int | None:
    if "seq" not in body:
        return None
    seq = body["seq"]
    if isinstance(seq, bool) or not isinstance(seq, int) or not 0 <= seq <= MAX_SEQ:
        raise _BadValue("seq")
    return seq


class _ReservedServer(_BoundedThreadingServer):
    """Límite por IP y total con margen: una IP no puede agotar los hilos que necesita /api/parada."""

    per_ip_limit = MAX_CONNECTIONS_PER_IP
    total_limit = MAX_CONNECTIONS + TOTAL_CONNECTION_MARGIN

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        self._census_lock = threading.Lock()
        self._per_ip: Counter[str] = Counter()
        self._total = 0
        super().__init__(*args, **kwargs)

    def _admit(self, ip: str) -> bool:
        with self._census_lock:
            if self._total >= self.total_limit or self._per_ip[ip] >= self.per_ip_limit:
                return False
            self._per_ip[ip] += 1
            self._total += 1
            return True

    def _leave(self, ip: str) -> None:
        with self._census_lock:
            self._per_ip[ip] -= 1
            self._total -= 1
            if self._per_ip[ip] <= 0:
                del self._per_ip[ip]

    def process_request(self, request: Any, client_address: Any) -> None:
        ip = str(client_address[0])
        if not self._admit(ip):
            self.shutdown_request(request)
            return
        try:  # se salta el semáforo del panel: aquí la cuenta es la propia
            ThreadingHTTPServer.process_request(self, request, client_address)
        except Exception:
            self._leave(ip)
            raise

    def process_request_thread(self, request: Any, client_address: Any) -> None:
        try:
            ThreadingHTTPServer.process_request_thread(self, request, client_address)
        finally:
            self._leave(str(client_address[0]))


class TeleopServer:
    """Envuelve el servidor HTTP; ``start()`` lanza un hilo daemon."""

    def __init__(self, controller: Any, *, host: str, port: int, token: str, hub: Any = None,
                 inspector: Any = None, page_html: str | None = None) -> None:
        if not isinstance(token, str) or len(token.strip()) < MIN_TOKEN_LENGTH:
            raise ValueError(f"El token del mando debe tener al menos {MIN_TOKEN_LENGTH} caracteres.")
        self.controller, self.hub, self.inspector = controller, hub, inspector
        self._token = token.encode("utf-8")
        self._page_html = page_html
        self.instance_id = secrets.token_hex(8)
        self.closing = False
        self._httpd = _ReservedServer((host, port), _make_handler(self))
        self._thread: threading.Thread | None = None

    @property
    def address(self) -> tuple[str, int]:
        host, port = self._httpd.server_address[:2]
        return str(host), int(port)

    def start(self) -> None:
        if self._thread is None:
            self._thread = threading.Thread(target=self._httpd.serve_forever, kwargs={"poll_interval": 0.05},
                                            name="teleop-server", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        self.closing = True  # las conexiones keep-alive vivas dejan de poder conducir
        if self._thread is not None:
            self._httpd.shutdown()
            self._thread.join(timeout=5)
            self._thread = None
        self._httpd.server_close()

    def token_ok(self, supplied: str | None) -> bool:
        return bool(supplied) and hmac.compare_digest(supplied.encode("utf-8", "replace"), self._token)

    def page(self) -> str | None:
        if self._page_html is not None:
            return self._page_html
        try:
            from robotica.teleop_page import PAGE_HTML  # noqa: PLC0415 - la escribe otro módulo
        except ImportError:
            return None
        return PAGE_HTML

    def state_payload(self) -> dict[str, Any]:
        payload = dict(self.controller.snapshot())
        payload["inspeccion"] = None if self.inspector is None else self.inspector.state()
        payload["api_disponible"] = bool(self.inspector is not None and self.inspector.api_available())
        payload["instancia"] = self.instance_id
        return payload


def _reply_dict(reply: Any) -> dict[str, Any]:
    return {"aceptada": bool(reply.accepted), "motivo": str(reply.reason)}


def _make_handler(app: TeleopServer) -> type[BaseHTTPRequestHandler]:
    class MandoHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "RoboticaMando"
        sys_version = ""
        timeout = SOCKET_TIMEOUT_S

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def log_error(self, format: str, *args: Any) -> None:  # noqa: A002
            # No se registra la línea de petición: podría llevar ?clave=<token>.
            code = args[0] if args and isinstance(args[0], int) else "?"
            LOGGER.warning("Mando: error %s en una petición de %s", code, self.client_address[0])

        # --- respuestas ---
        def _send(self, status: int, body: bytes, content_type: str, extra: dict[str, str] | None = None) -> None:
            self.send_response(status)
            if body or status != 204:
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
            for name, value in (extra or {}).items():
                self.send_header(name, value)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", CSP)
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Referrer-Policy", "no-referrer")
            if self.close_connection:
                self.send_header("Connection", "close")
            self.end_headers()
            if body:
                self.wfile.write(body)

        def _json(self, status: int, data: Any) -> None:
            self._send(status, json.dumps(data, default=str, ensure_ascii=False).encode("utf-8"),
                       "application/json; charset=utf-8")

        def _answer(self, status: int, accepted: bool, reason: str) -> None:
            self._json(status, {"aceptada": accepted, "motivo": reason})

        def _forbidden(self) -> None:
            self.close_connection = True
            self._drain_body()
            self._answer(403, False, "TOKEN_INVALIDO")

        def _drain_body(self) -> None:
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                return
            if length > 0:
                self.rfile.read(min(length, MAX_DRAIN_BYTES))

        def _token_valid(self) -> bool:
            return app.token_ok(self.headers.get(TOKEN_HEADER))

        def _wrong_route(self, allowed: tuple[str, ...], path: str) -> None:
            self.close_connection = True
            self._drain_body()
            known = path in _GET_ROUTES + _POST_ROUTES and path not in allowed
            self._answer(405 if known else 404, False, "METODO_NO_PERMITIDO" if known else "RUTA_DESCONOCIDA")

        def _method_not_allowed(self) -> None:
            self._wrong_route((), "/")

        do_PUT = do_DELETE = do_PATCH = do_HEAD = do_OPTIONS = _method_not_allowed

        # --- GET ---
        def do_GET(self) -> None:
            path = urlsplit(self.path).path
            if path == "/":
                self._get_page()
            elif path not in _GET_ROUTES:
                self._wrong_route(_GET_ROUTES, path)
            elif not self._token_valid():
                self._forbidden()
            elif path == "/api/estado":
                self._json(200, app.state_payload())
            elif path == "/api/fotograma":
                self._get_frame()
            else:
                self._get_inspection_photo()

        def _get_page(self) -> None:
            page = app.page()
            if page is None:
                self._answer(503, False, "PAGINA_NO_DISPONIBLE")
            else:
                self._send(200, page.encode("utf-8"), "text/html; charset=utf-8")

        def _get_frame(self) -> None:
            if app.hub is None:
                self._answer(503, False, "SIN_CAMARA")
            elif app.hub.failure() is not None:
                self._answer(503, False, str(app.hub.failure()))
            else:
                latest = app.hub.latest()
                if latest is None:
                    self._send(204, b"", "image/jpeg")
                else:
                    self._send(200, latest[1], "image/jpeg", {"X-Frame-Seq": str(latest[0])})

        def _get_inspection_photo(self) -> None:
            data = None if app.inspector is None else app.inspector.photo_bytes()
            if data is None:
                self._answer(404, False, "FOTO_NO_DISPONIBLE")
            else:
                self._send(200, data, "image/jpeg")

        # --- POST ---
        def _read_json(self) -> dict[str, Any] | None:
            """Cuerpo JSON (objeto); si no es válido responde 400/413 y devuelve None."""
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                length = -1
            if length < 0 or length > MAX_BODY_BYTES:
                self.close_connection = True
                if length > 0:
                    self.rfile.read(min(length, MAX_DRAIN_BYTES))
                self._answer(413 if length > 0 else 400, False,
                             "CUERPO_DEMASIADO_GRANDE" if length > 0 else "LONGITUD_INVALIDA")
                return None
            raw = self.rfile.read(length) if length else b""
            ctype = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
            try:
                body = json.loads(raw.decode("utf-8")) if ctype == "application/json" else None
            except (UnicodeDecodeError, ValueError, RecursionError):
                body = None
            if not isinstance(body, dict):
                self._answer(400, False, "JSON_INVALIDO")
                return None
            return body

        def do_POST(self) -> None:
            path = urlsplit(self.path).path
            if path not in _POST_ROUTES:
                self._wrong_route(_POST_ROUTES, path)
            elif path == "/api/parada":
                self._post_stop(self._token_valid())
            elif not self._token_valid():
                self._forbidden()
            else:
                body = self._read_json()
                if body is not None:
                    self._dispatch(path, body)

        def _dispatch(self, path: str, body: dict[str, Any]) -> None:
            try:
                if path == "/api/inspeccionar":
                    self._post_inspect(body)
                    return
                reply = self._controller_call(path, body)
            except _BadValue:
                self._answer(400, False, "VALOR_INVALIDO")
                return
            except _Closing:
                self._answer(503, False, "CERRADO")
                return
            except Exception as error:  # noqa: BLE001 - un fallo del controlador no debe dejar el robot andando
                LOGGER.error("Mando: fallo del controlador (%s)", type(error).__name__)
                self._emergency_stop()
                self._answer(500, False, "ERROR_INTERNO")
                return
            self._json(200, _reply_dict(reply))

        def _controller_call(self, path: str, body: dict[str, Any]) -> Any:
            if path in ("/api/mando", "/api/camara") and app.closing:
                raise _Closing
            if path == "/api/mando":
                client = body.get("cliente")
                if not isinstance(client, str) or not _CLIENT_RE.fullmatch(client):
                    raise _BadValue("cliente")
                values = (_number(body, "acelerador", -1.0, 1.0), _number(body, "direccion", -1.0, 1.0),
                          _number(body, "velocidad", 0.0, 1.0))
                seq = _optional_seq(body)
                extra = {} if seq is None else {"seq": seq}
                return app.controller.submit_drive(*values, client_id=client, **extra)
            if path == "/api/camara":
                return app.controller.submit_camera(_number(body, "pan", -MAX_ANGLE_DEG, MAX_ANGLE_DEG),
                                                    _number(body, "tilt", -MAX_ANGLE_DEG, MAX_ANGLE_DEG))
            return app.controller.rearm(confirmed_by=REARM_CONFIRMED_BY)

        def _emergency_stop(self) -> None:
            try:
                app.controller.request_stop("FALLO_SERVIDOR")
            except Exception as error:  # noqa: BLE001
                LOGGER.error("Mando: no se pudo enclavar la parada (%s)", type(error).__name__)

        def _post_inspect(self, body: dict[str, Any]) -> None:
            use_api = body.get("usar_api", False)
            if not isinstance(use_api, bool):
                raise _BadValue("usar_api")
            if app.inspector is None:
                self._answer(503, False, "SIN_INSPECTOR")
                return
            accepted, reason = app.inspector.start(use_api)
            self._answer(202 if accepted else (429 if reason == "ENFRIAMIENTO" else 409), accepted, reason)

        def _post_stop(self, token_valid: bool) -> None:
            """Aplica la parada ANTES de leer el cuerpo: un cuerpo lento o ausente no la retrasa."""
            try:
                reply = app.controller.request_stop(STOP_REASON_DEFAULT if token_valid else STOP_REASON_NO_TOKEN)
                status, data = 200, _reply_dict(reply)
            except Exception as error:  # noqa: BLE001
                LOGGER.error("Mando: fallo al parar (%s)", type(error).__name__)
                status, data = 500, {"aceptada": False, "motivo": "ERROR_INTERNO"}
            self.close_connection = True
            try:
                self._drain_body()
            except Exception:  # noqa: BLE001 - el móvil puede haber cortado
                pass
            self._json(status, data)

    return MandoHandler
