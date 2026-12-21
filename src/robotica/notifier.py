"""Avisos locales opcionales de incidencias, sin controlar la misión."""

from __future__ import annotations

import hashlib
import http.client
import ipaddress
import json
import logging
import queue
import threading
import time
import urllib.request
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import urlparse

DEFAULT_FILE_PATH = Path("datos/avisos.jsonl")
MAX_ATTEMPTS = 3
INITIAL_DELAY_S = 0.1
QUEUE_MAX = 16  # avisos pendientes: si la red va muy mal se descartan los nuevos, nunca se bloquea el control
LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True)
class Notification:
    incident_id: str
    zone: str
    category: str | None
    relative_url: str
    assignee: str | None = None  # alias de la zona (nunca nombre real ni foto)

    def payload(self) -> dict[str, str | None]:
        data: dict[str, str | None] = {"id": self.incident_id, "zona": self.zone, "categoria": self.category,
                                       "ruta": self.relative_url}
        if self.assignee is not None:
            data["asignado"] = self.assignee
        return data


@dataclass(frozen=True)
class NotificationResult:
    sent: bool
    reason: str
    attempts: int


class Notifier:
    """Canal desactivado salvo que se habilite explícitamente al construirlo."""

    def __init__(self, *, enabled: bool = False, file_path: Path | None = None,
                 webhook_url: str | None = None, sender: Callable[[str, bytes], None] | None = None,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        if webhook_url is not None and not _is_lan_url(webhook_url):
            raise ValueError("el webhook debe ser HTTP en localhost o red privada")
        self._enabled, self._file, self._url = enabled, file_path, webhook_url
        self._sender, self._sleep = sender or _post, sleep

    def notify(self, notice: Notification) -> NotificationResult:
        if not self._enabled:
            return NotificationResult(False, "DESACTIVADO", 0)
        if self._already_sent(notice.incident_id):
            return NotificationResult(False, "DUPLICADO", 0)
        body = json.dumps(notice.payload(), ensure_ascii=False, separators=(",", ":")).encode()
        attempts = self._send_webhook(body)
        if self._url is not None and attempts == MAX_ATTEMPTS + 1:
            return NotificationResult(False, "WEBHOOK_FALLIDO", MAX_ATTEMPTS)
        self._append(notice)
        return NotificationResult(True, "ENVIADO", attempts)

    def _send_webhook(self, body: bytes) -> int:
        if self._url is None:
            return 0
        for attempt in range(1, MAX_ATTEMPTS + 1):
            try:
                self._sender(self._url, body)
                return attempt
            except (OSError, http.client.HTTPException, ValueError):
                if attempt < MAX_ATTEMPTS:
                    self._sleep(INITIAL_DELAY_S * 2 ** (attempt - 1))
        return MAX_ATTEMPTS + 1

    def _already_sent(self, incident_id: str) -> bool:
        if self._file is None or not self._file.is_file():
            return False
        return any(item.get("id") == incident_id for item in _json_lines(self._file))

    def _append(self, notice: Notification) -> None:
        if self._file is None:
            return
        self._file.parent.mkdir(parents=True, exist_ok=True)
        record = {**notice.payload(), "payload_sha256": hashlib.sha256(
            json.dumps(notice.payload(), sort_keys=True).encode()).hexdigest()}
        with self._file.open("a", encoding="utf-8", newline="\n") as stream:
            stream.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")


class BackgroundNotifier:
    """Envía avisos en un hilo daemon con cola acotada: ``submit`` nunca bloquea ni lanza (el bucle de control
    no puede esperar a la red). Los fallos se registran y no afectan a la búsqueda."""

    def __init__(self, notifier: Notifier, log: Callable[[str], None] = lambda text: None) -> None:
        self._notifier, self._log = notifier, log
        self._queue: queue.Queue[Notification | None] = queue.Queue(maxsize=QUEUE_MAX)
        self._thread = threading.Thread(target=self._run, name="busqueda-avisos", daemon=True)
        self._thread.start()

    def submit(self, notice: Notification) -> bool:
        try:
            self._queue.put_nowait(notice)
            return True
        except queue.Full:
            self._log("AVISO: cola de avisos llena; aviso descartado (la incidencia sigue en la app)")
            return False

    def _run(self) -> None:
        while (notice := self._queue.get()) is not None:
            try:
                result = self._notifier.notify(notice)
                if not result.sent:
                    self._log(f"aviso {notice.incident_id} no enviado: {result.reason}")
            except Exception as error:  # noqa: BLE001 - un fallo de red nunca debe afectar a la búsqueda
                self._log(f"aviso {notice.incident_id} falló: {type(error).__name__}")

    def close(self, timeout_s: float = 1.0) -> None:
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            return  # el hilo es daemon: no retiene la salida del proceso
        self._thread.join(timeout_s)


def notifications_from_jsonl(path: Path) -> tuple[Notification, ...]:
    """Extrae solo eventos nuevos que ya tienen una asignación de zona/equipo."""
    result: list[Notification] = []
    for event in _json_lines(path):
        assigned = event.get("responsables") or event.get("asignado_a") or event.get("responsable")
        incident_id, zone = event.get("incident_id"), event.get("station_id") or event.get("zona")
        if event.get("event") == "creada" and assigned and isinstance(incident_id, str) and isinstance(zone, str):
            category = event.get("category") if isinstance(event.get("category"), str) else None
            result.append(Notification(incident_id, zone, category, f"/incidencias/{incident_id}"))
    return tuple(result)


def _json_lines(path: Path) -> list[dict]:
    try:
        return [item for line in path.read_text(encoding="utf-8", errors="replace").splitlines()
                if line and isinstance((item := _parse(line)), dict)]
    except OSError:
        return []


def _parse(line: str) -> object:
    try:
        return json.loads(line)
    except (ValueError, RecursionError):
        return None


def _is_lan_url(value: str) -> bool:
    parsed = urlparse(value)
    host = parsed.hostname or ""
    if parsed.scheme != "http" or host == "localhost":
        return parsed.scheme == "http" and host == "localhost"
    try:
        address = ipaddress.ip_address(host)
    except ValueError:
        return False
    return (address.is_loopback or address.is_private) and not address.is_link_local


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *_args: object, **_kwargs: object) -> None:
        return None  # una redirección podría sacar el aviso de la LAN


# ProxyHandler({}) anula el proxy del entorno (http_proxy): el aviso «solo LAN» nunca sale por un proxy.
def _build_opener() -> urllib.request.OpenerDirector:
    return urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect)


_NO_REDIRECT = _build_opener()


def _post(url: str, body: bytes) -> None:
    request = urllib.request.Request(url, data=body, method="POST",
                                     headers={"Content-Type": "application/json"})
    with _NO_REDIRECT.open(request, timeout=2) as response:
        if not 200 <= response.status < 300:
            raise OSError(f"HTTP {response.status}")
