"""Solicitudes a la API externa que quedaron sin respuesta final al cerrar la misión.

Al salir se guardan en ``datos/api_pendiente/`` (un ``<id>.json`` y su ``<id>.jpg`` por solicitud) y la
siguiente misión con API las reenvía en segundo plano. Nunca se guarda ninguna clave ni token: la
solicitud (``ExternalReportRequest``) no los contiene y además se filtra toda clave con aspecto de secreto.
La foto va en un ``.jpg`` junto al JSON (referenciada por nombre) y se comprueba con su SHA-256 al leerla.

Solo es evidencia: nada de este módulo toca motores ni bloquea el INICIO. Límites: 20 archivos y 48 h.
"""

from __future__ import annotations

import base64
import hashlib
import json
import os
import re
import threading
from collections.abc import Callable, Iterable
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from robotica.external_report import ExternalReportRequest, photo_basename

MAX_PENDING_FILES = 20
MAX_AGE_S = 48 * 3600.0
MAX_IMAGE_BYTES = 8 * 1024 * 1024
MAX_RESEND_ATTEMPTS = 4
INVALID_RESPONSE_EXTRA_RETRIES = 2
NEVER_DELETE_REASONS = ("HTTP_401", "HTTP_403")  # problema de clave: se conserva para reenviar con otra
_SECRET_KEY_RE = re.compile(r"(?i)token|clave|key|secret|password|passwd|authorization")
_ID_RE = re.compile(r"[^A-Za-z0-9_.-]")
_REQUEST_FIELDS = ("prompt", "media_type", "image_sha256", "image_size_bytes", "station_id", "distance_cm",
                   "local_category", "photo_index", "photo_name", "local_reason")

Log = Callable[[str], None]


def _safe_id(raw: object) -> str:
    cleaned = _ID_RE.sub("_", str(raw))[:80].strip("._")
    return cleaned or "solicitud"


def _atomic_write_bytes(path: Path, data: bytes) -> None:
    tmp = path.with_name(path.name + ".tmp")
    try:
        with open(tmp, "wb") as handle:
            handle.write(data)
        os.replace(tmp, path)
    except BaseException:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise


def _request_record(request: Any) -> dict[str, Any]:
    record: dict[str, Any] = {name: getattr(request, name, None) for name in _REQUEST_FIELDS}
    record["photo_name"] = photo_basename(record["photo_name"])  # nunca una ruta completa
    record["distance_observed_at"] = request.distance_observed_at.isoformat()
    record["created_at"] = request.created_at.isoformat()
    return {k: v for k, v in record.items() if not _SECRET_KEY_RE.search(k)}


def _photo_path(json_path: Path) -> Path:
    return json_path.with_suffix(".jpg")


def _remove(json_path: Path, log: Log) -> None:
    for path in (json_path, _photo_path(json_path)):
        try:
            path.unlink()
        except FileNotFoundError:
            pass
        except OSError as error:
            log(f"api_pendiente: no se pudo borrar {path.name} ({type(error).__name__})")


def _entries(directory: Path) -> list[Path]:
    try:
        return sorted(p for p in Path(directory).glob("*.json") if p.is_file())
    except OSError:
        return []


def _saved_at(path: Path) -> float:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return datetime.fromisoformat(str(data["saved_at"])).timestamp()
    except Exception:  # noqa: BLE001 - archivo ilegible: se usa su fecha de modificación
        try:
            return path.stat().st_mtime
        except OSError:
            return 0.0


def prune(directory: Path | str, *, now: datetime, log: Log = lambda m: None,
          max_files: int = MAX_PENDING_FILES, max_age_s: float = MAX_AGE_S) -> int:
    """Descarta (con log) lo más viejo de ``max_age_s`` y lo que exceda ``max_files`` (los más viejos primero)."""
    entries = sorted(((_saved_at(p), p) for p in _entries(Path(directory))), key=lambda item: item[0])
    removed = 0
    keep: list[tuple[float, Path]] = []
    for saved, path in entries:
        if now.timestamp() - saved > max_age_s:
            log(f"api_pendiente: descartada {path.name} (más de {max_age_s / 3600:g} h)")
            _remove(path, log)
            removed += 1
        else:
            keep.append((saved, path))
    for _saved, path in keep[:max(0, len(keep) - max_files)]:
        log(f"api_pendiente: descartada {path.name} (límite de {max_files} archivos)")
        _remove(path, log)
        removed += 1
    return removed


def discard(directory: Path | str, ids: Iterable[str], *, log: Log = lambda m: None) -> None:
    """Borra las pendientes con esos ids (ya obtuvieron respuesta final)."""
    for item_id in ids:
        _remove(Path(directory) / f"{_safe_id(item_id)}.json", log)


def save_pending(directory: Path | str, items: Iterable[tuple[str, Any]], *, mission_id: str, now: datetime,
                 log: Log = lambda m: None) -> int:
    """Guarda cada ``(id, solicitud)``; devuelve cuántas se guardaron. Nunca lanza."""
    target = Path(directory)
    saved = 0
    try:
        target.mkdir(parents=True, exist_ok=True)
    except OSError as error:
        log(f"api_pendiente: no se pudo crear {target} ({type(error).__name__})")
        return 0
    for item_id, request in items:
        try:
            name = _safe_id(item_id)
            image = base64.b64decode(request.image_base64, validate=True)
            record = {"id": str(item_id)[:120], "mission_id": mission_id, "saved_at": now.isoformat(),
                      "photo_file": f"{name}.jpg", "request": _request_record(request)}
            _atomic_write_bytes(target / f"{name}.jpg", image)
            _atomic_write_bytes(target / f"{name}.json",
                                (json.dumps(record, ensure_ascii=False, indent=2) + "\n").encode("utf-8"))
            saved += 1
        except Exception as error:  # noqa: BLE001 - guardar es evidencia: un fallo no tumba la salida
            log(f"api_pendiente: no se pudo guardar {str(item_id)[:40]} ({type(error).__name__})")
    prune(target, now=now, log=log)
    if saved:
        log(f"api_pendiente: {saved} solicitud(es) guardadas en {target} para reenviar en la próxima misión")
    return saved


def _load(json_path: Path) -> tuple[dict[str, Any], ExternalReportRequest]:
    record = json.loads(json_path.read_text(encoding="utf-8"))
    fields = dict(record["request"])
    photo = _photo_path(json_path)
    if photo.stat().st_size > MAX_IMAGE_BYTES:
        raise ValueError("foto demasiado grande")
    data = photo.read_bytes()
    if hashlib.sha256(data).hexdigest() != fields["image_sha256"]:
        raise ValueError("foto no coincide con su SHA-256")
    request = ExternalReportRequest(
        prompt=str(fields["prompt"]), image_base64=base64.b64encode(data).decode("ascii"),
        media_type=str(fields["media_type"]), image_sha256=str(fields["image_sha256"]),
        image_size_bytes=len(data), station_id=str(fields["station_id"]),
        distance_cm=float(fields["distance_cm"]),
        distance_observed_at=datetime.fromisoformat(fields["distance_observed_at"]),
        created_at=datetime.fromisoformat(fields["created_at"]),
        local_category=fields.get("local_category"), photo_index=fields.get("photo_index"),
        photo_name=fields.get("photo_name"), local_reason=fields.get("local_reason"))
    return record, request


def _retryable(reason: str, invalid_seen: int) -> bool:
    if reason in ("TIMEOUT", "NETWORK_ERROR", "HTTP_429") or (reason.startswith("HTTP_5") and len(reason) == 8):
        return True
    return reason == "INVALID_RESPONSE" and invalid_seen <= INVALID_RESPONSE_EXTRA_RETRIES


def _resend_one(json_path: Path, send_report: Callable[..., Any], log_api: Callable[..., Any] | None,
                stop: threading.Event, retry_s: float, clock: Callable[[], datetime], log: Log) -> str:
    """Devuelve ``enviada``, ``descartada`` (final sin éxito), ``conservada`` o ``corrupta``."""
    try:
        record, request = _load(json_path)
    except Exception as error:  # noqa: BLE001
        log(f"api_pendiente: {json_path.name} ilegible ({type(error).__name__}); se descarta")
        _remove(json_path, log)
        return "corrupta"
    invalid_seen = 0
    for attempt in range(1, MAX_RESEND_ATTEMPTS + 1):
        if stop.is_set():
            return "conservada"
        sent_at = clock()
        try:
            result = send_report(request)
        except Exception as error:  # noqa: BLE001 - send_report no debería lanzar
            log(f"api_pendiente: fallo al reenviar ({type(error).__name__})")
            return "conservada"
        reason = str(getattr(result, "reason", "") or "")
        if log_api is not None:
            try:
                log_api(request, result, now=clock(), mission_id=record.get("mission_id"), attempt=attempt,
                        sent_at=sent_at, photo_name=photo_basename(request.photo_name), reenvio=True)
            except Exception as error:  # noqa: BLE001
                log(f"api_pendiente: no se pudo anotar el reenvío ({type(error).__name__})")
        if getattr(result, "state", "") == "AVAILABLE":
            _remove(json_path, log)
            return "enviada"
        invalid_seen += reason == "INVALID_RESPONSE"
        if not _retryable(reason, invalid_seen):
            if reason in NEVER_DELETE_REASONS:
                return "conservada"
            _remove(json_path, log)
            return "descartada"
        if attempt < MAX_RESEND_ATTEMPTS and stop.wait(max(0.0, retry_s)):
            return "conservada"
    return "conservada"


def resend_pending(directory: Path | str, send_report: Callable[..., Any],
                   log_api: Callable[..., Any] | None, *, stop: threading.Event | None = None,
                   retry_s: float = 15.0, clock: Callable[[], datetime] | None = None,
                   log: Log = lambda m: None) -> dict[str, int]:
    """Reenvía cada pendiente (bloqueante; usar ``start_resend`` para segundo plano). Nunca lanza."""
    stop = stop or threading.Event()
    clock = clock or (lambda: datetime.now(timezone.utc))
    counts = {"enviada": 0, "descartada": 0, "conservada": 0, "corrupta": 0}
    try:
        prune(directory, now=clock(), log=log)
        for path in _entries(Path(directory)):
            if stop.is_set():
                break
            counts[_resend_one(path, send_report, log_api, stop, retry_s, clock, log)] += 1
    except Exception as error:  # noqa: BLE001
        log(f"api_pendiente: reenvío interrumpido ({type(error).__name__})")
    if any(counts.values()):
        log("api_pendiente: reenvío " + ", ".join(f"{k}={v}" for k, v in counts.items() if v))
    return counts


def start_resend(directory: Path | str, send_report: Callable[..., Any], log_api: Callable[..., Any] | None,
                 *, retry_s: float = 15.0, log: Log = lambda m: None) -> tuple[threading.Thread | None, threading.Event]:
    """Hilo demonio con el reenvío; ``(None, stop)`` si no hay nada pendiente. Poner ``stop`` al salir."""
    stop = threading.Event()
    if not _entries(Path(directory)):
        return None, stop
    thread = threading.Thread(target=resend_pending, name="api-reenvio", daemon=True,
                              args=(directory, send_report, log_api),
                              kwargs={"stop": stop, "retry_s": retry_s, "log": log})
    thread.start()
    return thread, stop


def pending_dir_for(api_log_path: Path | str) -> Path:
    """``datos/api_pendiente`` junto al registro de la API (``datos/informes_api.jsonl``)."""
    return Path(api_log_path).parent / "api_pendiente"


__all__ = ["MAX_PENDING_FILES", "MAX_AGE_S", "save_pending", "discard", "prune", "resend_pending", "start_resend",
           "pending_dir_for"]
