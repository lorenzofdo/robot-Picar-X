"""Cliente HTTPS genérico que envía la foto y la distancia a un modelo externo y registra la respuesta.

Cumple la prueba de API del reto: una llamada real con la imagen de la cámara y
una consulta de texto con la distancia medida; se registran respuesta y latencia
y se distinguen los fallos (TIMEOUT, HTTP_<código>, NETWORK_ERROR,
INVALID_RESPONSE). Soporta dos formatos: ``openai`` (``/chat/completions``,
válido también para Azure/Gemini compatibles, OpenRouter, Ollama o vLLM) y
``anthropic`` (``/messages``).

Seguridad: el informe es solo texto para que lo lea una persona. NADA de este
módulo se conecta al movimiento: ni la máquina de estados ni los actuadores lo
importan, y una respuesta que no sea un informe válido se descarta. La clave
solo se lee de variables de entorno, no se imprime, no se registra y se oculta
en los fragmentos de respuesta guardados. No se siguen redirecciones (para no
reenviar la clave a otro host). Solo biblioteca estándar.

Variables: UAX_API_PROVIDER, UAX_API_URL (opcional), UAX_API_MODEL,
UAX_API_KEY, UAX_API_TIMEOUT_S (opcional, 0.01 a 30 s), UAX_API_MAX_TOKENS
(opcional, 64 a 8192; por defecto 2048 para que los modelos con razonamiento
no agoten los tokens), UAX_API_REASONING_EFFORT (opcional: none|low|medium|high;
solo openai), UAX_API_JSON_MODE (opcional 1/0; solo openai: response_format json_object).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field, replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Callable, Mapping
from urllib.parse import urlparse

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.external_report import (ExternalReport, ExternalReportRequest, build_report_request, parse_report,
                                      photo_basename)
from robotica.sensor_ids import ULTRASONIC_FRONT

PROVIDERS = ("openai", "anthropic")
DEFAULT_BASE_URLS = {
    "openai": "https://api.openai.com/v1",
    "anthropic": "https://api.anthropic.com/v1",
}
ANTHROPIC_VERSION = "2023-06-01"
MIN_TIMEOUT_S = 0.01
MAX_TIMEOUT_S = 30.0
DEFAULT_TIMEOUT_S = 10.0
MISSION_MAX_TIMEOUT_S = 10.0  # en la misión el tope total de la API es duro (reto: 10 s)
MAX_RESPONSE_BYTES = 1024 * 1024
MAX_EXCERPT_CHARS = 300
MAX_RAW_TEXT_CHARS = 1200
MAX_RESPONSE_TEXT_CHARS = 4000
MAX_ERROR_BODY_BYTES = 4096
LOCAL_HOSTS = ("localhost", "127.0.0.1")
DEFAULT_LOG_PATH = "datos/informes_api.jsonl"
STATE_AVAILABLE = "AVAILABLE"
STATE_UNAVAILABLE = "UNAVAILABLE"
MISSING_CONFIG_MESSAGE = "API no configurada: define UAX_API_PROVIDER, UAX_API_MODEL y UAX_API_KEY"
MIN_MAX_TOKENS = 64
MAX_MAX_TOKENS = 8192
DEFAULT_MAX_TOKENS = 2048
REASONING_EFFORTS = ("none", "low", "medium", "high")
TRUNCATED_MESSAGE = "respuesta cortada (max_tokens)"
_ENV_NAMES = ("UAX_API_PROVIDER", "UAX_API_URL", "UAX_API_MODEL", "UAX_API_KEY", "UAX_API_TIMEOUT_S",
              "UAX_API_MAX_TOKENS", "UAX_API_REASONING_EFFORT", "UAX_API_JSON_MODE", "UAX_API_MODEL_RESERVA",
              "UAX_API_KEY_RESERVA")


@dataclass(frozen=True)
class ApiConfig:
    provider: str  # "openai" | "anthropic"
    base_url: str
    model: str
    api_key: str = field(repr=False)
    timeout_s: float = DEFAULT_TIMEOUT_S
    max_tokens: int = DEFAULT_MAX_TOKENS
    reasoning_effort: str | None = None  # solo openai; None = no se envía
    json_mode: bool = False  # solo openai: response_format json_object
    # Modelo de reserva (UAX_API_MODEL_RESERVA): si el principal está saturado (HTTP 503/429) se reintenta
    # en el acto con este, dentro del mismo tope de tiempo. None = sin reserva.
    fallback_model: str | None = None
    # Clave de reserva (UAX_API_KEY_RESERVA) para el intento de reserva (cuota/429 por clave). Nunca se imprime.
    fallback_api_key: str | None = field(default=None, repr=False)


@dataclass(frozen=True)
class ApiCallResult:
    state: str  # "AVAILABLE" | "UNAVAILABLE"
    reason: str  # "OK", "TIMEOUT", "HTTP_<código>", "NETWORK_ERROR", "INVALID_RESPONSE"
    latency_ms: float
    report: ExternalReport | None = None
    raw_excerpt: str | None = None
    # Texto completo que devolvió el modelo (o el cuerpo del error HTTP), saneado, con
    # la clave oculta y acotado a MAX_RESPONSE_TEXT_CHARS; None sin respuesta (TIMEOUT, red).
    response_text: str | None = None
    text: str | None = None  # respuesta en bruto, solo con accept_any_text (sin clave, recortada)
    model_used: str | None = None  # solo si contestó el modelo de reserva

    def to_dict(self) -> dict:
        """Datos registrables: sin clave ni imagen."""
        data = self._base_dict()
        if self.text is not None:
            data["text"] = self.text
        return data

    def _base_dict(self) -> dict:
        return {
            "state": self.state,
            "reason": self.reason,
            "latency_ms": round(self.latency_ms, 1),
            "report": None if self.report is None else {
                "observacion": self.report.observacion,
                "riesgo": self.report.riesgo,
                "recomendacion": self.report.recomendacion,
            },
            "raw_excerpt": self.raw_excerpt,
            "response_text": self.response_text,
            **({"model_used": self.model_used} if self.model_used else {}),
        }


def _valid_url(url: str) -> bool:
    try:
        parsed = urlparse(url)
        host = parsed.hostname
        parsed.port  # noqa: B018 - valida el puerto
    except ValueError:
        return False
    if not host or parsed.username or parsed.password:
        return False
    return parsed.scheme == "https" or (parsed.scheme == "http" and host in LOCAL_HOSTS)


def _parse_timeout(raw: str) -> float:
    try:
        value = float(raw)
    except ValueError:
        raise ValueError("UAX_API_TIMEOUT_S debe ser un número") from None
    if not math.isfinite(value) or not MIN_TIMEOUT_S <= value <= MAX_TIMEOUT_S:
        raise ValueError(f"UAX_API_TIMEOUT_S debe estar entre {MIN_TIMEOUT_S} y {MAX_TIMEOUT_S}")
    return value


def _parse_max_tokens(raw: str) -> int:
    try:
        value = int(raw)
    except ValueError:
        raise ValueError("UAX_API_MAX_TOKENS debe ser un entero") from None
    if not MIN_MAX_TOKENS <= value <= MAX_MAX_TOKENS:
        raise ValueError(f"UAX_API_MAX_TOKENS debe estar entre {MIN_MAX_TOKENS} y {MAX_MAX_TOKENS}")
    return value


def _parse_reasoning_effort(raw: str) -> str:
    value = raw.lower()
    if value not in REASONING_EFFORTS:
        raise ValueError(f"UAX_API_REASONING_EFFORT debe ser uno de: {', '.join(REASONING_EFFORTS)}")
    return value


def _parse_json_mode(raw: str) -> bool:
    if raw not in ("0", "1"):
        raise ValueError("UAX_API_JSON_MODE debe ser 1 o 0")
    return raw == "1"


def load_api_config(environ: Mapping[str, str] = os.environ) -> ApiConfig | None:
    """Lee la configuración del entorno: None si no hay nada; ValueError (sin la clave) si es inválida."""
    values = {name: (environ.get(name) or "").strip() for name in _ENV_NAMES}
    if not any(values.values()):
        return None
    missing = [n for n in ("UAX_API_PROVIDER", "UAX_API_MODEL", "UAX_API_KEY") if not values[n]]
    if missing:
        raise ValueError("configuración de API incompleta: falta " + ", ".join(missing))
    provider = values["UAX_API_PROVIDER"].lower()
    if provider not in PROVIDERS:
        raise ValueError(f"UAX_API_PROVIDER debe ser uno de: {', '.join(PROVIDERS)}")
    base_url = (values["UAX_API_URL"] or DEFAULT_BASE_URLS[provider]).rstrip("/")
    if not _valid_url(base_url):
        raise ValueError("UAX_API_URL debe ser https:// (http solo para localhost o 127.0.0.1) y sin credenciales")
    timeout_s = _parse_timeout(values["UAX_API_TIMEOUT_S"]) if values["UAX_API_TIMEOUT_S"] else DEFAULT_TIMEOUT_S
    raw_tokens, raw_effort, raw_json = (values["UAX_API_MAX_TOKENS"], values["UAX_API_REASONING_EFFORT"],
                                        values["UAX_API_JSON_MODE"])
    max_tokens = _parse_max_tokens(raw_tokens) if raw_tokens else DEFAULT_MAX_TOKENS
    effort = _parse_reasoning_effort(raw_effort) if raw_effort else None
    json_mode = _parse_json_mode(raw_json) if raw_json else False
    return ApiConfig(provider=provider, base_url=base_url, model=values["UAX_API_MODEL"],
                     api_key=values["UAX_API_KEY"], timeout_s=timeout_s, max_tokens=max_tokens,
                     reasoning_effort=effort, json_mode=json_mode,
                     fallback_model=values["UAX_API_MODEL_RESERVA"] or None,
                     fallback_api_key=values["UAX_API_KEY_RESERVA"] or None)


def cap_mission_timeout(config: ApiConfig, log) -> ApiConfig:
    """Config con el tope duro de la misión: un ``timeout_s`` mayor se limita y se avisa (sin datos sensibles)."""
    if config.timeout_s <= MISSION_MAX_TIMEOUT_S:
        return config
    log(f"AVISO: UAX_API_TIMEOUT_S={config.timeout_s:g} s supera el tope de la misión; "
        f"se usa {MISSION_MAX_TIMEOUT_S:g} s")
    return replace(config, timeout_s=MISSION_MAX_TIMEOUT_S)


def _build_http_request(request: ExternalReportRequest, config: ApiConfig) -> urllib.request.Request:
    headers = {"Content-Type": "application/json", "Accept": "application/json", "User-Agent": USER_AGENT}
    if config.provider == "openai":
        url = f"{config.base_url}/chat/completions"
        headers["Authorization"] = f"Bearer {config.api_key}"
        data_url = f"data:{request.media_type};base64,{request.image_base64}"
        body = {
            "model": config.model,
            "max_tokens": config.max_tokens,
            "messages": [{"role": "user", "content": [
                {"type": "text", "text": request.prompt},
                {"type": "image_url", "image_url": {"url": data_url}},
            ]}],
        }
        if config.reasoning_effort:
            body["reasoning_effort"] = config.reasoning_effort
        if config.json_mode:
            body["response_format"] = {"type": "json_object"}
    else:
        url = f"{config.base_url}/messages"
        headers["x-api-key"] = config.api_key
        headers["anthropic-version"] = ANTHROPIC_VERSION
        body = {
            "model": config.model,
            "max_tokens": config.max_tokens,
            "messages": [{"role": "user", "content": [
                {"type": "image", "source": {"type": "base64", "media_type": request.media_type,
                                              "data": request.image_base64}},
                {"type": "text", "text": request.prompt},
            ]}],
        }
    return urllib.request.Request(url, data=json.dumps(body).encode("utf-8"), headers=headers, method="POST")


def _extract_text(provider: str, payload: object) -> str | None:
    if not isinstance(payload, dict):
        return None
    if provider == "openai":
        choices = payload.get("choices")
        if not isinstance(choices, list) or not choices or not isinstance(choices[0], dict):
            return None
        message = choices[0].get("message")
        content = message.get("content") if isinstance(message, dict) else None
        return content if isinstance(content, str) else None
    blocks = payload.get("content")
    if not isinstance(blocks, list):
        return None
    texts = [b.get("text") for b in blocks if isinstance(b, dict) and b.get("type") == "text"]
    if not texts or not all(isinstance(t, str) for t in texts):
        return None
    return "".join(texts)


def _finish_reason(provider: str, payload: object) -> str | None:
    if provider != "openai" or not isinstance(payload, dict):
        return None
    choices = payload.get("choices")
    if not isinstance(choices, list) or not choices or not isinstance(choices[0], dict):
        return None
    reason = choices[0].get("finish_reason")
    return reason if isinstance(reason, str) else None


# Formatos habituales de clave o cabecera que un proxy podría devolver en un error.
_SECRET_PATTERN = re.compile(r"(?i)(bearer\s+|x-api-key\W+|sk-)[A-Za-z0-9._\-]{6,}")
_CONTROL_CHARS = re.compile(r"[\x00-\x08\x0b-\x1f\x7f]")


def redact_text(text: str, api_key: str, max_chars: int) -> str:
    """Quita la clave y formatos de clave habituales, caracteres de control, y recorta."""
    cleaned = text.replace(api_key, "***") if api_key else text
    cleaned = _SECRET_PATTERN.sub(lambda m: m.group(1) + "***", cleaned)
    return _CONTROL_CHARS.sub(" ", cleaned)[:max_chars]


def _excerpt(text: str, api_key: str) -> str:
    return redact_text(text, api_key, MAX_EXCERPT_CHARS)


def _response_text(text: str | None, api_key: str) -> str | None:
    return redact_text(text, api_key, MAX_RESPONSE_TEXT_CHARS) if text else None


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):  # noqa: D102
        return None


def _default_opener(http_request, timeout):
    # Sin proxies del entorno (HTTPS_PROXY): la clave va directa al proveedor.
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect)
    return opener.open(http_request, timeout=timeout)


def _is_timeout(error: BaseException) -> bool:
    if isinstance(error, (socket.timeout, TimeoutError)):
        return True
    return isinstance(error, urllib.error.URLError) and isinstance(error.reason, (socket.timeout, TimeoutError))


def _read_limited(response) -> bytes:
    return response.read(MAX_RESPONSE_BYTES + 1)


def _fetch_with_deadline(open_url, http_request, timeout_s: float) -> bytes:
    """Abre y lee la respuesta con un tope TOTAL de ``timeout_s``.

    El timeout de socket es por operación y el DNS lo ignora. La llamada corre en un hilo daemon:
    si vence, se abandona (no bloquea la misión ni su cierre) y se lanza ``TimeoutError``;
    cualquier otro error se relanza tal cual.
    """
    outcome: dict[str, object] = {}

    def work() -> None:
        try:
            with open_url(http_request, timeout_s) as response:
                outcome["raw"] = _read_limited(response)
        except BaseException as error:  # noqa: BLE001 - se relanza en el hilo llamador
            outcome["error"] = error

    worker = threading.Thread(target=work, name="api-externa", daemon=True)
    worker.start()
    worker.join(timeout_s)
    if worker.is_alive():
        raise TimeoutError("tope total de la llamada a la API superado")
    error = outcome.get("error")
    if isinstance(error, BaseException):
        raise error
    return outcome["raw"]  # type: ignore[return-value]


# Cloudflare (p. ej. Groq) bloquea el User-Agent por defecto de urllib (error 1010): nombre de cliente genérico.
USER_AGENT = "uax-robot/1.0"
FALLBACK_REASONS = ("HTTP_503", "HTTP_429")  # modelo saturado / límite: probar el de reserva
MIN_FALLBACK_TIMEOUT_S = 1.0


def send_report(request: ExternalReportRequest, config: ApiConfig, *, opener=None,
                clock: Callable[[], float] = time.monotonic,
                accept_any_text: bool = False) -> ApiCallResult:
    """Como ``_send_once``; si el modelo principal está saturado y hay reserva, la prueba en el acto
    con el tiempo que quede del tope (la latencia registrada es la total)."""
    first = _send_once(request, config, opener=opener, clock=clock, accept_any_text=accept_any_text)
    reserve_key = config.fallback_api_key
    fallback = config.fallback_model or (config.model if reserve_key and reserve_key != config.api_key else None)
    if first.reason not in FALLBACK_REASONS or not fallback:
        return first
    if fallback == config.model and not (reserve_key and reserve_key != config.api_key):
        return first
    remaining = config.timeout_s - first.latency_ms / 1000.0
    if remaining < MIN_FALLBACK_TIMEOUT_S:
        return first
    second = _send_once(request, replace(config, model=fallback, timeout_s=remaining,
                                         api_key=reserve_key or config.api_key), opener=opener,
                        clock=clock, accept_any_text=accept_any_text)
    return replace(second, latency_ms=first.latency_ms + second.latency_ms, model_used=fallback)


def _send_once(request: ExternalReportRequest, config: ApiConfig, *, opener=None,
               clock: Callable[[], float] = time.monotonic,
               accept_any_text: bool = False) -> ApiCallResult:
    """Envía la consulta y devuelve el resultado; nunca lanza excepciones.

    Con ``accept_any_text`` (prompt propio, p. ej. el juez de dudas) no se exige el
    formato del informe: una respuesta con texto da ``AVAILABLE`` y el texto
    (sin clave, recortado) va en ``ApiCallResult.text`` para que lo interprete el llamador.
    """
    open_url = opener or _default_opener
    start = clock()

    def done(state: str, reason: str, report=None, excerpt=None, text=None) -> ApiCallResult:
        return ApiCallResult(state, reason, max(0.0, (clock() - start) * 1000.0), report, excerpt,
                             _response_text(text, config.api_key))

    def fail(reason: str, excerpt: str | None = None, text: str | None = None) -> ApiCallResult:
        return done(STATE_UNAVAILABLE, reason, None, excerpt, text)

    try:
        http_request = _build_http_request(request, config)
        raw = _fetch_with_deadline(open_url, http_request, config.timeout_s)
    except urllib.error.HTTPError as error:
        try:
            body = error.read(MAX_ERROR_BODY_BYTES).decode("utf-8", "replace")
        except Exception:  # noqa: BLE001 - el cuerpo del error es opcional
            body = ""
        finally:
            error.close()
        return fail(f"HTTP_{error.code}", _excerpt(body, config.api_key) if body else None, body)
    except Exception as error:  # noqa: BLE001 - send_report no puede lanzar
        return fail("TIMEOUT" if _is_timeout(error) else "NETWORK_ERROR")

    if len(raw) > MAX_RESPONSE_BYTES:
        return fail("INVALID_RESPONSE", "respuesta mayor de 1 MB")
    text_raw = raw.decode("utf-8", "replace")
    truncated = False
    try:
        payload = json.loads(text_raw)
        text = _extract_text(config.provider, payload)
        truncated = _finish_reason(config.provider, payload) == "length"
    except (ValueError, RecursionError):
        text = None
    if accept_any_text and text is not None and text.strip():
        return ApiCallResult(
            STATE_AVAILABLE,
            "OK",
            max(0.0, (clock() - start) * 1000.0),
            None,
            None,
            _response_text(text.strip(), config.api_key),
            redact_text(text.strip(), config.api_key, MAX_RAW_TEXT_CHARS),
        )
    if config.api_key and text is not None:
        text = text.replace(config.api_key, "***")  # tampoco en los campos del informe
    parsed = parse_report(text) if text is not None else None
    returned = text if text is not None else text_raw
    if parsed is not None and parsed.ok and parsed.report is not None:
        return done(STATE_AVAILABLE, "OK", parsed.report, None, returned)
    if truncated:
        return fail("INVALID_RESPONSE", TRUNCATED_MESSAGE, returned)
    return fail("INVALID_RESPONSE", _excerpt(returned, config.api_key), returned)


_LOCKS: dict[str, threading.Lock] = {}
_LOCKS_GUARD = threading.Lock()


def _path_lock(path: Path) -> threading.Lock:
    key = os.path.abspath(path)
    with _LOCKS_GUARD:
        return _LOCKS.setdefault(key, threading.Lock())


class ApiReportLog:
    """Registro JSON Lines de solo añadir de las llamadas a la API; sin imagen ni clave."""

    def __init__(self, path: str | os.PathLike[str] = DEFAULT_LOG_PATH) -> None:
        self._path = Path(path)

    def record(self, request: ExternalReportRequest, result: ApiCallResult, *, now: datetime,
               provider: str | None = None, model: str | None = None, mission_id: str | None = None,
               round_number: int | None = None, photo_index: int | None = None,
               photo_name: str | None = None, attempt: int | None = None,
               sent_at: datetime | None = None, reenvio: bool = False) -> None:
        """Una línea por intento. ``photo_name`` (o el de la solicitud) se reduce al nombre del archivo."""
        if photo_index is None:
            photo_index = getattr(request, "photo_index", None)
        entry = {
            "logged_at": now.isoformat(), **request.log_record(), **result.to_dict(),
            "mission_id": mission_id, "round": round_number, "photo_index": photo_index,
            "photo_name": photo_basename(photo_name if photo_name is not None
                                         else getattr(request, "photo_name", None)),
            "attempt": attempt, "sent_at": sent_at.isoformat() if isinstance(sent_at, datetime) else None,
        }
        if reenvio:  # reenvío de una solicitud pendiente de una misión anterior (mission_id = el original)
            entry["reenvio"] = True
        if provider is not None:
            entry["provider"] = provider
        if model is not None:
            entry["model"] = model
        line = json.dumps(entry, ensure_ascii=False, sort_keys=True) + "\n"
        # La misión y el hilo de reenvío escriben a la vez: un lock por ruta y la línea entera en un solo write.
        with _path_lock(self._path):
            self._path.parent.mkdir(parents=True, exist_ok=True)
            # Solo legible por el usuario del robot (en Windows el modo se ignora).
            fd = os.open(self._path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
            with os.fdopen(fd, "a", encoding="utf-8", newline="\n") as handle:
                handle.write(line)


FORCED_FAILURE_KINDS = {"timeout": "TIMEOUT", "error": "HTTP_500"}
FORCED_FAILURE_MARKER = "FALLO_FORZADO_ENSAYO"


def forced_failure_sender(kind: str, *, timeout_s: float = DEFAULT_TIMEOUT_S,
                          sleep: Callable[[float], None] = time.sleep) -> Callable[..., ApiCallResult]:
    """Sustituye a ``send_report`` en un ensayo: devuelve el fallo pedido sin abrir ninguna conexión.

    Solo afecta al cliente externo (el movimiento y la decisión local no lo ven). ``timeout`` espera
    ``timeout_s`` antes de fallar, como un TIMEOUT real; ``error`` devuelve HTTP_500 al instante. El
    resultado lleva ``FALLO_FORZADO_ENSAYO`` en ``raw_excerpt`` para distinguirlo en el registro.
    """
    if kind not in FORCED_FAILURE_KINDS:
        raise ValueError(f"fallo forzado debe ser uno de: {', '.join(FORCED_FAILURE_KINDS)}")
    reason = FORCED_FAILURE_KINDS[kind]

    def send(request: object = None, *args: object, **kwargs: object) -> ApiCallResult:
        start = time.monotonic()
        if kind == "timeout":
            sleep(timeout_s)
        latency = max(0.0, (time.monotonic() - start) * 1000.0)
        return ApiCallResult(STATE_UNAVAILABLE, reason, latency, None, FORCED_FAILURE_MARKER)

    return send


def _models_request(config: ApiConfig) -> urllib.request.Request:
    headers = {"Accept": "application/json", "User-Agent": USER_AGENT}
    if config.provider == "openai":
        headers["Authorization"] = f"Bearer {config.api_key}"
    else:
        headers["x-api-key"] = config.api_key
        headers["anthropic-version"] = ANTHROPIC_VERSION
    return urllib.request.Request(f"{config.base_url}/models", headers=headers, method="GET")


def list_models(config: ApiConfig, *, opener=None) -> tuple[list[str] | None, str]:
    """GET {base_url}/models: (ids, "OK") o (None, motivo) sin lanzar ni exponer la clave."""
    open_url = opener or _default_opener
    try:
        raw = _fetch_with_deadline(open_url, _models_request(config), config.timeout_s)
    except urllib.error.HTTPError as error:
        error.close()
        return None, f"HTTP_{error.code}"
    except Exception as error:  # noqa: BLE001 - no puede lanzar
        return None, "TIMEOUT" if _is_timeout(error) else "NETWORK_ERROR"
    if len(raw) > MAX_RESPONSE_BYTES:
        return None, "INVALID_RESPONSE"
    try:
        payload = json.loads(raw.decode("utf-8", "replace"))
    except (ValueError, RecursionError):
        return None, "INVALID_RESPONSE"
    data = payload.get("data") if isinstance(payload, dict) else None
    if not isinstance(data, list):
        return None, "INVALID_RESPONSE"
    ids = [_CONTROL_CHARS.sub(" ", item["id"]).removeprefix("models/")
           for item in data if isinstance(item, dict) and isinstance(item.get("id"), str)]
    return ids, "OK"


PREFLIGHT_TIMEOUT_S = 5.0
_PREFLIGHT_REASONS = {"HTTP_401": "CLAVE_RECHAZADA", "HTTP_403": "CLAVE_RECHAZADA", "HTTP_429": "CUOTA_AGOTADA",
                      "NETWORK_ERROR": "SIN_RED", "TIMEOUT": "SIN_RED"}


def api_preflight(config: ApiConfig, *, opener=None, now: Callable[[], datetime] | None = None) -> dict:
    """Prueba previa ligera (GET /models, sin foto, tope 5 s): ``{"ok": bool, "reason": str, "at": iso}``.

    401/403 -> CLAVE_RECHAZADA, 429 -> CUOTA_AGOTADA, red/tiempo -> SIN_RED. Un 404/405 en /models (el proveedor no lo
    ofrece) o una respuesta atípica con HTTP 200 cuentan como alcanzable (``ok`` true). Nunca lanza ni incluye la clave.
    """
    clock = now or (lambda: datetime.now(timezone.utc))
    ids, reason = list_models(replace(config, timeout_s=min(config.timeout_s, PREFLIGHT_TIMEOUT_S)), opener=opener)
    if ids is not None:
        ok, code = True, "OK"
    elif reason in ("HTTP_404", "HTTP_405"):
        ok, code = True, "MODELS_NO_DISPONIBLE"
    elif reason == "INVALID_RESPONSE":
        ok, code = True, "RESPUESTA_ATIPICA"
    else:
        ok, code = False, _PREFLIGHT_REASONS.get(reason, reason)
    return {"ok": ok, "reason": code, "at": clock().isoformat()}


def _timeout_arg(raw: str) -> float:
    try:
        return _parse_timeout(raw)
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error).replace("UAX_API_TIMEOUT_S", "--timeout-s")) from None


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="python -m robotica.external_client",
                                description="Envía una foto y la distancia al modelo externo y registra el informe.")
    p.add_argument("--foto", default=None, help="ruta de la foto JPEG (obligatoria salvo --listar-modelos)")
    p.add_argument("--distancia-cm", default=None, type=float,
                   help="distancia medida (cm) (obligatoria salvo --listar-modelos)")
    p.add_argument("--listar-modelos", action="store_true", help="imprime los id de modelo disponibles y sale")
    p.add_argument("--decision", choices=("OK", "INCIDENCIA"), default="INCIDENCIA")
    p.add_argument("--confianza", type=float, default=0.9)
    p.add_argument("--categoria", default=None, help="clase de residuo del modelo local")
    p.add_argument("--estacion", default="BAHIA-1")
    p.add_argument("--registro", default=DEFAULT_LOG_PATH)
    p.add_argument("--timeout-s", type=_timeout_arg, default=None, help="sustituye UAX_API_TIMEOUT_S")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        config = load_api_config()
    except ValueError as error:
        print(f"Configuración de API inválida: {error}", file=sys.stderr)
        return 2
    if config is None:
        print(MISSING_CONFIG_MESSAGE, file=sys.stderr)
        return 2
    if args.timeout_s is not None:
        config = replace(config, timeout_s=args.timeout_s)

    if args.listar_modelos:
        ids, reason = list_models(config)
        if ids is None:
            print(f"No se pudo listar modelos: {reason}", file=sys.stderr)
            return 1
        for model_id in ids:
            print(model_id)
        return 0
    if args.foto is None or args.distancia_cm is None:
        print("Faltan --foto y --distancia-cm", file=sys.stderr)
        return 3

    now = datetime.now(timezone.utc)
    try:
        distance = SensorObservation(ULTRASONIC_FRONT, args.distancia_cm, "cm", now, ObservationQuality.VALID)
    except ValueError as error:
        print(f"Distancia inválida: {error}", file=sys.stderr)
        return 3
    built = build_report_request(
        args.foto, distance=distance, mission_state="INSPECCION", local_decision=args.decision,
        local_confidence=args.confianza, station_id=args.estacion, now=now,
        max_distance_age=timedelta(seconds=5), local_category=args.categoria)
    if not built.ok or built.request is None:
        print(f"No se envía la consulta: {built.reason}", file=sys.stderr)
        return 3

    sent_at = datetime.now(timezone.utc)
    result = send_report(built.request, config)
    try:
        ApiReportLog(args.registro).record(built.request, result, now=datetime.now(timezone.utc),
                                           provider=config.provider, model=config.model,
                                           attempt=1, sent_at=sent_at)
    except OSError as error:
        print(f"No se pudo escribir el registro: {type(error).__name__}", file=sys.stderr)
    summary = {"state": result.state, "reason": result.reason, "latency_ms": round(result.latency_ms, 1),
               "report": result.to_dict()["report"]}
    if result.raw_excerpt:
        summary["raw_excerpt"] = result.raw_excerpt
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if result.state == STATE_AVAILABLE else 1


if __name__ == "__main__":
    raise SystemExit(main())
