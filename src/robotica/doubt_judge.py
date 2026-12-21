"""Juez de decisión CONJUNTA: modelo local + API externa en cada inspección.

Con la API configurada se consulta en TODA inspección (el robot está parado, la
latencia es aceptable). Reglas (``source="CONJUNTA"`` cuando la API contesta bien):

* API dice residuo -> marcar (categoría de la API si es de ``WASTE_CLASSES``; si no, la local).
* API dice no residuo y el local no está seguro (< ``high``) -> no marcar.
* API dice no residuo pero el local está seguro (>= ``high``) -> marcar como DUDOSA
  (``dubious=True``, motivo "DESACUERDO") para que lo revise una persona.
* API caída, sin clave, respuesta inválida o foto no válida -> decide el local con la
  ``DoubtPolicy`` (``source="LOCAL"``): seguro marca, bajo no marca, y en la zona de
  duda marca como DUDOSA (mejor un falso aviso que basura olvidada).
* ``keep_moving`` solo puede RESTRINGIR: ``(not floor_doubt) and suelo_seguro is not False``.
  La API puede añadir una parada (``suelo_seguro=false``) pero nunca levantar la duda de
  suelo del robot local (una API errónea o manipulada no debe dar luz verde).
* La foto y el contexto se envían a la API externa: en la zona no debe haber personas.

El veredicto es solo informativo para la misión y la app: nunca mueve el robot ni
interviene en la cadena de parada. La clave de la API nunca entra en el veredicto,
los registros ni los motivos de error (solo se anotan códigos como TIMEOUT).
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

from robotica.external_client import (
    STATE_AVAILABLE,
    ApiCallResult,
    ApiConfig,
    redact_text,
    send_report,
)
from robotica.external_report import build_prompt_request
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES

SOURCE_JOINT = "CONJUNTA"
SOURCE_LOCAL = "LOCAL"
API_OK = "OK"
API_FAILED = "FALLO"
API_NO_KEY = "SIN_CLAVE"
API_NOT_ASKED = "NO_PEDIDA"
DEFAULT_STATION = "BUSQUEDA"
MAX_REASON_CHARS = 300
MAX_API_TEXT_CHARS = 600
_CONTROL = re.compile(r"[\x00-\x08\x0b-\x1f\x7f]")
_TRUE = {"true", "si", "sí", "yes", "1"}
_FALSE = {"false", "no", "0"}


@dataclass(frozen=True)
class DoubtPolicy:
    low: float = 0.45  # puntuación local de residuo < low: no es residuo
    high: float = 0.80  # >= high: residuo seguro; entre medias: duda
    timeout_s: float = 8.0  # tope de espera a la API (se aplica sobre el de la configuración)

    def __post_init__(self) -> None:
        if not (0.0 <= self.low <= self.high <= 1.0):
            raise ValueError("se exige 0 <= low <= high <= 1")
        if not (math.isfinite(self.timeout_s) and 0.01 <= self.timeout_s <= 30.0):
            raise ValueError("timeout_s debe estar entre 0.01 y 30")


@dataclass(frozen=True)
class Verdict:
    mark: bool | None  # marcar residuo
    category: str | None
    # Se puede seguir. SOLO PUEDE RESTRINGIR: la API puede añadir una parada o lentitud
    # (suelo_seguro=false), nunca levantar la duda de suelo local (floor_doubt).
    keep_moving: bool
    source: str  # "CONJUNTA" | "LOCAL"
    api_state: str  # "OK" | "FALLO" | "SIN_CLAVE" | "NO_PEDIDA"
    api_text: str | None  # informe de la API (motivo, recortado, sin clave)
    reason: str
    dubious: bool = False  # marcar pero pidiendo revisión humana
    api_confidence: float | None = None
    api_detail: str = ""  # código del fallo (TIMEOUT, HTTP_500...) o motivo de no consultar
    latency_ms: float | None = None

    @property
    def decision_label(self) -> str:
        if self.mark is None:
            return "sin decisión"
        if not self.mark:
            return "no marcar"
        return "DUDOSA" if self.dubious else "marcar"

    def api_report(self) -> dict[str, object]:
        """Diccionario para ``IncidentLog.record(api_report=...)``: siempre lleva un texto."""
        text = self.api_text or f"sin informe de la API ({self.api_state}: {self.api_detail or self.reason})"
        return {"estado": self.api_state, "texto": text[:MAX_API_TEXT_CHARS], "decision": self.decision_label}


@dataclass(frozen=True)
class Judgement:
    """Respuesta interpretada de la API. ``None`` en un campo = no vino o no era válido."""

    is_waste: bool
    category: str | None
    floor_safe: bool | None
    reason: str
    confidence: float | None


def _as_bool(value: object) -> bool | None:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        word = value.strip().lower()
        return True if word in _TRUE else False if word in _FALSE else None
    return None


def _as_confidence(value: object) -> float | None:
    """Confianza 0..1. Regla: 0..1 tal cual; un valor entero de 2 a 100 es un porcentaje
    (80 -> 0.8); cualquier otro (1.5, 100.5, 101, negativos, NaN, bool, texto) es inválido
    (None). Así 1.5 nunca se convierte en 0.015."""
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    number = float(value)
    if 0.0 <= number <= 1.0:
        return number
    if number.is_integer() and 2.0 <= number <= 100.0:
        return number / 100.0
    return None


def _objects_in(text: str):
    """Objetos JSON que aparecen en ``text``, aunque haya texto o un bloque ```json alrededor."""
    decoder = json.JSONDecoder()
    index = text.find("{")
    while index != -1:
        try:
            obj, end = decoder.raw_decode(text, index)
        except (ValueError, RecursionError):
            index = text.find("{", index + 1)
            continue
        if isinstance(obj, dict):
            yield obj
        index = text.find("{", end)


def parse_judgement(text: object) -> Judgement | None:
    """Exactamente UN objeto JSON con ``es_residuo`` válido (puede ir dentro de un bloque ```json
    o con texto alrededor). Dos o más objetos con ``es_residuo`` (ambiguo, posible inyección)
    o ninguno -> None. No lanza."""
    if not isinstance(text, str) or not text.strip():
        return None
    candidates = [obj for obj in _objects_in(text) if "es_residuo" in obj]
    if len(candidates) != 1:
        return None
    obj = candidates[0]
    is_waste = _as_bool(obj.get("es_residuo"))
    if is_waste is None:
        return None
    category = obj.get("categoria")
    category = category.strip().lower() if isinstance(category, str) else None
    if category not in WASTE_CLASSES or category == CLEAN_CLASS:
        category = None
    reason = obj.get("motivo")
    reason = _CONTROL.sub(" ", reason).strip()[:MAX_REASON_CHARS] if isinstance(reason, str) else ""
    return Judgement(is_waste, category, _as_bool(obj.get("suelo_seguro")), reason,
                     _as_confidence(obj.get("confianza")))


def residue_score(local: object) -> float | None:
    """Probabilidad local de que haya residuo (0..1), o None si no se puede saber."""
    try:
        return _residue_score(local)
    except Exception:  # noqa: BLE001 - un objeto local roto equivale a "no se puede saber"
        return None


def _residue_score(local: object) -> float | None:
    scores = getattr(local, "scores", None)
    if isinstance(scores, dict) and isinstance(scores.get(CLEAN_CLASS), (int, float)):
        return min(1.0, max(0.0, 1.0 - float(scores[CLEAN_CLASS])))
    confidence = _as_confidence(getattr(local, "confidence", None))
    category = getattr(local, "category", None)
    if confidence is None:
        return None
    if category == CLEAN_CLASS:
        return 1.0 - confidence
    return confidence if category in WASTE_CLASSES or getattr(local, "decision", None) == "INCIDENCIA" else None


def build_prompt(local: object, *, floor_doubt: bool, distance_cm: float | None) -> str:
    category = _known_category(local) or "no disponible"
    confidence = _as_confidence(_safe_attr(local, "confidence"))
    conf_text = f"{confidence:.2f}" if confidence is not None else "desconocida"
    distance_cm = _clean_distance(distance_cm)
    distance = f"- Distancia al frente: {distance_cm:.0f} cm\n" if distance_cm is not None else ""
    floor = "El robot duda de si el suelo de delante es seguro. " if floor_doubt else ""
    return (
        "Eres el segundo criterio de un robot que busca basura en el suelo y la marca para que una "
        "persona la recoja. La foto es la de su cámara. Decide mirando la foto.\n"
        f"- Clase del modelo local: {category} (confianza {conf_text}; puede equivocarse)\n"
        f"- Clases posibles: {', '.join(WASTE_CLASSES)}\n{distance}"
        f"{floor}No des órdenes de movimiento y no identifiques personas.\n"
        "Responde SOLO con un objeto JSON, sin texto alrededor, con estas claves: "
        '"es_residuo" (true/false: ¿hay un residuo en el suelo?), '
        '"categoria" (una de las clases posibles, o null), '
        '"suelo_seguro" (true/false: ¿el suelo que se ve es seguro para avanzar: sin escalón, '
        'hueco, líquido ni cables?), "motivo" (una frase corta) y "confianza" (número de 0 a 1).'
    )


def send_json(request, config: ApiConfig) -> ApiCallResult:
    """Envío por defecto del juez: acepta cualquier texto (el JSON lo interpreta ``parse_judgement``)."""
    return send_report(request, config, accept_any_text=True)


def _clean_distance(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        return None
    return float(value)


def _clean_context(context: object) -> dict:
    """Contexto validado: distance_cm numérico o ausente; now con zona horaria (si no, UTC actual)."""
    raw = context if isinstance(context, dict) else {}
    now = raw.get("now")
    if not isinstance(now, datetime) or now.tzinfo is None or now.utcoffset() is None:
        now = datetime.now(timezone.utc)
    station = raw.get("station_id")
    return {"distance_cm": _clean_distance(raw.get("distance_cm")), "now": now,
            "station_id": station if isinstance(station, str) and station.strip() else DEFAULT_STATION,
            "api_log": raw.get("api_log")}


def _ask_api(local: object, image_path: Path, floor_doubt: bool, context: dict, config: ApiConfig,
             policy: DoubtPolicy, send: Callable) -> tuple[Judgement | None, str, str, float | None, str | None]:
    """(juicio, api_state, detalle, latencia_ms, texto). Nunca lanza ni expone la clave."""
    now = context["now"]
    try:
        built = build_prompt_request(
            image_path, prompt=build_prompt(local, floor_doubt=floor_doubt, distance_cm=context["distance_cm"]),
            station_id=context["station_id"], now=now,
            distance_cm=context["distance_cm"], local_category=_known_category(local))
        if not built.ok or built.request is None:
            return None, API_NOT_ASKED, built.reason, None, None
        limited = replace(config, timeout_s=min(config.timeout_s, policy.timeout_s))
        result = send(built.request, limited)
    except Exception as error:  # noqa: BLE001 - un envío o una petición rotos no deben tumbar la misión
        return None, API_FAILED, f"EXCEPCION_{type(error).__name__}", None, None
    _log(context.get("api_log"), built.request, result, now, limited)
    if getattr(result, "state", None) != STATE_AVAILABLE:
        return None, API_FAILED, str(getattr(result, "reason", "DESCONOCIDO"))[:40], _latency(result), None
    text = redact_text(str(getattr(result, "text", None) or ""), config.api_key, MAX_API_TEXT_CHARS * 2)
    judgement = parse_judgement(text)
    if judgement is None:
        return None, API_FAILED, "RESPUESTA_INVALIDA", _latency(result), text[:MAX_REASON_CHARS] or None
    return judgement, API_OK, "OK", _latency(result), judgement.reason or "la API no dio motivo"


def _latency(result: object) -> float | None:
    value = getattr(result, "latency_ms", None)
    return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else None


def _known_category(local: object) -> str | None:
    category = _safe_attr(local, "category")
    return category if isinstance(category, str) and category in WASTE_CLASSES else None


def _safe_attr(obj: object, name: str) -> object:
    try:
        return getattr(obj, name, None)
    except Exception:  # noqa: BLE001 - una propiedad rota equivale a "sin dato"
        return None


def _log(api_log: object, request: object, result: object, now: datetime, config: ApiConfig) -> None:
    if api_log is None:
        return
    try:
        api_log.record(request, result, now=now, provider=config.provider, model=config.model)
    except Exception:  # noqa: BLE001
        pass  # el registro de la API es auxiliar: su fallo no cambia la decisión


def _waste_category(api_category: str | None, local: object) -> str | None:
    if api_category is not None:
        return api_category
    local_category = _known_category(local)
    return None if local_category == CLEAN_CLASS else local_category


def _decide_joint(judgement: Judgement, local: object, score: float | None, policy: DoubtPolicy,
                  floor_doubt: bool, extra: dict) -> Verdict:
    keep = (not floor_doubt) and judgement.floor_safe is not False  # la API solo puede restringir
    common = dict(keep_moving=keep, source=SOURCE_JOINT, api_state=API_OK, api_text=extra["text"],
                  api_confidence=judgement.confidence, api_detail="OK", latency_ms=extra["latency"])
    if judgement.is_waste:
        return Verdict(mark=True, category=_waste_category(judgement.category, local),
                       reason="ACUERDO_RESIDUO" if (score or 0.0) >= policy.low else "API_RESIDUO", **common)
    if score is not None and score >= policy.high:
        return Verdict(mark=True, category=_waste_category(None, local), dubious=True,
                       reason="DESACUERDO: el local está seguro y la API dice que no es residuo", **common)
    return Verdict(mark=False, category=None, reason="API_NO_RESIDUO", **common)


def _decide_local(local: object, score: float | None, policy: DoubtPolicy, floor_doubt: bool,
                  api_state: str, detail: str, text: str | None, latency: float | None) -> Verdict:
    common = dict(keep_moving=not floor_doubt, source=SOURCE_LOCAL, api_state=api_state, api_text=text,
                  api_detail=detail, latency_ms=latency)
    if score is not None and score < policy.low:
        return Verdict(mark=False, category=None, reason=f"LOCAL_NO_RESIDUO (API {api_state})", **common)
    if score is not None and score >= policy.high:
        return Verdict(mark=True, category=_waste_category(None, local),
                       reason=f"LOCAL_SEGURO (API {api_state})", **common)
    return Verdict(mark=True, category=_waste_category(None, local), dubious=True,
                   reason=f"LOCAL_DUDA marcada para revisión (API {api_state})", **common)


def judge(local: object, *, image_path: Path, floor_doubt: bool = False, context: dict | None = None,
          policy: DoubtPolicy = DoubtPolicy(), api_config: ApiConfig | None = None,
          send: Callable = send_json) -> Verdict:
    """Decide con el modelo local y, si hay API configurada, también con ella. NUNCA lanza.

    ``context``: ``distance_cm`` (opcional; si no es numérico se omite), ``station_id``, ``now``
    (datetime con zona; si falta o es ingenuo se usa la hora UTC actual) y ``api_log`` (un
    ``ApiReportLog``, opcional). ``send(request, config) -> ApiCallResult`` es inyectable para las
    pruebas (sin red); debe devolver el JSON en ``ApiCallResult.text``. La foto se envía a la API
    externa. Ante un fallo interno se decide solo con el local (marcar como DUDOSA).
    """
    try:
        return _judge(local, image_path, floor_doubt, context, policy, api_config, send)
    except Exception as error:  # noqa: BLE001 - el juez es informativo: jamás tumba la misión
        return Verdict(mark=True, category=None, keep_moving=not floor_doubt, source=SOURCE_LOCAL,
                       api_state=API_FAILED, api_text=None, dubious=True,
                       reason=f"LOCAL_DUDA marcada para revisión (error interno {type(error).__name__})",
                       api_detail=f"EXCEPCION_{type(error).__name__}")


def _judge(local: object, image_path: Path, floor_doubt: bool, context: dict | None, policy: DoubtPolicy,
           api_config: ApiConfig | None, send: Callable) -> Verdict:
    ctx = _clean_context(context)
    score = residue_score(local)
    if api_config is None:
        return _decide_local(local, score, policy, floor_doubt, API_NO_KEY, "API no configurada", None, None)
    try:
        path = Path(image_path)
    except TypeError:
        return _decide_local(local, score, policy, floor_doubt, API_NOT_ASKED, "RUTA_FOTO_INVALIDA", None, None)
    judgement, state, detail, latency, text = _ask_api(local, path, floor_doubt, ctx,
                                                       api_config, policy, send)
    if judgement is None:
        return _decide_local(local, score, policy, floor_doubt, state, detail, text, latency)
    return _decide_joint(judgement, local, score, policy, floor_doubt, {"text": text, "latency": latency})
