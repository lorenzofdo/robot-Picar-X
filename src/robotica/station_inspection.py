"""Inspección en la bahía con varias fotos y decisión por votación conservadora.

El robot ya está detenido. Se toman N fotos (1 a 5, 3 por defecto), cada una se
clasifica con el modelo local y la decisión final es OK solo si TODAS las fotos
válidas dan ``sin_residuo`` con confianza suficiente y no falló ninguna foto. Un
solo indicio de residuo, una foto incierta o fallida o menos de 2 fotos válidas
(con 1 sola foto pedida basta 1) dan INCIDENCIA: el error grave es el falso OK.
Si ninguna foto ve residuo y alguna salió oscura, el motivo es ``IMAGEN_OSCURA``.

Pura e inyectable (captura, clasificador, espera, reloj, registro y preparación
del informe se pasan por parámetro). Nunca lanza: cualquier fallo es INCIDENCIA
con un motivo. No mueve el robot y no hace red: preparar el informe externo solo
construye la consulta, no la envía. El resultado ``StationInspection`` expone
``decision, category, confidence, latency_ms, reason`` igual que un
``LocalInferenceResult``, así que la misión puede usarlo en su lugar.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

from robotica.local_inference import REASON_FLOOR_REFERENCE_INVALID
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES

DECISION_OK = "OK"
DECISION_INCIDENCIA = "INCIDENCIA"

REASON_ALL_CLEAN = "ALL_CLEAN"
REASON_WASTE_DETECTED = "WASTE_DETECTED"
REASON_UNCERTAIN = "UNCERTAIN"
REASON_DISAGREEMENT = "DISAGREEMENT"
REASON_CAPTURE_FAILED = "CAPTURE_FAILED"
REASON_MODEL_ERROR = "MODEL_ERROR"
REASON_INSUFFICIENT_PHOTOS = "INSUFFICIENT_PHOTOS"
REASON_INVALID_CONFIG = "INVALID_CONFIG"
REASON_INSPECTION_ERROR = "INSPECTION_ERROR"
REASON_IMAGE_DARK = "IMAGEN_OSCURA"

KIND_CLEAN = "clean"
KIND_WASTE = "waste"
KIND_UNCERTAIN = "uncertain"
KIND_CAPTURE_FAILED = "capture_failed"
KIND_ERROR = "error"
_VALID_KINDS = frozenset({KIND_CLEAN, KIND_WASTE, KIND_UNCERTAIN})

DEFAULT_PHOTOS = 3
MIN_PHOTOS = 1
MAX_PHOTOS = 5
MIN_VALID_PHOTOS = 2
DEFAULT_PAUSE_S = 0.3
MAX_PAUSE_S = 5.0
DEFAULT_MIN_CONFIDENCE = 0.7
MAX_CAUSE_CHARS = 80

_LEGACY_OK = "ok"
_CLASSIFIER_FAILURE_REASONS = frozenset({
    "MODEL_ERROR", "TIMEOUT", "IMAGE_INVALID", "LABELS_INVALID", "MODEL_MISSING", REASON_IMAGE_DARK,
    REASON_FLOOR_REFERENCE_INVALID,
})


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


def _number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


@dataclass(frozen=True)
class PhotoVote:
    """Resultado de una foto: ``kind`` es clean/waste/uncertain/capture_failed/error."""

    index: int
    kind: str
    category: str | None
    confidence: float
    reason: str
    path: str | None
    latency_ms: float = 0.0
    can_report_ok: bool = False
    model_sha256: str | None = None

    @property
    def is_valid(self) -> bool:
        return self.kind in _VALID_KINDS

    def to_dict(self) -> dict[str, Any]:
        return {"index": self.index, "kind": self.kind, "category": self.category,
                "confidence": self.confidence, "reason": self.reason, "path": self.path,
                "latency_ms": self.latency_ms, "can_report_ok": self.can_report_ok}


@dataclass(frozen=True)
class StationInspection:
    decision: str
    category: str | None
    confidence: float
    latency_ms: float  # suma de las latencias de inferencia de cada foto
    reason: str
    can_report_ok: bool
    votes: tuple[PhotoVote, ...] = ()
    photos: tuple[str, ...] = ()
    photo: str | None = None  # foto más representativa
    station_id: str | None = None
    elapsed_ms: float = 0.0  # tiempo total de la inspección (capturas, pausas, inferencias)
    photos_requested: int = DEFAULT_PHOTOS
    model_sha256: str | None = None
    incident_logged: bool | None = None  # None: no se intentó registrar
    incident_id: str | None = None
    incident_error: str | None = None
    report_prepared: bool | None = None  # None: no se intentó preparar
    report_reason: str | None = None
    report_request: Any = field(default=None, repr=False, compare=False)  # no se serializa (lleva la imagen)
    # Una solicitud por cada foto con archivo, con la decisión local de ESA foto y su
    # photo_index; la misión las envía en serie (una llamada a la API por foto).
    report_requests: tuple[Any, ...] = field(default=(), repr=False, compare=False)
    # Fotos con archivo que no se pudieron preparar para la API, con su motivo ("foto N: motivo").
    report_problems: tuple[str, ...] = ()

    @property
    def photo_latencies_ms(self) -> tuple[float, ...]:
        return tuple(vote.latency_ms for vote in self.votes)

    def to_dict(self) -> dict[str, Any]:
        request = self.report_request
        return {
            "decision": self.decision, "category": self.category, "confidence": self.confidence,
            "latency_ms": self.latency_ms, "photo_latencies_ms": list(self.photo_latencies_ms),
            "elapsed_ms": self.elapsed_ms, "reason": self.reason, "can_report_ok": self.can_report_ok,
            "votes": [vote.to_dict() for vote in self.votes], "photos": list(self.photos),
            "photo": self.photo, "station_id": self.station_id,
            "photos_requested": self.photos_requested, "model_sha256": self.model_sha256,
            "incident_logged": self.incident_logged, "incident_id": self.incident_id,
            "incident_error": self.incident_error, "report_prepared": self.report_prepared,
            "report_reason": self.report_reason,
            "report_image_sha256": getattr(request, "image_sha256", None),
            "report_photo_indexes": [getattr(r, "photo_index", None) for r in self.report_requests],
            "report_problems": list(self.report_problems),
        }


# --- una foto -----------------------------------------------------------------

def _failed_vote(index: int, kind: str, reason: str, path: str | None) -> PhotoVote:
    return PhotoVote(index, kind, None, 0.0, reason, path)


def _vote_from_result(index: int, path: str, result: object, min_confidence: float) -> PhotoVote:
    decision = getattr(result, "decision", None)
    reason = str(getattr(result, "reason", "") or "") or "UNKNOWN"
    confidence = _number(getattr(result, "confidence", None))
    latency = _number(getattr(result, "latency_ms", None)) or 0.0
    category = getattr(result, "category", None)
    category = category if isinstance(category, str) and category else None
    can_ok = getattr(result, "can_report_ok", False) is True
    sha = getattr(result, "model_sha256", None)
    sha = sha if isinstance(sha, str) else None

    def vote(kind: str, cat: str | None, conf: float) -> PhotoVote:
        return PhotoVote(index, kind, cat, conf, reason, path, latency, can_ok, sha)

    if decision not in (DECISION_OK, DECISION_INCIDENCIA) or confidence is None \
            or not 0.0 <= confidence <= 1.0 or reason.split(":", 1)[0] in _CLASSIFIER_FAILURE_REASONS:
        return vote(KIND_ERROR, None, 0.0)
    if category is not None and category not in WASTE_CLASSES:
        return vote(KIND_ERROR, None, 0.0)
    if confidence < min_confidence or reason == "LOW_CONFIDENCE":
        return vote(KIND_UNCERTAIN, category, confidence)
    if decision == DECISION_OK:
        if category not in (None, CLEAN_CLASS):
            return vote(KIND_ERROR, None, 0.0)  # incoherente: OK con clase de residuo
        return vote(KIND_CLEAN, category or CLEAN_CLASS, confidence)
    if category == CLEAN_CLASS:
        return vote(KIND_ERROR, None, 0.0)  # incoherente: INCIDENCIA con sin_residuo
    return vote(KIND_WASTE, category, confidence)  # category None: modelo antiguo ok/incidencia


def _capture_once(capture: Callable[[], Any]) -> tuple[Any, str | None]:
    """(foto, None) o (None, motivo del fallo)."""
    try:
        photo = capture()
    except Exception as error:
        return None, f"CAPTURE_ERROR:{_cause(error)}"
    if photo is None:
        return None, REASON_CAPTURE_FAILED
    return photo, None


def _take_photo(index: int, capture: Callable[[], Any], classify: Callable[[Any], Any],
                min_confidence: float) -> PhotoVote:
    photo, failure = _capture_once(capture)
    if failure is not None:
        photo, failure = _capture_once(capture)  # un reintento: un fallo suelto de la cámara no vale como «sin foto»
    if failure is not None:
        return _failed_vote(index, KIND_CAPTURE_FAILED, failure, None)
    path = str(photo)
    try:
        result = classify(photo if isinstance(photo, Path) else Path(path))
    except Exception as error:
        return _failed_vote(index, KIND_ERROR, f"MODEL_ERROR:{type(error).__name__}", path)
    return _vote_from_result(index, path, result, min_confidence)


def _cause(error: BaseException) -> str:
    """«Tipo: mensaje» con el mensaje acortado (sin saltos de línea) para el motivo."""
    message = " ".join(str(error).split())[:MAX_CAUSE_CHARS]
    return f"{type(error).__name__}: {message}" if message else type(error).__name__


# --- votación -------------------------------------------------------------------

def _mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def _winning_category(wastes: list[PhotoVote]) -> str | None:
    """Clase de residuo más votada; desempate por confianza media, luego por orden de clases."""
    categories = {vote.category for vote in wastes}
    if not categories:
        return None

    def rank(category: str | None) -> tuple[int, float, int]:
        group = [v.confidence for v in wastes if v.category == category]
        order = WASTE_CLASSES.index(category) if category in WASTE_CLASSES else len(WASTE_CLASSES)
        return (len(group), _mean(group), -order)

    return max(categories, key=rank)


def _representative(votes: tuple[PhotoVote, ...], decision: str, category: str | None) -> PhotoVote | None:
    with_photo = [v for v in votes if v.path is not None]
    if not with_photo:
        return None
    if decision == DECISION_OK:
        return max(with_photo, key=lambda v: v.confidence)
    wastes = [v for v in with_photo if v.kind == KIND_WASTE and v.category == category]
    if wastes:
        return max(wastes, key=lambda v: v.confidence)
    problem = [v for v in with_photo if v.kind != KIND_CLEAN]
    return (problem or with_photo)[0]


def _aggregate(votes: tuple[PhotoVote, ...], required_valid: int) -> tuple[str, str, str | None, float]:
    """(decisión, motivo, categoría, confianza) con criterio conservador."""
    valid = [v for v in votes if v.is_valid]
    wastes = [v for v in valid if v.kind == KIND_WASTE]
    cleans = [v for v in valid if v.kind == KIND_CLEAN]
    category = _winning_category(wastes)
    winners = [v.confidence for v in wastes if v.category == category]
    if not wastes and any(v.reason == REASON_IMAGE_DARK for v in votes):
        # A oscuras la causa es la luz, no el modelo: motivo claro para el panel.
        return DECISION_INCIDENCIA, REASON_IMAGE_DARK, None, _mean([v.confidence for v in valid])
    if not wastes and any(v.reason.split(":", 1)[0] == REASON_FLOOR_REFERENCE_INVALID for v in votes):
        return DECISION_INCIDENCIA, REASON_FLOOR_REFERENCE_INVALID, None, 0.0
    if len(valid) < required_valid:
        reason, confidence = REASON_INSUFFICIENT_PHOTOS, _mean(winners)
    elif wastes:
        reason = REASON_DISAGREEMENT if cleans else REASON_WASTE_DETECTED
        confidence = _mean(winners)
    elif any(v.kind == KIND_UNCERTAIN for v in valid):
        reason, category, confidence = REASON_UNCERTAIN, None, _mean([v.confidence for v in valid])
    elif any(v.kind == KIND_CAPTURE_FAILED for v in votes):
        failed = next(v for v in votes if v.kind == KIND_CAPTURE_FAILED)
        reason, category, confidence = failed.reason, None, _mean([v.confidence for v in valid])
    elif any(v.kind == KIND_ERROR for v in votes):
        reason, category, confidence = REASON_MODEL_ERROR, None, _mean([v.confidence for v in valid])
    elif not all(v.can_report_ok for v in cleans):
        reason, category, confidence = REASON_MODEL_ERROR, None, 0.0  # un OK sin clase "limpio" no vale
    else:
        return DECISION_OK, REASON_ALL_CLEAN, CLEAN_CLASS, _mean([v.confidence for v in cleans])
    if reason == REASON_INSUFFICIENT_PHOTOS and not wastes:
        category = None
    return DECISION_INCIDENCIA, reason, category, confidence


# --- efectos secundarios (no cambian la decisión) -----------------------------

def _safe_now(clock: Callable[[], datetime]) -> datetime:
    try:
        value = clock()
        if isinstance(value, datetime) and value.tzinfo is not None:
            return value
    except Exception:
        pass
    return _utc_now()


def _record_incident(log_incident: Callable[..., Any], inspection: StationInspection,
                     now: datetime) -> dict[str, Any]:
    try:
        outcome = log_incident(
            decision=inspection.decision, confidence=min(1.0, max(0.0, inspection.confidence)),
            reason=inspection.reason, station_id=inspection.station_id, now=now,
            category=inspection.category, photo=inspection.photo, model_sha256=inspection.model_sha256,
        )
    except Exception as error:
        return {"incident_logged": False, "incident_error": f"{type(error).__name__}: {error}"[:200]}
    if getattr(outcome, "ok", False) is True:
        incident = getattr(outcome, "incident", None)
        return {"incident_logged": True, "incident_id": getattr(incident, "incident_id", None)}
    return {"incident_logged": False, "incident_error": str(getattr(outcome, "reason", "REJECTED"))[:200]}


def _prepare_report(prepare_report: Callable[..., Any], inspection: StationInspection,
                    distance_obs: Any, now: datetime) -> dict[str, Any]:
    if inspection.photo is None:
        return {"report_prepared": False, "report_reason": "NO_PHOTO"}
    try:
        outcome = prepare_report(
            inspection.photo, distance=distance_obs, local_decision=inspection.decision,
            local_confidence=min(1.0, max(0.0, inspection.confidence)),
            local_category=inspection.category, station_id=inspection.station_id, now=now,
            local_reason=inspection.reason,
        )
    except Exception as error:
        return {"report_prepared": False, "report_reason": f"{type(error).__name__}: {error}"[:200]}
    ok = getattr(outcome, "ok", False) is True
    return {"report_prepared": ok, "report_reason": str(getattr(outcome, "reason", "")) or None,
            "report_request": getattr(outcome, "request", None) if ok else None}


def _vote_decision(vote: PhotoVote) -> tuple[str, str | None, float]:
    """Decisión local de UNA foto: OK solo si esa foto salió limpia; si no, INCIDENCIA."""
    confidence = min(1.0, max(0.0, vote.confidence))
    if vote.kind == KIND_CLEAN:
        return DECISION_OK, vote.category, confidence
    if vote.kind in (KIND_WASTE, KIND_UNCERTAIN):
        return DECISION_INCIDENCIA, vote.category, confidence
    return DECISION_INCIDENCIA, None, 0.0


def _prepare_photo_reports(prepare_report: Callable[..., Any], inspection: StationInspection,
                           distance_obs: Any, now: datetime) -> dict[str, Any]:
    """Una solicitud por foto con archivo; una foto que no se pueda preparar se omite (y se anota el motivo)."""
    requests: list[Any] = []
    problems: list[str] = []
    for vote in inspection.votes:
        if vote.path is None:
            continue
        decision, category, confidence = _vote_decision(vote)
        try:
            outcome = prepare_report(
                vote.path, distance=distance_obs, local_decision=decision, local_confidence=confidence,
                local_category=category, station_id=inspection.station_id, now=now, photo_index=vote.index,
                local_reason=vote.reason,
            )
        except Exception as error:
            problems.append(f"foto {vote.index}: {type(error).__name__}: {error}"[:200])
            continue
        request = getattr(outcome, "request", None)
        if getattr(outcome, "ok", False) is True and request is not None:
            requests.append(request)
        else:
            reason = str(getattr(outcome, "reason", "") or "") or "SIN_SOLICITUD"
            problems.append(f"foto {vote.index}: {reason}"[:200])
    return {"report_requests": tuple(requests), "report_problems": tuple(problems)}


# --- API pública ------------------------------------------------------------------

def _clamp_photos(photos: object) -> int:
    if isinstance(photos, bool) or not isinstance(photos, int):
        return DEFAULT_PHOTOS
    return max(MIN_PHOTOS, min(MAX_PHOTOS, photos))


def _clean_pause(pause_s: object) -> float:
    value = _number(pause_s)
    return DEFAULT_PAUSE_S if value is None else max(0.0, min(MAX_PAUSE_S, value))


def _failure(reason: str, station_id: str | None, photos: int, elapsed_ms: float = 0.0) -> StationInspection:
    return StationInspection(DECISION_INCIDENCIA, None, 0.0, 0.0, reason, False, station_id=station_id,
                             photos_requested=photos, elapsed_ms=elapsed_ms)


def inspect_station(
    *,
    capture: Callable[[], Any],
    classify: Callable[[Any], Any],
    photos: int = DEFAULT_PHOTOS,
    pause_s: float = DEFAULT_PAUSE_S,
    wait: Callable[[float], None] = time.sleep,
    min_confidence: float = DEFAULT_MIN_CONFIDENCE,
    clock: Callable[[], datetime] = _utc_now,
    log_incident: Callable[..., Any] | None = None,
    prepare_report: Callable[..., Any] | None = None,
    station_id: str,
    distance_obs: Any = None,
) -> StationInspection:
    """Toma varias fotos con el robot detenido y decide por votación. Nunca lanza.

    ``capture()`` devuelve la ruta de la foto o None; ``classify(ruta)`` devuelve un
    objeto tipo ``LocalInferenceResult``. ``photos`` se limita a 1-5 (3 si no es un
    entero). Con INCIDENCIA y ``log_incident`` (misma firma que ``IncidentLog.record``)
    se anota la incidencia con la foto más representativa. ``prepare_report`` se
    llama como ``prepare_report(foto, distance=, local_decision=, local_confidence=,
    local_category=, station_id=, now=)`` y devuelve algo con ``ok/reason/request``
    (p. ej. ``build_report_request`` con ``functools.partial``); no se envía nada.
    Además se llama una vez por cada foto con archivo, con la decisión de esa foto y
    ``photo_index=``, y esas solicitudes quedan en ``report_requests``.
    Los errores de registro o de preparación quedan en el resultado y no cambian la decisión.
    """
    requested = _clamp_photos(photos)
    try:
        return _inspect(capture, classify, requested, _clean_pause(pause_s), wait, min_confidence,
                        clock, log_incident, prepare_report, station_id, distance_obs)
    except Exception as error:  # red de seguridad: jamás propagar
        return _failure(f"{REASON_INSPECTION_ERROR}:{type(error).__name__}",
                        station_id if isinstance(station_id, str) else None, requested)


def _inspect(capture, classify, requested, pause_s, wait, min_confidence, clock,
             log_incident, prepare_report, station_id, distance_obs) -> StationInspection:
    start = _safe_now(clock)
    threshold = _number(min_confidence)
    if threshold is None or not 0.0 < threshold <= 1.0 or not callable(capture) or not callable(classify):
        return _failure(REASON_INVALID_CONFIG, station_id, requested)
    votes: list[PhotoVote] = []
    for index in range(requested):
        if index > 0 and pause_s > 0:
            try:
                wait(pause_s)
            except Exception:
                pass  # la pausa es solo para variar el encuadre
        votes.append(_take_photo(index, capture, classify, threshold))
    ordered = tuple(votes)
    decision, reason, category, confidence = _aggregate(ordered, min(MIN_VALID_PHOTOS, requested))
    best = _representative(ordered, decision, category)
    valid = [v for v in ordered if v.is_valid]
    end = _safe_now(clock)
    elapsed_ms = max(0.0, (end - start).total_seconds() * 1000.0)
    inspection = StationInspection(
        decision=decision, category=category, confidence=confidence,
        latency_ms=sum(v.latency_ms for v in ordered), reason=reason,
        can_report_ok=bool(valid) and all(v.can_report_ok for v in valid),
        votes=ordered, photos=tuple(v.path for v in ordered if v.path is not None),
        photo=best.path if best else None, station_id=station_id, elapsed_ms=elapsed_ms,
        photos_requested=requested, model_sha256=best.model_sha256 if best else None,
    )
    extras: dict[str, Any] = {}
    if decision == DECISION_INCIDENCIA and log_incident is not None:
        extras.update(_record_incident(log_incident, inspection, end))
    if prepare_report is not None:
        extras.update(_prepare_report(prepare_report, inspection, distance_obs, end))
        extras.update(_prepare_photo_reports(prepare_report, inspection, distance_obs, end))
    return _with(inspection, extras)


def _with(inspection: StationInspection, extras: dict[str, Any]) -> StationInspection:
    if not extras:
        return inspection
    from dataclasses import replace
    return replace(inspection, **extras)
