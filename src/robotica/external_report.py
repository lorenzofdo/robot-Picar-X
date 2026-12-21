"""Prepara la consulta multimodal del informe externo de residuos y valida su respuesta.

Construye la solicitud que exige el reto (imagen de la cámara y texto con la
distancia medida y el estado local) y comprueba que la respuesta contiene los
campos ``observacion``, ``riesgo`` y ``recomendacion``. No envía nada, no abre
conexiones, no lee credenciales y no elige proveedor: el cliente que haga la
llamada HTTPS queda pendiente de la decisión de privacidad del equipo.

Misión: inspección ambiental de residuos. Solo incluye los datos que permite la
arquitectura: imagen validada, distancia del ultrasonido frontal, estado de la
misión, decisión local con su confianza y, si existe, la clase de residuo del
modelo local (``waste_classes``), estación y hora. El informe es solo informativo: nunca autoriza ni ordena
movimiento, y la máquina de estados no lo lee.

Si se pasa ``local_reason`` (motivo local de la foto: ``LOW_CONFIDENCE``,
``UNCERTAIN``, ``IMAGEN_OSCURA``...), el prompt lo incluye y, salvo que sea un
motivo de clasificación segura (``RELIABLE_LOCAL_REASONS``), avisa de que la
clase del modelo local NO ES FIABLE para que el modelo externo no la tome por cierta.
"""

from __future__ import annotations

import base64
import hashlib
import json
import math
from dataclasses import dataclass
from datetime import datetime, timedelta
from os import PathLike
from pathlib import Path

from robotica.camera_validation import validate_camera_image
from robotica.contracts import ObservationQuality, SensorObservation
from robotica.sensor_ids import ULTRASONIC_FRONT
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES

LOCAL_DECISIONS = frozenset({"OK", "INCIDENCIA"})
# Propuesta del equipo: el reto exige el campo ``riesgo`` pero no fija sus valores.
RISK_LEVELS = ("bajo", "medio", "alto", "desconocido")
REPORT_FIELDS = ("observacion", "riesgo", "recomendacion")
DISTANCE_UNIT = "cm"
DEFAULT_MAX_IMAGE_BYTES = 5 * 1024 * 1024
MAX_FIELD_CHARS = 600
MAX_LABEL_CHARS = 32
MAX_PHOTO_NAME_CHARS = 120
# Motivos locales con clasificación segura; cualquier otro marca la clase como no fiable.
# SUELO_COMO_REFERENCIA: OK porque la foto coincide con la referencia de bahía limpia (fiable).
# DISTINTO_DEL_SUELO no está: la decisión es fiable pero la CLASE es orientativa del modelo.
RELIABLE_LOCAL_REASONS = frozenset({"CLASSIFIED", "WASTE_DETECTED", "ALL_CLEAN", "SUELO_COMO_REFERENCIA"})
LOCAL_REASON_TEXT = {
    "CLASSIFIED": "clasificación con confianza suficiente",
    "WASTE_DETECTED": "residuo detectado con confianza suficiente",
    "ALL_CLEAN": "todas las fotos limpias con confianza suficiente",
    "SUELO_COMO_REFERENCIA": "el suelo se ve como en la referencia de bahía limpia",
    "DISTINTO_DEL_SUELO": "hay algo distinto del suelo de referencia; la clase es orientativa",
    "LOW_CONFIDENCE": "incierto: confianza por debajo del umbral",
    "UNCERTAIN": "incierto: ninguna foto con confianza suficiente",
    "IMAGEN_OSCURA": "foto demasiado oscura (falta luz)",
    "DISAGREEMENT": "las fotos de la estación no coinciden",
    "INSUFFICIENT_PHOTOS": "no hay suficientes fotos válidas",
    "MODEL_ERROR": "error del modelo local",
    "TIMEOUT": "tiempo de inferencia agotado",
    "IMAGE_INVALID": "imagen inválida",
    "LABELS_INVALID": "etiquetas del modelo inválidas",
    "MODEL_MISSING": "modelo local ausente",
    "MODEL_HASH_MISMATCH": "el modelo local no coincide con sus metadatos",
}


@dataclass(frozen=True)
class ExternalReportRequest:
    """Solicitud lista para un futuro cliente HTTPS; no contiene credenciales."""

    prompt: str
    image_base64: str
    media_type: str
    image_sha256: str
    image_size_bytes: int
    station_id: str
    distance_cm: float
    distance_observed_at: datetime
    created_at: datetime
    local_category: str | None = None
    # Posición de la foto en la inspección (None si no se indicó) y solo el nombre del
    # archivo, nunca la ruta completa: van al registro de la API.
    photo_index: int | None = None
    photo_name: str | None = None
    local_reason: str | None = None  # código del motivo local (sin detalle), si se indicó

    def log_record(self) -> dict[str, object]:
        """Datos para registrar la solicitud sin la imagen: solo su huella SHA-256."""
        return {
            "created_at": self.created_at.isoformat(),
            "station_id": self.station_id,
            "distance_cm": self.distance_cm,
            "local_category": self.local_category,
            "local_reason": self.local_reason,
            "distance_observed_at": self.distance_observed_at.isoformat(),
            "image_sha256": self.image_sha256,
            "image_size_bytes": self.image_size_bytes,
            "media_type": self.media_type,
            "prompt": self.prompt,
        }


@dataclass(frozen=True)
class RequestBuildResult:
    """``request`` existe solo si ``ok``; si no, ``reason`` explica por qué no se envía."""

    ok: bool
    reason: str
    request: ExternalReportRequest | None = None


@dataclass(frozen=True)
class ExternalReport:
    """Informe estructurado devuelto por el modelo externo; solo se muestra."""

    observacion: str
    riesgo: str
    recomendacion: str


@dataclass(frozen=True)
class ReportParseResult:
    """``report`` existe solo si ``ok``; una respuesta inválida no se muestra como informe."""

    ok: bool
    reason: str
    report: ExternalReport | None = None


def _require_aware(name: str, value: object) -> datetime:
    if not isinstance(value, datetime) or value.tzinfo is None or value.utcoffset() is None:
        raise ValueError(f"{name} debe ser un datetime con zona horaria")
    return value


def _fail(reason: str) -> RequestBuildResult:
    return RequestBuildResult(ok=False, reason=reason)


def _clean_label(value: object) -> str | None:
    if not isinstance(value, str):
        return None
    text = value.strip()
    if not text or len(text) > MAX_LABEL_CHARS or not text.isprintable():
        return None
    return text


def _valid_confidence(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) and 0.0 <= number <= 1.0 else None


_INVALID_REASON = object()


def _clean_reason(value: object) -> str | None | object:
    """Código del motivo local (``MODEL_ERROR:...`` -> ``MODEL_ERROR``), None o ``_INVALID_REASON``."""
    if value is None:
        return None
    if not isinstance(value, str):
        return _INVALID_REASON
    code = _clean_label(value.split(":", 1)[0])
    return code.upper() if code is not None else _INVALID_REASON


def _reason_lines(reason: str | None) -> str:
    if reason is None:
        return ""
    text = LOCAL_REASON_TEXT.get(reason, "motivo no reconocido")
    line = f"- Motivo de la decisión local: {reason} ({text})\n"
    if reason not in RELIABLE_LOCAL_REASONS:
        line += ("- AVISO: la clase local NO ES FIABLE en esta foto (ni su confianza): "
                 "no la tomes como cierta y juzga solo por la imagen.\n")
    return line


def _prompt(*, station_id: str, distance_cm: float, distance_at: datetime, mission_state: str,
            local_decision: str, confidence: float, category: str | None, reason: str | None = None) -> str:
    niveles = ", ".join(f'"{nivel}"' for nivel in RISK_LEVELS)
    clase = category if category is not None else "no disponible"
    return (
        "Eres un asistente que redacta un informe de inspección ambiental de residuos. "
        "Un robot detenido en una bahía de inspección ha tomado una foto del suelo que tiene "
        "delante; una persona revisará el informe y, si hay un residuo, lo retirará. "
        "Datos medidos:\n"
        f"- Estación: {station_id}\n"
        f"- Distancia medida por el ultrasonido frontal: {distance_cm:.1f} cm "
        f"(medida a las {distance_at.isoformat()})\n"
        f"- Estado de la misión: {mission_state}\n"
        f"- Decisión del modelo local: {local_decision} (confianza {confidence:.2f})\n"
        f"- Clase de residuo del modelo local: {clase} "
        f"(posibles: {', '.join(WASTE_CLASSES)})\n"
        f"{_reason_lines(reason)}\n"
        "El modelo local puede equivocarse: di si la foto confirma o contradice su clase. "
        "Describe solo lo que se ve en la foto y en estos datos; si no se puede saber, dilo. "
        "No des órdenes de movimiento ni de recogida al robot y no identifiques personas.\n"
        "Responde únicamente con un objeto JSON con exactamente estas claves de texto: "
        '"observacion" (qué residuo o superficie se ve), '
        f'"riesgo" (uno de {niveles}, según lo urgente que sea retirarlo) y '
        '"recomendacion" (qué debería hacer la persona que revise la zona).'
    )


def _read_photo(image_path: str | PathLike[str], max_image_bytes: int) -> tuple[bytes | None, str]:
    """(bytes de la foto, "") o (None, motivo) si no es válida o no se puede leer."""
    check = validate_camera_image(image_path, max_bytes=max_image_bytes)
    if not check.ok:
        return None, f"foto no válida: {check.reason}"
    try:
        data = Path(image_path).read_bytes()
    except OSError as error:
        return None, f"no se pudo leer la foto: {type(error).__name__}"
    if len(data) != check.size_bytes:
        return None, "la foto cambió después de validarla"
    return data, ""


def build_prompt_request(
    image_path: str | PathLike[str],
    *,
    prompt: str,
    station_id: str,
    now: datetime,
    distance_cm: float | None = None,
    local_category: str | None = None,
    max_image_bytes: int = DEFAULT_MAX_IMAGE_BYTES,
) -> RequestBuildResult:
    """Solicitud con un prompt propio (p. ej. el juez de dudas) y la misma foto validada.

    No exige una observación de distancia: sin ella ``distance_cm`` queda en 0.0
    ("no medida"). Una foto inválida o un dato incompleto devuelven ``ok=False``.
    """
    _require_aware("now", now)
    station = _clean_label(station_id)
    if station is None:
        return _fail("falta un identificador de estación válido")
    if not isinstance(prompt, str) or not prompt.strip():
        return _fail("falta el prompt")
    if local_category is not None and local_category not in WASTE_CLASSES:
        return _fail("la clase local no es una de las clases de residuos")
    measured = float(distance_cm) if (isinstance(distance_cm, (int, float)) and not isinstance(distance_cm, bool)
                                      and math.isfinite(distance_cm) and distance_cm > 0) else 0.0
    data, problem = _read_photo(image_path, max_image_bytes)
    if data is None:
        return _fail(problem)
    return RequestBuildResult(ok=True, reason="ok", request=ExternalReportRequest(
        prompt=prompt, image_base64=base64.b64encode(data).decode("ascii"), media_type="image/jpeg",
        image_sha256=hashlib.sha256(data).hexdigest(), image_size_bytes=len(data), station_id=station,
        distance_cm=measured, distance_observed_at=now, created_at=now, local_category=local_category))


def build_report_request(
    image_path: str | PathLike[str],
    *,
    distance: SensorObservation,
    mission_state: str,
    local_decision: str,
    local_confidence: float,
    station_id: str,
    now: datetime,
    max_distance_age: timedelta,
    max_image_bytes: int = DEFAULT_MAX_IMAGE_BYTES,
    local_category: str | None = None,
    photo_index: int | None = None,
    local_reason: str | None = None,
) -> RequestBuildResult:
    """Prepara la consulta externa o explica por qué no debe enviarse.

    Una foto inválida, una distancia que no sea del ultrasonido frontal en
    centímetros, no válida o caducada, o un estado local incompleto devuelven
    ``ok=False`` y no producen solicitud. ``local_category`` es la clase
    ganadora del modelo local (una de ``WASTE_CLASSES``) o None; con decisión
    OK solo puede ser None o ``sin_residuo``. ``photo_index`` (posición de la foto
    en la inspección) y el nombre del archivo solo se anotan para el registro; no
    van al prompt. ``local_reason`` (motivo local de esa foto o de la estación) va
    al prompt y al registro; un motivo que no sea de clasificación segura marca
    la clase local como no fiable. Una configuración inválida (hora sin
    zona horaria, antigüedad máxima no positiva o tamaño máximo no positivo)
    lanza ValueError.
    """
    _require_aware("now", now)
    if not isinstance(max_distance_age, timedelta) or max_distance_age <= timedelta(0):
        raise ValueError("max_distance_age debe ser un timedelta positivo")

    if not isinstance(distance, SensorObservation):
        return _fail("falta la observación de distancia")
    if distance.sensor_id != ULTRASONIC_FRONT:
        return _fail(f"la distancia debe venir de {ULTRASONIC_FRONT}")
    if distance.unit != DISTANCE_UNIT:
        return _fail(f"la distancia debe estar en {DISTANCE_UNIT}")
    if distance.quality is not ObservationQuality.VALID:
        return _fail("la distancia no es una medida válida")
    if not distance.is_fresh(max_age=max_distance_age, now=now):
        return _fail("la distancia está caducada o tiene una hora futura")
    if distance.value <= 0:
        return _fail("la distancia debe ser mayor que 0")

    if not isinstance(local_decision, str) or local_decision not in LOCAL_DECISIONS:
        return _fail("la decisión local debe ser OK o INCIDENCIA")
    confidence = _valid_confidence(local_confidence)
    if confidence is None:
        return _fail("la confianza local debe estar entre 0 y 1")
    if local_category is not None and (not isinstance(local_category, str)
                                       or local_category not in WASTE_CLASSES):
        return _fail("la clase local no es una de las clases de residuos")
    if local_decision == "OK" and local_category not in (None, CLEAN_CLASS):
        return _fail("una decisión OK no puede venir con una clase de residuo")
    reason = _clean_reason(local_reason)
    if reason is _INVALID_REASON:
        return _fail("el motivo local no es válido")
    state = _clean_label(mission_state)
    if state is None:
        return _fail("falta el estado de la misión")
    station = _clean_label(station_id)
    if station is None:
        return _fail("falta un identificador de estación válido")

    data, problem = _read_photo(image_path, max_image_bytes)
    if data is None:
        return _fail(problem)

    distance_cm = float(distance.value)
    request = ExternalReportRequest(
        prompt=_prompt(station_id=station, distance_cm=distance_cm, distance_at=distance.observed_at,
                       mission_state=state, local_decision=local_decision, confidence=confidence,
                       category=local_category, reason=reason),
        image_base64=base64.b64encode(data).decode("ascii"),
        media_type="image/jpeg",
        image_sha256=hashlib.sha256(data).hexdigest(),
        image_size_bytes=len(data),
        station_id=station,
        distance_cm=distance_cm,
        distance_observed_at=distance.observed_at,
        created_at=now,
        local_category=local_category,
        photo_index=photo_index if isinstance(photo_index, int) and not isinstance(photo_index, bool) else None,
        photo_name=photo_basename(image_path),
        local_reason=reason,
    )
    return RequestBuildResult(ok=True, reason="ok", request=request)


def photo_basename(path: object) -> str | None:
    """Solo el nombre del archivo (sin carpetas, con / o \\), imprimible y acotado."""
    if path is None:
        return None
    name = str(path).replace("\\", "/").rsplit("/", 1)[-1]
    name = "".join(ch for ch in name if ch.isprintable())[:MAX_PHOTO_NAME_CHARS]
    return name or None


def _strip_code_fence(text: str) -> str:
    stripped = text.strip()
    if stripped.startswith("```") and stripped.endswith("```") and len(stripped) >= 6:
        body = stripped[3:-3]
        first_line, _, rest = body.partition("\n")
        return (rest if first_line.strip().lower() in ("", "json") else body).strip()
    return stripped


def parse_report(text: object) -> ReportParseResult:
    """Valida la respuesta del modelo externo sin lanzar excepciones.

    Acepta un objeto JSON, opcionalmente dentro de un bloque ```json, con
    exactamente ``observacion``, ``riesgo`` y ``recomendacion``. Cualquier otra
    forma devuelve ``ok=False``: el panel no debe mostrarla como informe.
    """
    if not isinstance(text, str) or not text.strip():
        return ReportParseResult(ok=False, reason="respuesta vacía")
    try:
        data = json.loads(_strip_code_fence(text))
    except (ValueError, RecursionError):
        return ReportParseResult(ok=False, reason="la respuesta no es JSON")
    if not isinstance(data, dict):
        return ReportParseResult(ok=False, reason="la respuesta no es un objeto JSON")
    if set(data) != set(REPORT_FIELDS):
        return ReportParseResult(ok=False, reason="la respuesta no tiene exactamente los campos del informe")

    values: dict[str, str] = {}
    for field in REPORT_FIELDS:
        value = data[field]
        if not isinstance(value, str) or not value.strip():
            return ReportParseResult(ok=False, reason=f"el campo {field} debe ser texto no vacío")
        if len(value) > MAX_FIELD_CHARS:
            return ReportParseResult(ok=False, reason=f"el campo {field} es demasiado largo")
        values[field] = value.strip()
    values["riesgo"] = values["riesgo"].lower()
    if values["riesgo"] not in RISK_LEVELS:
        return ReportParseResult(ok=False, reason="el riesgo no es uno de los niveles previstos")
    return ReportParseResult(ok=True, reason="ok", report=ExternalReport(**values))
