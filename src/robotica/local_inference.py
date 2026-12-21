"""Inferencia local de inspección de residuos sobre una foto, con latencia y motivo.

Decisión: la clase ganadora ``sin_residuo`` con confianza suficiente es OK; cualquier
otra clase conocida con confianza suficiente es INCIDENCIA (``WASTE_DETECTED``, con
``category``); confianza baja es INCIDENCIA (``LOW_CONFIDENCE``); una foto demasiado
oscura es INCIDENCIA (``IMAGEN_OSCURA``) sin pasar por el modelo. Un modelo sin la
clase ``sin_residuo`` (solo materiales) es válido pero nunca puede dar OK
(``can_report_ok`` = False). Se mantiene el modelo antiguo con etiquetas exactas
ok/incidencia. La IA solo emite una decisión de inspección: nunca ordena movimiento. Ante
cualquier fallo (imagen inválida, modelo ausente o roto, etiquetas
incorrectas, tiempo agotado o confianza baja) el resultado es INCIDENCIA con un
motivo y el robot debe permanecer detenido. Funciona sin Internet.
"""

from __future__ import annotations

import hashlib
import logging
import math
import threading
import time
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable, Mapping

from robotica.camera_validation import validate_camera_image
from robotica.image_brightness import (
    DEFAULT_DARK_THRESHOLD,
    REASON_DARK_IMAGE,
    BrightnessCheck,
    measure_brightness,
    validate_threshold,
)
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES
from robotica.vision_model import (
    LABELS_FILENAME,
    METADATA_FILENAME,
    MODEL_FILENAME,
    ImageClassifier,
    ModelDependencyError,
    ModelIntegrityError,
    ModelLabelsError,
    ModelUnavailableError,
    TfliteImageClassifier,
    read_labels,
    verify_model_metadata,
)

DECISION_OK = "OK"
DECISION_INCIDENCIA = "INCIDENCIA"

REASON_CLASSIFIED = "CLASSIFIED"
REASON_LOW_CONFIDENCE = "LOW_CONFIDENCE"
REASON_MODEL_ERROR = "MODEL_ERROR"
REASON_TIMEOUT = "TIMEOUT"
REASON_IMAGE_INVALID = "IMAGE_INVALID"
REASON_LABELS_INVALID = "LABELS_INVALID"
REASON_MODEL_MISSING = "MODEL_MISSING"
REASON_WASTE_DETECTED = "WASTE_DETECTED"
REASON_IMAGE_DARK = REASON_DARK_IMAGE  # "IMAGEN_OSCURA"
REASON_MODEL_HASH_MISMATCH = "MODEL_HASH_MISMATCH"
# Referencia de suelo limpio (floor_reference): decide OK/INCIDENCIA comparando con la bahía limpia.
REASON_FLOOR_MATCH = "SUELO_COMO_REFERENCIA"
REASON_FLOOR_DIFFERENT = "DISTINTO_DEL_SUELO"
REASON_FLOOR_REFERENCE_INVALID = "FLOOR_REFERENCE_INVALID"
FLOOR_FALLBACK_CLASS = "otros_residuos"

LEGACY_LABELS = frozenset({"ok", "incidencia"})

REASON_DESCRIPTIONS = {
    REASON_CLASSIFIED: "clasificación con confianza suficiente",
    REASON_LOW_CONFIDENCE: "incierto: confianza por debajo del umbral",
    REASON_MODEL_ERROR: "sin decisión: error del modelo",
    REASON_TIMEOUT: "sin decisión: tiempo de inferencia agotado",
    REASON_IMAGE_INVALID: "sin decisión: imagen inválida",
    REASON_LABELS_INVALID: "sin decisión: etiquetas del modelo inválidas",
    REASON_MODEL_MISSING: "sin decisión: modelo ausente",
    REASON_WASTE_DETECTED: "residuo detectado con confianza suficiente",
    REASON_FLOOR_MATCH: "el suelo se ve como en la referencia de bahía limpia",
    REASON_FLOOR_DIFFERENT: "hay algo distinto del suelo de referencia (clase orientativa del modelo)",
    REASON_FLOOR_REFERENCE_INVALID: "sin decisión: no se pudo comprobar el suelo de referencia",
    REASON_IMAGE_DARK: "sin decisión: foto demasiado oscura (falta luz)",
    REASON_MODEL_HASH_MISMATCH: "sin decisión: el SHA-256 del modelo no coincide con metadata.json (o está roto)",
}


@dataclass(frozen=True)
class LocalInferenceResult:
    decision: str
    confidence: float
    latency_ms: float
    reason: str
    scores: Mapping[str, float] = field(default_factory=dict)
    model_sha256: str | None = None
    category: str | None = None  # clase ganadora (informativa si la confianza es baja)
    can_report_ok: bool = False  # el modelo tiene clase de "limpio" y por tanto puede dar OK
    brightness: float | None = None  # luminancia media 0-255 de la foto, si se midió
    # Tiempo total por foto: validación + brillo + preprocesado + inferencia (latency_ms
    # solo cubre preprocesado + inferencia). None si no se midió.
    total_ms: float | None = None
    floor_reference: Mapping[str, object] | None = None  # puntuación contra la bahía limpia, si se usó

    @property
    def description(self) -> str:
        return REASON_DESCRIPTIONS.get(self.reason) or REASON_DESCRIPTIONS.get(
            self.reason.split(":", 1)[0], self.reason)

    def to_dict(self) -> dict:
        return {
            "decision": self.decision,
            "confidence": self.confidence,
            "latency_ms": self.latency_ms,
            "reason": self.reason,
            "description": self.description,
            "scores": dict(self.scores),
            "model_sha256": self.model_sha256,
            "category": self.category,
            "can_report_ok": self.can_report_ok,
            "brightness": self.brightness,
            "total_ms": self.total_ms,
            "floor_reference": dict(self.floor_reference) if self.floor_reference is not None else None,
        }


def failure_result(reason: str, latency_ms: float = 0.0, model_sha256: str | None = None,
                   scores: Mapping[str, float] | None = None) -> LocalInferenceResult:
    """INCIDENCIA sin decisión fiable (confianza 0)."""
    return LocalInferenceResult(DECISION_INCIDENCIA, 0.0, latency_ms, reason, dict(scores or {}), model_sha256)


def _decide(scores: Mapping[str, float], min_confidence: float, latency_ms: float,
            sha: str | None) -> LocalInferenceResult:
    by_label: dict[str, float] = {}
    for label, value in scores.items():
        by_label[str(label).strip().lower()] = float(value)
    names = set(by_label)
    legacy = names == LEGACY_LABELS
    valid = legacy or (len(names) >= 2 and names <= set(WASTE_CLASSES))
    if not valid or len(by_label) != len(scores):
        return failure_result(REASON_LABELS_INVALID, latency_ms, sha)
    if not all(math.isfinite(v) for v in by_label.values()):
        return failure_result(REASON_MODEL_ERROR, latency_ms, sha)
    label = max(by_label, key=lambda name: by_label[name])
    confidence = by_label[label]
    can_report_ok = legacy or CLEAN_CLASS in names
    category = None if legacy else label

    def build(decision: str, reason: str) -> LocalInferenceResult:
        return LocalInferenceResult(decision, confidence, latency_ms, reason, by_label, sha,
                                    category, can_report_ok)

    if confidence < min_confidence:
        return build(DECISION_INCIDENCIA, REASON_LOW_CONFIDENCE)
    if label in ("ok", CLEAN_CLASS):
        return build(DECISION_OK, REASON_CLASSIFIED)
    if legacy:
        return build(DECISION_INCIDENCIA, REASON_CLASSIFIED)
    return build(DECISION_INCIDENCIA, REASON_WASTE_DETECTED)


# Solo con una inferencia válida decide la referencia de suelo. Con cualquier otro motivo
# (foto inválida u oscura, tiempo agotado, modelo roto/ausente/SHA distinto, etiquetas
# inválidas o un motivo desconocido) se mantiene el resultado: nunca se convierte en OK.
_FLOOR_REFERENCE_REASONS = frozenset({REASON_CLASSIFIED, REASON_LOW_CONFIDENCE, REASON_WASTE_DETECTED})


def floor_reference_failure(result: LocalInferenceResult, error: Exception | None = None) -> LocalInferenceResult:
    """Una referencia configurada que falla impide confirmar el suelo limpio."""
    if result.reason.split(":", 1)[0] not in _FLOOR_REFERENCE_REASONS:
        return result  # conservar la causa original de la inferencia
    reason = REASON_FLOOR_REFERENCE_INVALID
    if error is not None:
        reason = f"{reason}:{type(error).__name__}"
    return replace(result, decision=DECISION_INCIDENCIA, reason=reason,
                   confidence=0.0, category=None, floor_reference=None)


def apply_floor_reference(result: LocalInferenceResult, floor: object, *,
                          min_confidence: float) -> LocalInferenceResult:
    """Combina la salida del modelo con la referencia de suelo limpio (``FloorScore``).

    - Sin inferencia válida (foto inválida u oscura, tiempo agotado, modelo roto o ausente,
      SHA distinto, etiquetas inválidas): se mantiene el resultado (INCIDENCIA).
    - Suelo similar: OK salvo si el modelo señala un residuo con confianza alta.
    - Suelo distinto: INCIDENCIA (``DISTINTO_DEL_SUELO``) con la clase de residuo más probable
      del modelo como orientación (o ``otros_residuos`` si el modelo no da ninguna).
    La confianza se fija al menos en ``min_confidence`` para que el voto de la estación la
    cuente: quien decide aquí es la referencia, no la confianza del modelo.
    """
    if result.reason.split(":", 1)[0] not in _FLOOR_REFERENCE_REASONS:
        return result
    from robotica.floor_reference import MAX_THRESHOLD, MIN_THRESHOLD, WASTE_VETO_CONFIDENCE

    detail = floor.to_dict() if hasattr(floor, "to_dict") else None
    score = float(getattr(floor, "score"))
    threshold = float(getattr(floor, "threshold"))
    if not MIN_THRESHOLD <= threshold <= MAX_THRESHOLD or not math.isfinite(score) or score < 0:
        return floor_reference_failure(result)
    if (getattr(floor, "clean") and result.decision == DECISION_INCIDENCIA
            and result.category != CLEAN_CLASS and result.confidence >= WASTE_VETO_CONFIDENCE):
        return replace(result, floor_reference=detail)
    floor_conf = max(float(min_confidence), min(0.99, 1.0 - 0.3 * score / threshold)) \
        if threshold > 0 else float(min_confidence)
    if getattr(floor, "clean"):
        return replace(result, decision=DECISION_OK, reason=REASON_FLOOR_MATCH, category=CLEAN_CLASS,
                       confidence=round(floor_conf, 3), can_report_ok=True, floor_reference=detail)
    wastes = {k: v for k, v in result.scores.items() if k in WASTE_CLASSES and k != CLEAN_CLASS}
    category = max(wastes, key=lambda k: wastes[k]) if wastes else FLOOR_FALLBACK_CLASS
    confidence = max(float(min_confidence), min(0.99, 0.7 + 0.05 * score / threshold)) \
        if threshold > 0 else float(min_confidence)
    return replace(result, decision=DECISION_INCIDENCIA, reason=REASON_FLOOR_DIFFERENT, category=category,
                   confidence=round(confidence, 3), can_report_ok=True, floor_reference=detail)


def run_local_inference(
    classifier: ImageClassifier,
    image_path: str | Path,
    *,
    min_confidence: float,
    timeout_s: float,
    clock: Callable[[], float] = time.perf_counter,
    image_validator: Callable[..., object] = validate_camera_image,
    dark_threshold: float = DEFAULT_DARK_THRESHOLD,
    brightness: Callable[..., BrightnessCheck | None] = measure_brightness,
) -> LocalInferenceResult:
    """Clasifica una foto y devuelve la decisión. No lanza por fallos de imagen o modelo.

    Los parámetros inválidos (``min_confidence`` fuera de (0, 1] o ``timeout_s``
    no positivo) son un error de programación y lanzan ValueError. La latencia
    cubre preprocesado + inferencia (no la validación de la imagen). Si vence el
    tiempo, el hilo de inferencia queda en segundo plano (demonio) y se ignora
    su resultado. Si la foto es más oscura que ``dark_threshold`` (luminancia media
    0-255; 0 desactiva la comprobación) el resultado es INCIDENCIA ``IMAGEN_OSCURA``
    sin ejecutar el modelo: a oscuras su respuesta no vale. ``total_ms`` cubre todo
    (validación + brillo + preprocesado + inferencia) con el mismo ``clock``.
    """
    started = clock()
    result = _run_local_inference(classifier, image_path, min_confidence=min_confidence, timeout_s=timeout_s,
                                  clock=clock, image_validator=image_validator, dark_threshold=dark_threshold,
                                  brightness=brightness)
    return replace(result, total_ms=(clock() - started) * 1000.0)


def _run_local_inference(classifier: ImageClassifier, image_path: str | Path, *, min_confidence: float,
                         timeout_s: float, clock: Callable[[], float], image_validator: Callable[..., object],
                         dark_threshold: float,
                         brightness: Callable[..., BrightnessCheck | None]) -> LocalInferenceResult:
    if not (isinstance(min_confidence, (int, float)) and 0 < min_confidence <= 1):
        raise ValueError("min_confidence debe estar en (0, 1]")
    if not (isinstance(timeout_s, (int, float)) and math.isfinite(timeout_s) and timeout_s > 0):
        raise ValueError("timeout_s debe ser un número mayor que 0")
    threshold = validate_threshold(dark_threshold)
    sha = getattr(classifier, "model_sha256", None)
    if not image_validator(image_path).ok:
        return failure_result(REASON_IMAGE_INVALID, 0.0, sha)
    light = _safe_brightness(brightness, image_path, threshold)
    if light is not None and light.is_dark:
        return LocalInferenceResult(DECISION_INCIDENCIA, 0.0, 0.0, REASON_IMAGE_DARK, {}, sha,
                                    brightness=light.mean)
    measured = light.mean if light is not None else None

    outcome: dict[str, object] = {}

    def work() -> None:
        try:
            outcome["scores"] = classifier.classify(image_path)
        except BaseException as error:  # el hilo nunca debe propagar
            outcome["error"] = error

    start = clock()
    worker = threading.Thread(target=work, name="inferencia-local", daemon=True)
    worker.start()
    worker.join(timeout_s)
    latency_ms = (clock() - start) * 1000.0
    if worker.is_alive():
        return failure_result(REASON_TIMEOUT, latency_ms, sha)
    error = outcome.get("error")
    if error is not None:
        reason = REASON_LABELS_INVALID if isinstance(error, ModelLabelsError) else REASON_MODEL_ERROR
        return failure_result(reason, latency_ms, sha)
    scores = outcome.get("scores")
    if not isinstance(scores, Mapping) or not scores:
        return failure_result(REASON_MODEL_ERROR, latency_ms, sha)
    try:
        result = _decide(scores, float(min_confidence), latency_ms, sha)
    except (TypeError, ValueError):
        return failure_result(REASON_MODEL_ERROR, latency_ms, sha)
    if measured is None:
        return result
    return replace(result, brightness=measured)


def _safe_brightness(measure: Callable[..., BrightnessCheck | None], image_path: str | Path,
                     threshold: float) -> BrightnessCheck | None:
    """La medida de brillo nunca rompe la inferencia: si falla, se sigue sin ella."""
    if threshold <= 0:
        return None
    try:
        check = measure(image_path, threshold)
    except Exception:  # noqa: BLE001
        return None
    return check if isinstance(check, BrightnessCheck) else None


# --- Carga con caché desde un directorio de modelo --------------------------
_cache_lock = threading.Lock()
_cache: dict[tuple, ImageClassifier] = {}


def clear_classifier_cache() -> None:
    with _cache_lock:
        _cache.clear()


def load_classifier(
    model_dir: str | Path,
    *,
    classifier_factory: Callable[[Path, Path], ImageClassifier] | None = None,
) -> ImageClassifier:
    """Carga (y cachea) el clasificador de ``model_dir``/model.tflite + labels.txt.

    Antes de crear el clasificador comprueba metadata.json (si existe) con
    ``verify_model_metadata``: hash o clases que no coinciden lanzan
    ``ModelIntegrityError`` / ``ModelLabelsError`` también con fábricas propias.
    La caché se invalida si cambia el modelo, labels.txt o metadata.json.
    """
    directory = Path(model_dir)
    model = directory / MODEL_FILENAME
    labels = directory / LABELS_FILENAME
    if not model.is_file() or not labels.is_file():
        raise ModelUnavailableError(f"faltan {MODEL_FILENAME} o {LABELS_FILENAME} en {directory}")
    stat = model.stat()
    key = (str(model.resolve()), stat.st_mtime_ns, stat.st_size,
           _small_file_digest(labels), _small_file_digest(directory / METADATA_FILENAME))
    with _cache_lock:
        cached = _cache.get(key)
        if cached is None:
            verify_model_metadata(model, read_labels(labels))
            factory = classifier_factory or (lambda m, l: TfliteImageClassifier(m, l))
            cached = factory(model, labels)
            _cache.clear()  # una sola entrada: evita acumular intérpretes
            _cache[key] = cached
        return cached


def _small_file_digest(path: Path) -> str | None:
    """SHA-256 de un archivo pequeño (labels.txt, metadata.json); None si no existe."""
    try:
        return hashlib.sha256(path.read_bytes()).hexdigest()
    except OSError:
        return None


_logged_model_errors: set[str] = set()


def _model_error_reason(error: BaseException) -> str:
    """``MODEL_ERROR:<Tipo>: <mensaje ≤80>``; el detalle se registra una sola vez por causa."""
    detail = f"{type(error).__name__}: {' '.join(str(error).split())[:80]}".rstrip(": ")
    with _cache_lock:
        first = detail not in _logged_model_errors
        _logged_model_errors.add(detail)
    if first:
        logging.getLogger(__name__).warning("modelo local no utilizable: %s", detail)
    return f"{REASON_MODEL_ERROR}:{detail}"


def classify_photo(
    model_dir: str | Path,
    image_path: str | Path,
    *,
    min_confidence: float = 0.7,
    timeout_s: float = 5.0,
    classifier_factory: Callable[[Path, Path], ImageClassifier] | None = None,
    dark_threshold: float = DEFAULT_DARK_THRESHOLD,
) -> LocalInferenceResult:
    """Punto de entrada para la misión: foto -> LocalInferenceResult. No lanza."""
    try:
        classifier = load_classifier(model_dir, classifier_factory=classifier_factory)
    except ModelLabelsError:
        return failure_result(REASON_LABELS_INVALID)
    except ModelIntegrityError:
        return failure_result(REASON_MODEL_HASH_MISMATCH)
    except ModelDependencyError as error:
        return failure_result(_model_error_reason(error))
    except ModelUnavailableError:
        return failure_result(REASON_MODEL_MISSING)
    except Exception as error:
        return failure_result(_model_error_reason(error))
    return run_local_inference(classifier, image_path, min_confidence=min_confidence, timeout_s=timeout_s,
                               dark_threshold=dark_threshold)


# --- Calentamiento ----------------------------------------------------------
WARMUP_IMAGE_SIZE = 224


@dataclass(frozen=True)
class WarmUpResult:
    load_ms: float       # cargar el intérprete (una sola vez, no es latencia de inferencia)
    inference_ms: float  # primera inferencia (la más lenta: reserva de tensores)


def _write_synthetic_image(path: Path) -> None:
    from PIL import Image  # solo existe donde corre el modelo
    Image.new("RGB", (WARMUP_IMAGE_SIZE, WARMUP_IMAGE_SIZE), (128, 128, 128)).save(path, "JPEG")


def warm_up(
    model_dir: str | Path,
    *,
    loader: Callable[[Path], ImageClassifier] = load_classifier,
    image_writer: Callable[[Path], None] = _write_synthetic_image,
    clock: Callable[[], float] = time.perf_counter,
) -> WarmUpResult | None:
    """Carga el modelo y hace una inferencia sobre una imagen sintética gris.

    Devuelve la latencia de carga aparte de la de la primera inferencia, para que las
    mediciones posteriores no la incluyan. No toca ninguna decisión OK/INCIDENCIA y
    nunca lanza: si falla devuelve None (la inferencia real informará del motivo).
    """
    import tempfile
    try:
        start = clock()
        classifier = loader(Path(model_dir))
        loaded = clock()
        with tempfile.TemporaryDirectory() as folder:
            image = Path(folder) / "calentamiento.jpg"
            image_writer(image)
            first = clock()
            classifier.classify(image)
            done = clock()
    except Exception:  # noqa: BLE001
        return None
    return WarmUpResult((loaded - start) * 1000.0, (done - first) * 1000.0)
