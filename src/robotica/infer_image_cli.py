"""CLI de inferencia local: clasifica fotos y mide la latencia (sin Internet).

Con el robot DETENIDO. La IA solo decide OK/INCIDENCIA (y la categoría de residuo); no ordena movimiento.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import tempfile
import time
from pathlib import Path
from typing import Callable, Sequence

from robotica import dataset_capture
from robotica.local_inference import (
    REASON_CLASSIFIED,
    REASON_LOW_CONFIDENCE,
    REASON_WASTE_DETECTED,
    LocalInferenceResult,
    failure_result,
    load_classifier,
    run_local_inference,
    REASON_LABELS_INVALID,
    REASON_MODEL_ERROR,
    REASON_MODEL_MISSING,
)
from robotica.vision_model import ModelDependencyError, ModelLabelsError, ModelUnavailableError

DEFAULT_MODEL_DIR = Path(__file__).resolve().parents[2] / "models" / "actual"
MAX_REPEATS = 1000
_NORMAL_REASONS = {REASON_CLASSIFIED, REASON_LOW_CONFIDENCE, REASON_WASTE_DETECTED,
                   "SUELO_COMO_REFERENCIA", "DISTINTO_DEL_SUELO"}


def percentile(values: Sequence[float], fraction: float) -> float:
    """Percentil por rango más cercano (p. ej. 0.95)."""
    ordered = sorted(values)
    if not ordered:
        raise ValueError("sin valores")
    rank = max(1, math.ceil(fraction * len(ordered)))
    return ordered[rank - 1]


def read_soc_temperature() -> float | None:
    """Temperatura del SoC en °C vía vcgencmd (reutiliza diagnostics); None si no hay."""
    try:
        from robotica import diagnostics
        text, _ = diagnostics._run_vcgencmd("measure_temp")
    except Exception:
        return None
    match = re.fullmatch(r"temp=(-?\d+(?:\.\d+)?)'C", text or "")
    return float(match.group(1)) if match else None


def measure_image(classifier, image: Path, *, repeats: int, warmup: int, min_confidence: float,
                  timeout_s: float, floor_reference=None) -> dict:
    """Calentamiento + ``repeats`` ejecuciones medidas; resume latencias y decisión.

    Con ``floor_reference`` (``floor_reference.FloorReference``) la decisión OK/INCIDENCIA sale de
    comparar la foto con la bahía limpia, como en la misión con ``--referencia-suelo``."""
    for _ in range(warmup):
        run_local_inference(classifier, image, min_confidence=min_confidence, timeout_s=timeout_s)
    results: list[LocalInferenceResult] = [
        run_local_inference(classifier, image, min_confidence=min_confidence, timeout_s=timeout_s)
        for _ in range(repeats)
    ]
    floor_detail = None
    if floor_reference is not None:
        from robotica.floor_reference import score_image
        from robotica.local_inference import apply_floor_reference, floor_reference_failure

        try:
            floor = score_image(floor_reference, image)
        except Exception as error:
            floor_detail = {"error": type(error).__name__}
            results = [floor_reference_failure(r, error) for r in results]
        else:
            floor_detail = floor.to_dict()
            results = [apply_floor_reference(r, floor, min_confidence=min_confidence) for r in results]
    latencies = [r.latency_ms for r in results]
    first = results[0]
    return {
        "referencia_suelo": floor_detail,
        "imagen": str(image),
        "decision": first.decision,
        "confianza": first.confidence,
        "motivo": first.reason,
        "categoria": first.category,
        "puede_dar_ok": first.can_report_ok,
        "descripcion": first.description,
        "scores": dict(first.scores),
        "decisiones_estables": len({(r.decision, r.reason) for r in results}) == 1,
        "repeticiones": repeats,
        "latencia_ms": {
            "mediana": statistics.median(latencies),
            "p95": percentile(latencies, 0.95),
            "min": min(latencies),
            "max": max(latencies),
        },
        "_fallo": first.reason not in _NORMAL_REASONS,
    }


def _positive(text: str) -> int:
    value = int(text)
    if not 1 <= value <= MAX_REPEATS:
        raise argparse.ArgumentTypeError(f"debe estar entre 1 y {MAX_REPEATS}")
    return value


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Clasifica fotos con la IA local y mide latencia.")
    parser.add_argument("imagenes", nargs="*", type=Path, help="fotos JPEG a clasificar")
    parser.add_argument("--capturar", action="store_true", help="captura una foto nueva (rpicam-still)")
    parser.add_argument("--modelo", type=Path, default=DEFAULT_MODEL_DIR,
                        help="carpeta con model.tflite y labels.txt (por defecto models/)")
    parser.add_argument("--repeticiones", type=_positive, default=10)
    parser.add_argument("--calentamiento", type=int, default=2)
    parser.add_argument("--confianza-minima", type=float, default=0.7)
    parser.add_argument("--timeout", type=float, default=5.0)
    parser.add_argument("--json", action="store_true", help="salida JSON")
    parser.add_argument("--referencia-suelo", type=Path, default=None, metavar="DIR",
                        help="referencia de bahía limpia (scripts/referencia_suelo.sh): decide OK/INCIDENCIA "
                             "como la misión con --referencia-suelo")
    return parser


def _emit(payload: dict, as_json: bool, out: Callable[[str], None]) -> None:
    if as_json:
        out(json.dumps(payload, ensure_ascii=False, indent=2))
        return
    out(f"Modelo SHA-256: {payload['modelo_sha256']}")
    temperature = payload["temperatura_soc_c"]
    out("Temperatura SoC: " + ("no disponible" if temperature is None else f"{temperature:.1f} °C"))
    for item in payload["resultados"]:
        lat = item["latencia_ms"]
        out(f"{item['imagen']}: {item['decision']} (categoría {item['categoria']}, confianza {item['confianza']:.3f}, motivo {item['motivo']}: "
            f"{item['descripcion']})")
        out(f"  latencia ms: mediana {lat['mediana']:.1f}, p95 {lat['p95']:.1f}, min {lat['min']:.1f}, "
            f"max {lat['max']:.1f} ({item['repeticiones']} repeticiones)")
        floor = item.get("referencia_suelo")
        if floor and "puntuacion" in floor:
            out(f"  referencia de suelo: {floor['puntuacion']:.2f} / umbral {floor['umbral']:.2f} → "
                + ("como la bahía limpia" if floor["limpio"] else "distinto del suelo"))
        elif floor and "error" in floor:
            out(f"  referencia de suelo: error de puntuación ({floor['error']})")
    out("La IA no ordena movimiento: ante INCIDENCIA o fallo el robot permanece detenido.")


def main(
    argv=None,
    *,
    classifier_factory: Callable[[Path], object] = load_classifier,
    capturer: dataset_capture.Capturer = dataset_capture.capture_jpeg,
    temperature_reader: Callable[[], float | None] = read_soc_temperature,
    out: Callable[[str], None] = print,
) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    if not args.imagenes and not args.capturar:
        parser.error("indica fotos o usa --capturar")
    if args.calentamiento < 0 or args.calentamiento > MAX_REPEATS:
        parser.error("calentamiento fuera de rango")
    if not 0 < args.confianza_minima <= 1:
        parser.error("--confianza-minima debe estar en (0, 1]")
    if not (math.isfinite(args.timeout) and args.timeout > 0):
        parser.error("--timeout debe ser > 0")

    try:
        classifier = classifier_factory(args.modelo)
    except ModelLabelsError:
        return _fail_load(REASON_LABELS_INVALID, args, out)
    except ModelDependencyError as error:
        out(f"ERROR: {error}")
        return _fail_load(REASON_MODEL_ERROR, args, out)
    except ModelUnavailableError:
        return _fail_load(REASON_MODEL_MISSING, args, out)
    except Exception:
        return _fail_load(REASON_MODEL_ERROR, args, out)

    floor_reference = None
    if args.referencia_suelo is not None:
        from robotica.floor_reference import FloorReferenceError, load_reference

        try:
            floor_reference = load_reference(args.referencia_suelo)
        except FloorReferenceError as error:
            out(f"ERROR: {error}")
            return 2

    with tempfile.TemporaryDirectory(prefix="robot-infer-") as tmp:
        images = list(args.imagenes)
        if args.capturar:
            shot = Path(tmp) / "captura.jpg"
            try:
                capturer(shot, *dataset_capture.DEFAULT_RESOLUTION)
            except dataset_capture.CaptureError as error:
                out(f"DESCONOCIDO: {error}")
                return 1
            images.append(shot)
        results = [
            measure_image(classifier, image, repeats=args.repeticiones, warmup=args.calentamiento,
                          min_confidence=args.confianza_minima, timeout_s=args.timeout,
                          floor_reference=floor_reference)
            for image in images
        ]
    failed = any(item.pop("_fallo") for item in results)
    payload = {
        "modelo_sha256": getattr(classifier, "model_sha256", None),
        "temperatura_soc_c": temperature_reader(),
        "tiempo_unix": time.time(),
        "resultados": results,
    }
    _emit(payload, args.json, out)
    return 1 if failed else 0


def _fail_load(reason: str, args, out: Callable[[str], None]) -> int:
    result = failure_result(reason)
    if args.json:
        out(json.dumps(result.to_dict(), ensure_ascii=False, indent=2))
    else:
        out(f"INCIDENCIA ({result.reason}): {result.description}. Robot detenido.")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
