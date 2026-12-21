"""Evalúa la IA local con fotos REALES de la cámara del robot, etiquetadas por carpeta.

Responde a lo que el entrenamiento no mide: cómo se comporta el modelo con la
cámara, el suelo, la luz y la distancia reales de la bahía. Se ejecuta en la Pi
(sin Internet) o en un portátil con el mismo ``models/``.

Entrada: ``<fotos>/<clase>/<clase>_<grupo>_<AAAAMMDDTHHMMSS>_<n>.jpg``, el mismo
formato que crea ``python -m robotica.dataset_capture --dataset <fotos>``. Usa
para la evaluación objetos y escenas (grupos) que NO se usaron para entrenar.

Salida (en ``--salida``, por defecto ``datos/evaluacion_real/``, que Git ignora):
``evaluacion.json`` (todo), ``fotos.csv`` (una fila por foto) y ``resumen.md``
(tablas listas para ``docs/ia.md``).

Mide: exactitud por clase y matriz de confusión, acierto de la decisión
OK/INCIDENCIA, **falsos OK** (había residuo y el robot diría OK: el error que
más importa), falsas incidencias, latencia y el efecto de varios umbrales de
confianza calculado sobre las mismas puntuaciones. La IA no mueve el robot.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Iterable, Mapping, Sequence

from robotica.local_inference import (
    DECISION_OK,
    REASON_CLASSIFIED,
    REASON_LOW_CONFIDENCE,
    REASON_WASTE_DETECTED,
    LocalInferenceResult,
    load_classifier,
    run_local_inference,
)
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES

DEFAULT_PHOTOS_DIR = Path("validacion_real")
DEFAULT_OUTPUT_DIR = Path("datos/evaluacion_real")
DEFAULT_MODEL_DIR = Path(__file__).resolve().parents[2] / "models" / "actual"
IMAGE_SUFFIXES = {".jpg", ".jpeg"}
THRESHOLDS = (0.5, 0.6, 0.7, 0.8, 0.9)
NO_DECISION = "sin_decision"          # fallo de imagen/modelo: no hay clase
MIN_GROUPS_PER_CLASS = 2              # menos grupos que esto: evidencia insuficiente para esa clase
_NORMAL_REASONS = {REASON_CLASSIFIED, REASON_LOW_CONFIDENCE, REASON_WASTE_DETECTED}


@dataclass(frozen=True)
class LabeledPhoto:
    path: Path
    expected: str
    group: str


@dataclass(frozen=True)
class PhotoResult:
    photo: LabeledPhoto
    result: LocalInferenceResult

    @property
    def expected_decision(self) -> str:
        return DECISION_OK if self.photo.expected == CLEAN_CLASS else "INCIDENCIA"

    @property
    def predicted(self) -> str:
        """Clase ganadora, o ``sin_decision`` si hubo fallo de imagen o modelo."""
        if self.result.reason not in _NORMAL_REASONS or not self.result.category:
            return NO_DECISION
        return self.result.category


def group_of(class_name: str, file_name: str) -> str:
    """Grupo (objeto/escena) del nombre ``<clase>_<grupo>_<fecha>_<n>.jpg``; mismo criterio que el entrenamiento."""
    stem = Path(file_name).stem
    prefix = f"{class_name}_"
    rest = stem[len(prefix):] if stem.startswith(prefix) else stem
    group = rest.split("_", 1)[0]
    return group or stem


def collect_photos(folder: Path) -> tuple[list[LabeledPhoto], list[str]]:
    """Fotos etiquetadas por carpeta de clase y avisos (carpetas ignoradas, clases sin fotos)."""
    if not folder.is_dir():
        raise ValueError(f"no existe la carpeta de fotos {folder}")
    warnings: list[str] = []
    photos: list[LabeledPhoto] = []
    for child in sorted(folder.iterdir()):
        if child.is_dir() and child.name not in WASTE_CLASSES:
            warnings.append(f"carpeta {child.name} ignorada: no es una clase del proyecto")
    for name in WASTE_CLASSES:
        class_dir = folder / name
        if not class_dir.is_dir():
            continue
        files = sorted(p for p in class_dir.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)
        photos += [LabeledPhoto(p, name, group_of(name, p.name)) for p in files]
    if not photos:
        raise ValueError(f"no hay fotos JPEG en {folder}/<clase>/")
    return photos, warnings


def decision_at(scores: Mapping[str, float], threshold: float) -> tuple[str, str | None]:
    """Decisión que daría el modelo con otro umbral, con las mismas puntuaciones.

    Replica la regla de ``local_inference``: confianza baja -> INCIDENCIA;
    ``sin_residuo`` (o la etiqueta antigua ``ok``) -> OK; cualquier residuo -> INCIDENCIA.
    """
    if not scores:
        return "INCIDENCIA", None
    label = max(scores, key=lambda key: scores[key])
    if scores[label] < threshold:
        return "INCIDENCIA", label
    return (DECISION_OK if label in (CLEAN_CLASS, "ok") else "INCIDENCIA"), label


def _percentile(values: Sequence[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[max(1, math.ceil(fraction * len(ordered))) - 1]


def _decision_counts(pairs: Iterable[tuple[str, str]]) -> dict[str, int]:
    """Cuenta aciertos y los dos tipos de error a partir de (decisión esperada, decisión dada)."""
    counts = {"aciertos": 0, "falsos_ok": 0, "falsas_incidencias": 0, "total": 0}
    for expected, given in pairs:
        counts["total"] += 1
        if expected == given:
            counts["aciertos"] += 1
        elif given == DECISION_OK:
            counts["falsos_ok"] += 1
        else:
            counts["falsas_incidencias"] += 1
    return counts


def summarize(results: Sequence[PhotoResult], *, min_confidence: float) -> dict:
    """Métricas de una evaluación; puro (sin modelo ni disco), para poder probarlo."""
    if not results:
        raise ValueError("sin resultados")
    columns = [*WASTE_CLASSES, NO_DECISION]
    present = [name for name in WASTE_CLASSES if any(r.photo.expected == name for r in results)]
    matrix = {real: {pred: 0 for pred in columns} for real in present}
    for item in results:
        matrix[item.photo.expected][item.predicted] += 1

    per_class = {}
    for name in present:
        rows = [r for r in results if r.photo.expected == name]
        groups = sorted({r.photo.group for r in rows})
        correct = sum(r.predicted == name for r in rows)
        decisions = _decision_counts((r.expected_decision, r.result.decision) for r in rows)
        per_class[name] = {
            "fotos": len(rows), "grupos": len(groups), "acierto_clase": correct / len(rows),
            "acierto_decision": decisions["aciertos"] / len(rows),
            "evidencia_suficiente": len(groups) >= MIN_GROUPS_PER_CLASS,
        }

    decisions = _decision_counts((r.expected_decision, r.result.decision) for r in results)
    waste = [r for r in results if r.photo.expected != CLEAN_CLASS]
    clean = [r for r in results if r.photo.expected == CLEAN_CLASS]
    failures = [r for r in results if r.result.reason not in _NORMAL_REASONS]
    latencies = [r.result.latency_ms for r in results if r.result.reason in _NORMAL_REASONS]

    sweep = {}
    for threshold in sorted({*THRESHOLDS, float(min_confidence)}):
        counts = _decision_counts(
            (r.expected_decision,
             decision_at(r.result.scores, threshold)[0] if r.result.reason in _NORMAL_REASONS else "INCIDENCIA")
            for r in results)
        sweep[f"{threshold:.2f}"] = {**counts, "acierto": counts["aciertos"] / counts["total"]}

    model_hashes = sorted({r.result.model_sha256 for r in results if r.result.model_sha256})
    return {
        "fotos": len(results),
        "grupos": len({(r.photo.expected, r.photo.group) for r in results}),
        "umbral_confianza": float(min_confidence),
        "modelo_sha256": model_hashes[0] if len(model_hashes) == 1 else model_hashes,
        "acierto_clase": sum(r.predicted == r.photo.expected for r in results) / len(results),
        "decision": {**decisions, "acierto": decisions["aciertos"] / len(results)},
        "residuos_detectados": (sum(r.result.decision != DECISION_OK for r in waste) / len(waste)) if waste else None,
        "limpios_aceptados": (sum(r.result.decision == DECISION_OK for r in clean) / len(clean)) if clean else None,
        "fallos_de_inferencia": len(failures),
        "puede_dar_ok": any(r.result.can_report_ok for r in results),
        "latencia_ms": ({"mediana": statistics.median(latencies), "p95": _percentile(latencies, 0.95),
                         "max": max(latencies)} if latencies else None),
        "por_clase": per_class,
        "matriz_confusion": matrix,
        "barrido_umbral": sweep,
    }


def evaluate(photos: Sequence[LabeledPhoto], classifier, *, min_confidence: float, timeout_s: float,
             warmup: bool = True) -> list[PhotoResult]:
    """Clasifica cada foto una vez (más un calentamiento que no cuenta)."""
    if warmup and photos:
        run_local_inference(classifier, photos[0].path, min_confidence=min_confidence, timeout_s=timeout_s)
    return [PhotoResult(p, run_local_inference(classifier, p.path, min_confidence=min_confidence,
                                               timeout_s=timeout_s)) for p in photos]


# ------------------------------------------------------------------- informes

def _pct(value: float | None) -> str:
    return "—" if value is None else f"{100 * value:.1f} %"


def markdown_report(summary: dict, results: Sequence[PhotoResult], *, when: datetime, photos_dir: Path) -> str:
    """Tablas para pegar en docs/ia.md (sin rutas absolutas ni datos personales)."""
    sha = summary["modelo_sha256"]
    short = sha[:12] if isinstance(sha, str) else "varios"
    lines = [
        f"### Evaluación con fotos reales del robot · {when:%Y-%m-%d %H:%M} UTC",
        "",
        f"Modelo `{short}…`, umbral {summary['umbral_confianza']:.2f}, {summary['fotos']} fotos en "
        f"{summary['grupos']} grupos (carpeta `{photos_dir.name}/`).",
        "",
        "| Métrica | Resultado |",
        "| --- | --- |",
        f"| Acierto de la decisión OK/INCIDENCIA | {_pct(summary['decision']['acierto'])} |",
        f"| **Falsos OK** (residuo que el robot daría por limpio) | **{summary['decision']['falsos_ok']}** |",
        f"| Falsas incidencias (limpio marcado como incidencia) | {summary['decision']['falsas_incidencias']} |",
        f"| Residuos detectados (recall de residuo) | {_pct(summary['residuos_detectados'])} |",
        f"| Limpios aceptados como OK | {_pct(summary['limpios_aceptados'])} |",
        f"| Acierto de la clase exacta | {_pct(summary['acierto_clase'])} |",
        f"| Fallos de inferencia | {summary['fallos_de_inferencia']} |",
    ]
    lat = summary["latencia_ms"]
    lines.append("| Latencia (mediana / p95 / máx.) | "
                 + (f"{lat['mediana']:.0f} / {lat['p95']:.0f} / {lat['max']:.0f} ms |" if lat else "— |"))
    if not summary["puede_dar_ok"]:
        lines += ["", "> El modelo no tiene la clase `sin_residuo`: nunca puede dar OK."]
    lines += ["", "| Clase real | Fotos | Grupos | Acierto clase | Acierto decisión | Evidencia |",
              "| --- | --- | --- | --- | --- | --- |"]
    for name, row in summary["por_clase"].items():
        lines.append(f"| {name} | {row['fotos']} | {row['grupos']} | {_pct(row['acierto_clase'])} | "
                     f"{_pct(row['acierto_decision'])} | "
                     f"{'suficiente' if row['evidencia_suficiente'] else f'insuficiente (< {MIN_GROUPS_PER_CLASS} grupos)'} |")
    cols = [c for c in (*WASTE_CLASSES, NO_DECISION)
            if any(summary["matriz_confusion"][r][c] for r in summary["matriz_confusion"])]
    lines += ["", "Matriz de confusión (filas: clase real; columnas: clase predicha):", "",
              "| Real \\ Predicha | " + " | ".join(cols) + " |", "| --- |" + " --- |" * len(cols)]
    for real, row in summary["matriz_confusion"].items():
        lines.append(f"| {real} | " + " | ".join(str(row[c]) for c in cols) + " |")
    lines += ["", "Efecto del umbral de confianza (mismas puntuaciones):", "",
              "| Umbral | Acierto decisión | Falsos OK | Falsas incidencias |", "| --- | --- | --- | --- |"]
    for threshold, row in summary["barrido_umbral"].items():
        lines.append(f"| {threshold} | {_pct(row['acierto'])} | {row['falsos_ok']} | {row['falsas_incidencias']} |")
    wrong = [r for r in results if r.expected_decision != r.result.decision]
    if wrong:
        lines += ["", "Fotos con decisión equivocada:", "",
                  "| Foto | Real | Predicha | Confianza | Decisión | Motivo |", "| --- | --- | --- | --- | --- | --- |"]
        for r in wrong:
            lines.append(f"| `{r.photo.path.name}` | {r.photo.expected} | {r.predicted} | "
                         f"{r.result.confidence:.2f} | {r.result.decision} | {r.result.reason} |")
    lines += ["", "La IA no ordena movimiento: ante INCIDENCIA o fallo el robot permanece detenido."]
    return "\n".join(lines) + "\n"


def write_outputs(output_dir: Path, summary: dict, results: Sequence[PhotoResult], markdown: str,
                  extra: Mapping[str, object]) -> list[Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    payload = {**extra, "resumen": summary,
               "fotos": [{"foto": r.photo.path.name, "clase_real": r.photo.expected, "grupo": r.photo.group,
                          **r.result.to_dict()} for r in results]}
    json_path, csv_path, md_path = (output_dir / n for n in ("evaluacion.json", "fotos.csv", "resumen.md"))
    json_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["foto", "clase_real", "grupo", "clase_predicha", "confianza", "decision",
                         "decision_esperada", "motivo", "latencia_ms"])
        for r in results:
            writer.writerow([r.photo.path.name, r.photo.expected, r.photo.group, r.predicted,
                             f"{r.result.confidence:.4f}", r.result.decision, r.expected_decision,
                             r.result.reason, f"{r.result.latency_ms:.1f}"])
    md_path.write_text(markdown, encoding="utf-8")
    return [json_path, csv_path, md_path]


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="scripts/evaluate_real_photos.sh",
        description="Evalúa la IA local con fotos reales etiquetadas (<fotos>/<clase>/...). No mueve el robot.")
    parser.add_argument("--fotos", type=Path, default=DEFAULT_PHOTOS_DIR, help="carpeta con <clase>/<fotos>.jpg")
    parser.add_argument("--modelo", type=Path, default=DEFAULT_MODEL_DIR, help="carpeta con model.tflite y labels.txt")
    parser.add_argument("--salida", type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--confianza-minima", type=float, default=0.7)
    parser.add_argument("--timeout", type=float, default=5.0)
    return parser


def main(argv=None, *, classifier_factory: Callable[[Path], object] = load_classifier,
         clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
         out: Callable[[str], None] = print) -> int:
    args = _build_parser().parse_args(argv)
    if not 0 < args.confianza_minima <= 1 or args.timeout <= 0:
        out("Error: la confianza mínima debe estar en (0, 1] y el timeout ser positivo")
        return 2
    try:
        photos, warnings = collect_photos(args.fotos)
    except ValueError as error:
        out(f"Error: {error}")
        return 2
    try:
        classifier = classifier_factory(args.modelo)
    except Exception as error:  # modelo ausente, etiquetas inválidas o falta el runtime
        out(f"Error: no se pudo cargar el modelo de {args.modelo} ({type(error).__name__}: {error})")
        return 1
    for warning in warnings:
        out(f"AVISO: {warning}")
    results = evaluate(photos, classifier, min_confidence=args.confianza_minima, timeout_s=args.timeout)
    summary = summarize(results, min_confidence=args.confianza_minima)
    when = clock()
    markdown = markdown_report(summary, results, when=when, photos_dir=args.fotos)
    paths = write_outputs(args.salida, summary, results, markdown,
                          {"fecha": when.isoformat(), "carpeta_fotos": args.fotos.name, "avisos": warnings})
    out(markdown)
    out("Archivos: " + ", ".join(str(p) for p in paths))
    for name, row in summary["por_clase"].items():
        if not row["evidencia_suficiente"]:
            out(f"AVISO: {name} solo tiene {row['grupos']} grupo(s); captura más objetos o escenas distintos.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
