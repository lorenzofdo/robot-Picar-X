"""Valida la decisión local OK/INCIDENCIA contra una referencia humana (sin red).

Lee un CSV (id,archivo,etiqueta_humana,objeto,iluminacion,distancia_cm,autor_alias
y, opcional, opinion_api) y una carpeta de imágenes, y pasa cada imagen por la MISMA
ruta de decisión que la misión: ``station_inspection.inspect_station`` con
``local_inference.classify_photo`` (umbral de confianza y de oscuridad incluidos).
Con ``photos=1``: una foto por escena, sin pausas. Con ``--referencia-suelo``
compara la decisión del modelo solo y la combinada sobre la misma inferencia.

Salida (``--salida``): ``informe.md``, ``por_imagen.csv`` y ``resumen.json``.
INCIDENCIA es la clase positiva. Los FALLOS (decisiones erróneas y fallos técnicos)
se listan siempre. ``opinion_api`` es un indicio: se informa aparte como discrepancia
y no entra en ninguna métrica. No mueve el robot ni usa Internet.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import sys
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Sequence

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from robotica import floor_reference as floor  # noqa: E402
from robotica.local_inference import (  # noqa: E402
    REASON_FLOOR_REFERENCE_INVALID,
    apply_floor_reference,
    floor_reference_failure,
    warm_up as default_warm_up,
)
from robotica.mission_model import DEFAULT_MIN_CONFIDENCE, resolve_min_confidence  # noqa: E402
from robotica.station_inspection import DECISION_INCIDENCIA, DECISION_OK, inspect_station  # noqa: E402

REQUIRED_COLUMNS = ("id", "archivo", "etiqueta_humana", "objeto", "iluminacion", "distancia_cm", "autor_alias")
LABELS = (DECISION_OK, DECISION_INCIDENCIA)
TECHNICAL_FAILURES = frozenset({"MODEL_ERROR", "IMAGEN_OSCURA", "INSUFFICIENT_PHOTOS", "CAPTURE_FAILED",
                                "INSPECTION_ERROR", "INVALID_CONFIG", "TIMEOUT", "IMAGE_INVALID",
                                REASON_FLOOR_REFERENCE_INVALID})
DEFAULT_MODEL_DIR = ROOT / "models" / "actual"
DEFAULT_OUTPUT_DIR = ROOT / "datos" / "validacion_modelo"
DEFAULT_DARK_THRESHOLD = 35.0
DEFAULT_TIMEOUT_S = 5.0
# Criterio de aceptacion del H3 (compartido con tools/elegir_umbral.py)
MAX_FALSE_INCIDENT_RATE = 0.10
MIN_RECALL = 0.90


@dataclass(frozen=True)
class Reference:
    id: str
    archivo: str
    etiqueta_humana: str
    objeto: str
    iluminacion: str
    distancia_cm: str
    autor_alias: str
    opinion_api: str = ""


@dataclass(frozen=True)
class ImageResult:
    ref: Reference
    evaluated: bool
    decision: str = ""
    confidence: float = 0.0
    clase: str = ""
    reason: str = ""
    latency_ms: float = 0.0
    model_decision: str = ""
    floor_score: float | None = None
    floor_error: str = ""
    vote_reason: str = ""

    @property
    def acierto(self) -> bool:
        return self.evaluated and self.decision == self.ref.etiqueta_humana

    @property
    def technical_failure(self) -> bool:
        return self.evaluated and (bool(self.floor_error) or self.reason.split(":", 1)[0] in TECHNICAL_FAILURES)


def read_reference(path: Path) -> list[Reference]:
    """Lee y valida el CSV de referencia humana; ValueError con mensaje claro si no es válido."""
    with Path(path).open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        missing = [c for c in REQUIRED_COLUMNS if c not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"faltan columnas en el CSV: {', '.join(missing)}")
        refs: list[Reference] = []
        seen: set[str] = set()
        for number, row in enumerate(reader, start=2):
            label = (row["etiqueta_humana"] or "").strip().upper()
            name = (row["archivo"] or "").strip()
            ident = (row["id"] or "").strip()
            if label not in LABELS:
                raise ValueError(f"línea {number}: etiqueta_humana debe ser OK o INCIDENCIA, no {label!r}")
            if not name or Path(name).name != name or name in (".", ".."):
                raise ValueError(f"línea {number}: archivo debe ser un nombre sin carpetas ({name!r})")
            if not ident or ident in seen:
                raise ValueError(f"línea {number}: id vacío o repetido ({ident!r})")
            seen.add(ident)
            api = (row.get("opinion_api") or "").strip().upper()
            if api and api not in LABELS:
                raise ValueError(f"línea {number}: opinion_api debe estar vacía, OK o INCIDENCIA")
            refs.append(Reference(ident, name, label, *(((row[c] or "").strip()) for c in REQUIRED_COLUMNS[3:]), api))
    if not refs:
        raise ValueError("el CSV no tiene filas")
    return refs


def default_classifier(model_dir: Path, *, min_confidence: float, dark_threshold: float,
                       timeout_s: float) -> Callable[[Path], object]:
    """Mismo clasificador que la misión (``classify_photo``), cargado de ``model_dir``."""
    from robotica.local_inference import classify_photo

    return lambda photo: classify_photo(model_dir, photo, min_confidence=min_confidence,
                                        timeout_s=timeout_s, dark_threshold=dark_threshold)


def evaluate(refs: Sequence[Reference], images_dir: Path, classify: Callable[[Path], object], *,
             min_confidence: float = DEFAULT_MIN_CONFIDENCE,
             reference: floor.FloorReference | None = None) -> list[ImageResult]:
    """Decisión local de cada imagen con ``inspect_station``; las imágenes ausentes no se evalúan."""
    results: list[ImageResult] = []
    for ref in refs:
        photo = Path(images_dir) / ref.archivo
        if not photo.is_file():
            results.append(ImageResult(ref, False, reason="FILE_MISSING"))
            continue
        raw = None
        score = None
        floor_error = ""

        def combined(path):
            nonlocal raw, score, floor_error
            raw = classify(path)
            if reference is None:
                return raw
            try:
                score = floor.score_image(reference, path)
            except Exception as error:  # Igual que la misión, con fallo explícito en el informe.
                floor_error = type(error).__name__
                return floor_reference_failure(raw, error)
            result = apply_floor_reference(raw, score, min_confidence=min_confidence)
            if result.reason == REASON_FLOOR_REFERENCE_INVALID:
                floor_error = REASON_FLOOR_REFERENCE_INVALID
                score = None
            return result

        def inspect(classifier):
            return inspect_station(capture=lambda: photo, classify=classifier, photos=1,
                                   pause_s=0.0, wait=lambda _s: None, min_confidence=min_confidence,
                                   station_id=ref.id)

        inspection = inspect(combined)
        # Repetir solo el voto de estación evita invocar dos veces el modelo.
        model = inspect(lambda _: raw) if reference is not None and raw is not None else inspection
        vote = inspection.votes[0] if inspection.votes else None
        results.append(ImageResult(ref, True, inspection.decision, float(inspection.confidence),
                                   (vote.category if vote and vote.category else inspection.category) or "",
                                   inspection.reason, float(inspection.latency_ms), model.decision,
                                   score.score if score is not None else None, floor_error,
                                   vote.reason if vote else ""))
    return results


def _ratio(num: float, den: float) -> float | None:
    return num / den if den else None


def _percentile(values: Sequence[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[max(1, math.ceil(fraction * len(ordered))) - 1]


def summarize(results: Sequence[ImageResult], meta: dict | None = None) -> dict:
    done = [r for r in results if r.evaluated]
    pos, neg = DECISION_INCIDENCIA, DECISION_OK

    def count(human: str, decision: str) -> int:
        return sum(r.ref.etiqueta_humana == human and r.decision == decision for r in done)

    m = {"tp": count(pos, pos), "fn": count(pos, neg), "fp": count(neg, pos), "tn": count(neg, neg)}
    precision = _ratio(m["tp"], m["tp"] + m["fp"])
    recall = _ratio(m["tp"], m["tp"] + m["fn"])
    f1 = _ratio(2 * precision * recall, precision + recall) if precision is not None and recall is not None else None
    clean = m["fp"] + m["tn"]
    # la primera muestra se descarta: aun arrastra efectos de arranque del intérprete
    lat = [r.latency_ms for r in done if not r.technical_failure][1:]
    with_api = [r for r in results if r.ref.opinion_api]
    summary = {
        "imagenes": len(results), "evaluadas": len(done), "no_evaluadas": len(results) - len(done),
        "matriz": m, "precision": precision, "recall": recall, "f1": f1,
        "exactitud": _ratio(m["tp"] + m["tn"], len(done)),
        "falsos_ok": m["fn"],
        "tasa_falso_incidencia_suelo_limpio": _ratio(m["fp"], clean) if clean else 0.0,
        "suelo_limpio_total": clean,
        "fallos_tecnicos": sum(r.technical_failure for r in done),
        "latencia_ms": {"p50": _percentile(lat, .5), "p95": _percentile(lat, .95), "n": len(lat)} if lat else None,
        "discrepancias_api": {
            "con_opinion": len(with_api),
            "distinta_de_local": sum(r.evaluated and r.ref.opinion_api != r.decision for r in with_api),
            "distinta_de_humana": sum(r.ref.opinion_api != r.ref.etiqueta_humana for r in with_api),
        },
    }
    if meta is not None:
        summary["metadatos"] = meta
    if meta and meta.get("referencia_suelo"):
        dirty = [r for r in done if r.ref.etiqueta_humana == pos]
        summary.update(
            falsos_ok_modelo=sum(r.model_decision == neg for r in dirty),
            falsos_ok_introducidos=sum(r.model_decision == pos and r.decision == neg for r in dirty),
            falsos_ok_corregidos=sum(r.model_decision == neg and r.decision == pos and not r.technical_failure
                                    for r in dirty),
            fallos_referencia_suelo=sum(bool(r.floor_error) for r in done),
        )
    return summary


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def build_meta(args, model_sha256: str | None, csv_sha256: str, warm) -> dict:
    return {
        "modelo_sha256": model_sha256, "modelo_dir": str(args.modelo_dir),
        "confianza_minima": args.confianza_minima, "umbral_oscuridad": args.umbral_oscuridad,
        "csv_sha256": csv_sha256, "fecha_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "calentamiento": ({"carga_ms": warm.load_ms, "primera_inferencia_ms": warm.inference_ms}
                          if warm is not None else None),
    }


def _meta_lines(meta: dict | None) -> list[str]:
    if not meta:
        return []
    warm = meta.get("calentamiento")
    ref = meta.get("referencia_suelo")
    return ["| Dato | Valor |", "| --- | --- |",
            f"| SHA-256 del modelo | `{meta.get('modelo_sha256') or 'n/d'}` |",
            ("| Referencia de suelo | "
             + (f"`{ref['sha256']}`, umbral {ref['umbral']}, {ref['fotos']} fotos |" if ref else "desactivada |")),
            f"| Umbral de confianza | {meta['confianza_minima']} |",
            f"| Umbral de oscuridad | {meta['umbral_oscuridad']} |",
            f"| SHA-256 del CSV de validación | `{meta['csv_sha256']}` |",
            f"| Fecha (UTC) | {meta['fecha_utc']} |",
            "| Calentamiento (fuera de las medidas) | "
            + (f"carga {warm['carga_ms']:.0f} ms, primera inferencia {warm['primera_inferencia_ms']:.0f} ms |"
               if warm else "n/d |"), ""]


def _pct(value: float | None) -> str:
    return "n/d" if value is None else f"{100 * value:.1f} %"


def markdown_report(summary: dict, results: Sequence[ImageResult]) -> str:
    m, lat, api = summary["matriz"], summary["latencia_ms"], summary["discrepancias_api"]
    lines = [
        "# Validación del modelo local con escenas propias", "",
        f"Imágenes: {summary['imagenes']} (evaluadas {summary['evaluadas']}, no evaluadas {summary['no_evaluadas']}). "
        "Verdad = referencia humana; INCIDENCIA es la clase positiva.", "",
        "Una foto por escena. La latencia corresponde a inferencia, sin el cálculo de suelo ni votación de varias fotos.", "",
        *_meta_lines(summary.get("metadatos")),
        "| Real \\ Decisión local | OK | INCIDENCIA |", "| --- | --- | --- |",
        f"| OK (humano) | {m['tn']} | {m['fp']} |", f"| INCIDENCIA (humano) | {m['fn']} | {m['tp']} |", "",
        "| Métrica | Valor |", "| --- | --- |",
        f"| Precisión INCIDENCIA | {_pct(summary['precision'])} |",
        f"| Recall INCIDENCIA | {_pct(summary['recall'])} |",
        f"| F1 INCIDENCIA | {_pct(summary['f1'])} |",
        f"| Exactitud | {_pct(summary['exactitud'])} |",
        f"| Falsos OK (había residuo y se dijo OK) | {summary['falsos_ok']} |",
        f"| Falsos INCIDENCIA en suelo limpio | {m['fp']} de {summary['suelo_limpio_total']} "
        f"({_pct(summary['tasa_falso_incidencia_suelo_limpio'])}) |",
        f"| Fallos técnicos (modelo, oscuridad, ...) | {summary['fallos_tecnicos']} |",
        "| Latencia p50 / p95 (sin la primera muestra) | " + (f"{lat['p50']:.1f} / {lat['p95']:.1f} ms (n={lat['n']}) |" if lat else "n/d |"), "",
    ]
    if "falsos_ok_modelo" in summary:
        lines += ["## Efecto de la referencia de suelo", "",
                  "La matriz anterior corresponde a la decisión combinada.",
                  f"- Falsos OK del modelo solo = {summary['falsos_ok_modelo']}",
                  f"- Falsos OK introducidos = {summary['falsos_ok_introducidos']}",
                  f"- Falsos OK corregidos = {summary['falsos_ok_corregidos']}",
                  f"- Fallos técnicos al comprobar suelo = {summary['fallos_referencia_suelo']}", ""]
    lines += ["## FALLOS (se conservan, no se ocultan)", ""]
    failures = [r for r in results if r.evaluated and (not r.acierto or r.technical_failure)]
    if failures:
        lines += ["| id | archivo | humano | decisión | clase | confianza | motivo |", "| --- | --- | --- | --- | --- | --- | --- |"]
        lines += [f"| {r.ref.id} | `{r.ref.archivo}` | {r.ref.etiqueta_humana} | {r.decision} | {r.clase or '-'} | "
                  f"{r.confidence:.3f} | {r.reason}" + (f" (suelo {r.floor_error})" if r.floor_error else "")
                  + " |" for r in failures]
    else:
        lines.append("Ninguno en este conjunto.")
    missing = [r for r in results if not r.evaluated]
    if missing:
        lines += ["", "## No evaluadas (imagen ausente)", ""] + [f"- `{r.ref.archivo}` (id {r.ref.id})" for r in missing]
    lines += ["", "## Discrepancias con la API (indicio, no verdad)", ""]
    if api["con_opinion"]:
        lines += [f"{api['con_opinion']} imágenes con opinión de la API: {api['distinta_de_local']} difieren de la "
                  f"decisión local y {api['distinta_de_humana']} de la referencia humana. Son indicios para revisar; "
                  "no se usan como etiqueta ni modifican las métricas ni la decisión local."]
    else:
        lines.append("Sin columna opinion_api rellena.")
    return "\n".join(lines) + "\n"


def write_outputs(out_dir: Path, summary: dict, results: Sequence[ImageResult], report: str) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path, json_path, md_path = (out_dir / n for n in ("por_imagen.csv", "resumen.json", "informe.md"))
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["id", "archivo", "etiqueta_humana", "objeto", "iluminacion", "distancia_cm", "autor_alias",
                         "decision", "confianza", "clase", "motivo", "latencia_ms", "acierto", "fallo_tecnico",
                         "opinion_api", "discrepancia_api", "decision_modelo", "puntuacion_suelo",
                         "error_suelo", "motivo_voto"])
        for r in results:
            api = r.ref.opinion_api
            writer.writerow([r.ref.id, r.ref.archivo, r.ref.etiqueta_humana, r.ref.objeto, r.ref.iluminacion,
                             r.ref.distancia_cm, r.ref.autor_alias, r.decision or "NO_EVALUADA",
                             f"{r.confidence:.4f}", r.clase, r.reason, f"{r.latency_ms:.1f}",
                             "SI" if r.acierto else "NO", "SI" if r.technical_failure else "NO", api,
                             ("SI" if api != r.decision else "NO") if api and r.evaluated else "",
                             r.model_decision, r.floor_score, r.floor_error, r.vote_reason])
    json_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    md_path.write_text(report, encoding="utf-8")
    return [md_path, csv_path, json_path]


def _model_label(summary: dict, name: str) -> str:
    sha = (summary.get("metadatos") or {}).get("modelo_sha256")
    return f"{name} (`{sha[:8]}…`)" if sha else name


def _cumple(summary: dict) -> bool:
    recall, rate = summary["recall"], summary["tasa_falso_incidencia_suelo_limpio"]
    return (summary["suelo_limpio_total"] > 0 and not summary["no_evaluadas"] and not summary["fallos_tecnicos"]
            and summary["falsos_ok"] == 0 and rate <= MAX_FALSE_INCIDENT_RATE
            and recall is not None and recall >= MIN_RECALL)


def _comparison_row(name: str, s: dict) -> str:
    m, lat = s["matriz"], s["latencia_ms"]
    prf = " / ".join(_pct(s[k]) for k in ("precision", "recall", "f1"))
    speed = f"{lat['p50']:.1f} / {lat['p95']:.1f} ms" if lat else "n/d"
    return (f"| {_model_label(s, name)} | {m['tn'] + m['fp']} / {m['tp'] + m['fn']} | {s['falsos_ok']} | "
            f"{m['fp']} de {s['suelo_limpio_total']} ({_pct(s['tasa_falso_incidencia_suelo_limpio'])}) | {prf} | "
            f"{speed} | {'CUMPLE' if _cumple(s) else 'NO CUMPLE'} |")


def compare_text(summary_v1: dict, summary_v2: dict) -> str:
    """Tabla v1 frente a v2 (formato de docs/hitos/H3-correcciones.md §2) con los datos de dos resumen.json."""
    lines = ["| Modelo | Fotos OK / INC | Falsos OK | Falsas INCIDENCIA en limpio | "
             "Precisión / Recall / F1 | p50 / p95 | Estado |", "| --- | --- | --- | --- | --- | --- | --- |",
             _comparison_row("v1", summary_v1), _comparison_row("v2", summary_v2), "",
             f"Criterio: falsos OK = 0, falsas INCIDENCIA en limpio <= {MAX_FALSE_INCIDENT_RATE:.0%}, "
             f"recall INCIDENCIA >= {MIN_RECALL:.0%}. Se requieren ambas clases, sin ausencias ni fallos técnicos."]
    if (summary_v1.get("metadatos") or {}).get("referencia_suelo") != (summary_v2.get("metadatos") or {}).get("referencia_suelo"):
        lines.append("AVISO: cambia la referencia de suelo. Las diferencias no se pueden atribuir solo al modelo.")
    hashes = {(s.get("metadatos") or {}).get("csv_sha256") for s in (summary_v1, summary_v2)}
    if len(hashes) != 1 or None in hashes:
        lines.append("AVISO: los dos informes NO usan el mismo CSV de validación (o falta su hash): "
                     "la comparación no es válida.")
    return "\n".join(lines) + "\n"


def _compare_command(dirs: Sequence[Path], salida: Path | None, out: Callable[[str], None]) -> int:
    try:
        summaries = [json.loads((Path(d) / "resumen.json").read_text(encoding="utf-8")) for d in dirs]
    except (OSError, ValueError) as error:
        out(f"Error: no se puede leer resumen.json de las carpetas indicadas: {error}")
        return 2
    text = compare_text(*summaries)
    out(text)
    if salida is not None:
        salida.mkdir(parents=True, exist_ok=True)
        (salida / "comparacion.md").write_text(text, encoding="utf-8")
    return 0


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Valida la decisión local contra una referencia humana (sin red).")
    p.add_argument("--referencia", type=Path, help="CSV de referencia humana")
    p.add_argument("--referencia-suelo", type=Path, help="referencia.json o su carpeta, como en la misión")
    p.add_argument("--imagenes", type=Path, help="carpeta con las imágenes del CSV")
    p.add_argument("--modelo-dir", type=Path, default=DEFAULT_MODEL_DIR)
    p.add_argument("--salida", type=Path, default=None, help=f"por defecto {DEFAULT_OUTPUT_DIR}")
    p.add_argument("--confianza-minima", type=float, help="por defecto, umbral_validado del modelo o 0.7")
    p.add_argument("--umbral-oscuridad", type=float, default=DEFAULT_DARK_THRESHOLD)
    p.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S)
    p.add_argument("--comparar", nargs=2, type=Path, metavar=("DIR_V1", "DIR_V2"),
                   help="no valida: compara dos carpetas de salida (resumen.json) y escribe la tabla v1 frente a v2")
    return p


class _ShaRecorder:
    """Envuelve el clasificador y recuerda el SHA-256 del modelo que contestó."""

    def __init__(self, classify: Callable[[Path], object]) -> None:
        self.classify, self.sha = classify, None

    def __call__(self, photo: Path) -> object:
        result = self.classify(photo)
        self.sha = self.sha or getattr(result, "model_sha256", None)
        return result


def main(argv: Sequence[str] | None = None, *, classify: Callable[[Path], object] | None = None,
         out: Callable[[str], None] = print, make_classifier=default_classifier, warmup=default_warm_up) -> int:
    args = _build_parser().parse_args(argv)
    if args.comparar:
        return _compare_command(args.comparar, args.salida, out)
    if not args.referencia or not args.imagenes:
        out("Error: --referencia y --imagenes son obligatorios (salvo con --comparar)")
        return 2
    args.confianza_minima, origin = resolve_min_confidence(args.confianza_minima, args.modelo_dir)
    if not 0 < args.confianza_minima <= 1 or args.timeout <= 0 or args.umbral_oscuridad < 0:
        out("Error: confianza en (0, 1], timeout > 0 y umbral de oscuridad >= 0")
        return 2
    reference = floor_meta = None
    try:
        refs = read_reference(args.referencia)
        source = args.referencia_suelo
        if source:
            if source.is_dir():
                source = source / floor.REFERENCE_FILE
            reference = floor.load_reference(source)
            floor_meta = {"sha256": sha256_file(source), "umbral": reference.threshold, "fotos": reference.n_images}
    except (OSError, ValueError, csv.Error, floor.FloorReferenceError) as error:
        out(f"Error: {error}")
        return 2
    if not args.imagenes.is_dir():
        out(f"Error: no existe la carpeta de imágenes {args.imagenes}")
        return 2
    warm = None
    if classify is None:  # modelo real: se calienta ANTES de medir y la carga se informa aparte
        warm = warmup(args.modelo_dir)
        classify = make_classifier(args.modelo_dir, min_confidence=args.confianza_minima,
                                   dark_threshold=args.umbral_oscuridad, timeout_s=args.timeout)
    recorder = _ShaRecorder(classify)
    results = evaluate(refs, args.imagenes, recorder, min_confidence=args.confianza_minima, reference=reference)
    meta = build_meta(args, recorder.sha, sha256_file(args.referencia), warm)
    meta.update(referencia_suelo=floor_meta, origen_confianza=origin, timeout_s=args.timeout)
    summary = summarize(results, meta)
    report = markdown_report(summary, results)
    paths = write_outputs(args.salida or DEFAULT_OUTPUT_DIR, summary, results, report)
    out(report)
    out("Archivos: " + ", ".join(str(p) for p in paths))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
