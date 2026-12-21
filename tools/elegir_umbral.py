"""Elige el umbral de confianza del modelo con la validación (una inferencia por imagen).

Pasa cada imagen del CSV de validación UNA vez por el modelo y reconstruye la decisión
para cada umbral de 0,50 a 0,99 (pasos de 0,01): OK solo si la clase ganadora es
``sin_residuo``, la foto no falló técnicamente (oscura, modelo...) y la confianza >= umbral.
Elige el umbral MÍNIMO con falsos OK = 0, falsa INCIDENCIA en suelo limpio <= 10 % y
recall de INCIDENCIA >= 90 %. Si ninguno cumple sale con código 1 y lo explica, sin tocar
nada. Si cumple, escribe ``umbral_validado`` y ``sha256_validacion`` (SHA-256 del CSV) en el
``metadata.json`` de la carpeta del modelo.

Nunca usa fotos de entrenamiento: se niega si el SHA-256 de alguna imagen de validación
está en el ``manifest.json`` del reentrenamiento (tools/preparar_dataset_v2.py).
No sube umbrales por su cuenta: solo informa de lo que mide la validación.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Sequence

ROOT = Path(__file__).resolve().parents[1]
for _path in (ROOT / "src", Path(__file__).resolve().parent):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import validar_modelo_escenas as validar  # noqa: E402

THRESHOLD_FIRST, THRESHOLD_COUNT = 50, 50  # centésimas: 0,50 ... 0,99
SWEEP_BASE_CONFIDENCE = 0.01  # confianza mínima casi nula: la clase ganadora decide, el umbral se aplica luego


@dataclass(frozen=True)
class Sample:
    human: str
    name: str
    base_ok: bool        # clase ganadora sin_residuo y sin fallo técnico
    confidence: float


def thresholds() -> list[float]:
    return [round((THRESHOLD_FIRST + i) / 100, 2) for i in range(THRESHOLD_COUNT)]


def _is_technical(result: object) -> bool:
    return str(getattr(result, "reason", "")).split(":", 1)[0] in validar.TECHNICAL_FAILURES


def collect(refs, images_dir: Path, classify: Callable[[Path], object]) -> list[Sample]:
    samples = []
    for ref in refs:
        result = classify(Path(images_dir) / ref.archivo)
        base_ok = getattr(result, "decision", "") == validar.DECISION_OK and not _is_technical(result)
        samples.append(Sample(ref.etiqueta_humana, ref.archivo, base_ok, float(getattr(result, "confidence", 0.0))))
    return samples


def decide(sample: Sample, threshold: float) -> str:
    return validar.DECISION_OK if sample.base_ok and sample.confidence >= threshold else validar.DECISION_INCIDENCIA


def sweep(samples: Sequence[Sample]) -> list[dict]:
    clean = [s for s in samples if s.human == validar.DECISION_OK]
    dirty = [s for s in samples if s.human == validar.DECISION_INCIDENCIA]
    rows = []
    for threshold in thresholds():
        false_ok = sum(decide(s, threshold) == validar.DECISION_OK for s in dirty)
        false_inc = sum(decide(s, threshold) == validar.DECISION_INCIDENCIA for s in clean)
        rate = false_inc / len(clean) if clean else 0.0
        recall = (len(dirty) - false_ok) / len(dirty) if dirty else None
        rows.append({"umbral": threshold, "falsos_ok": false_ok, "falsa_incidencia": false_inc,
                     "tasa_falsa_incidencia": rate, "recall": recall,
                     "cumple": (false_ok == 0 and rate <= validar.MAX_FALSE_INCIDENT_RATE
                                and recall is not None and recall >= validar.MIN_RECALL)})
    return rows


def choose(rows: Sequence[dict]) -> dict | None:
    return next((row for row in rows if row["cumple"]), None)


def _fmt_row(row: dict) -> str:
    recall = "n/d" if row["recall"] is None else f"{row['recall']:.1%}"
    return (f"  {row['umbral']:.2f}  falsos OK {row['falsos_ok']:3d}  falsa INC limpio "
            f"{row['tasa_falsa_incidencia']:.1%}  recall {recall}  {'CUMPLE' if row['cumple'] else '-'}")


def explain_failure(rows: Sequence[dict]) -> str:
    best = min(rows, key=lambda r: (r["falsos_ok"], r["tasa_falsa_incidencia"]))
    return ("Ningún umbral entre 0.50 y 0.99 cumple a la vez: falsos OK = 0, falsa INCIDENCIA en limpio <= "
            f"{validar.MAX_FALSE_INCIDENT_RATE:.0%} y recall >= {validar.MIN_RECALL:.0%}. "
            f"El más cercano ({best['umbral']:.2f}) tiene {best['falsos_ok']} falsos OK y "
            f"{best['tasa_falsa_incidencia']:.1%} de falsa INCIDENCIA. No se modifica metadata.json: "
            "el modelo no está validado; hacen falta más fotos o reentrenar. No se baja el criterio.")


def training_overlap(refs, images_dir: Path, manifest_path: Path) -> list[str]:
    """Nombres de imágenes de validación cuyo SHA-256 aparece en el manifest de entrenamiento."""
    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    trained = {entry["sha256"] for entry in manifest.get("archivos", [])}
    return [r.archivo for r in refs if validar.sha256_file(Path(images_dir) / r.archivo) in trained]


def write_metadata(model_dir: Path, threshold: float, csv_sha256: str) -> None:
    path = Path(model_dir) / "metadata.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    data["umbral_validado"] = threshold
    data["sha256_validacion"] = csv_sha256
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def write_sweep(folder: Path, rows: Sequence[dict]) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / "barrido_umbral.csv"
    with target.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["umbral", "falsos_ok", "falsa_incidencia_en_limpio", "tasa_falsa_incidencia", "recall",
                         "cumple"])
        for r in rows:
            writer.writerow([f"{r['umbral']:.2f}", r["falsos_ok"], r["falsa_incidencia"],
                             f"{r['tasa_falsa_incidencia']:.4f}", "" if r["recall"] is None else f"{r['recall']:.4f}",
                             "SI" if r["cumple"] else "NO"])
    return target


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Elige el umbral mínimo que cumple el criterio de aceptación.")
    p.add_argument("--referencia", type=Path, required=True, help="CSV de validación (referencia humana)")
    p.add_argument("--imagenes", type=Path, required=True, help="carpeta con las fotos de VALIDACIÓN")
    p.add_argument("--modelo-dir", type=Path, required=True, help="carpeta del modelo (con metadata.json)")
    p.add_argument("--manifest", type=Path, help="manifest.json del reentrenamiento (por defecto ../manifest.json)")
    p.add_argument("--sin-manifest", action="store_true", help="no comprueba la contaminación (con aviso)")
    p.add_argument("--salida", type=Path, help="carpeta donde guardar barrido_umbral.csv")
    p.add_argument("--umbral-oscuridad", type=float, default=validar.DEFAULT_DARK_THRESHOLD)
    p.add_argument("--timeout", type=float, default=validar.DEFAULT_TIMEOUT_S)
    return p


def _check_inputs(args, out: Callable[[str], None]):
    """Devuelve las referencias o None tras explicar el error de uso."""
    try:
        refs = validar.read_reference(args.referencia)
    except (OSError, ValueError, csv.Error) as error:
        out(f"Error: {error}")
        return None
    missing = [r.archivo for r in refs if not (args.imagenes / r.archivo).is_file()]
    if missing:
        out("Error: faltan imágenes de validación: " + ", ".join(missing))
        return None
    if not (args.modelo_dir / "metadata.json").is_file():
        out(f"Error: no hay metadata.json en {args.modelo_dir}")
        return None
    manifest = args.manifest or args.modelo_dir.parent / "manifest.json"
    if args.sin_manifest:
        out("AVISO: sin manifest no se puede comprobar que la validación no se usó para entrenar.")
        return refs
    if not manifest.is_file():
        out(f"Error: falta {manifest}; indica --manifest o, bajo tu responsabilidad, --sin-manifest")
        return None
    shared = training_overlap(refs, args.imagenes, manifest)
    if shared:
        out("Error: estas fotos de validación están en el entrenamiento: " + ", ".join(shared))
        return None
    return refs


def main(argv: Sequence[str] | None = None, *, classify: Callable[[Path], object] | None = None,
         out: Callable[[str], None] = print) -> int:
    args = _build_parser().parse_args(argv)
    refs = _check_inputs(args, out)
    if refs is None:
        return 2
    if classify is None:
        validar.default_warm_up(args.modelo_dir)
        classify = validar.default_classifier(args.modelo_dir, min_confidence=SWEEP_BASE_CONFIDENCE,
                                              dark_threshold=args.umbral_oscuridad, timeout_s=args.timeout)
    rows = sweep(collect(refs, args.imagenes, classify))
    for row in rows:
        out(_fmt_row(row))
    if args.salida:
        out(f"Barrido: {write_sweep(args.salida, rows)}")
    chosen = choose(rows)
    if chosen is None:
        out(explain_failure(rows))
        return 1
    write_metadata(args.modelo_dir, chosen["umbral"], validar.sha256_file(args.referencia))
    out(f"Umbral validado: {chosen['umbral']:.2f} (escrito en {args.modelo_dir / 'metadata.json'})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
