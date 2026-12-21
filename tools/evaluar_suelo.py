"""Evalúa offline una función de detección de suelo, sin acceder a la cámara."""

from __future__ import annotations

import argparse
import csv
import importlib
import json
from collections.abc import Callable, Iterable
from pathlib import Path

Assessment = Callable[[bytes, int, int], tuple[bool | None, float]]
Row = tuple[bytes, int, int, str]
VALID_LABELS = frozenset({"libre", "bloqueado", "dudoso"})
MIN_PRECISION = 0.8


def evaluate(rows: Iterable[Row], assess: Assessment, threshold: float | None = None) -> dict[str, float | int]:
    """Calcula la matriz de confusión, ignorando las etiquetas dudosas."""
    counts = {name: 0 for name in ("true_positive", "true_negative", "false_positive", "false_negative", "nonconclusive")}
    total = 0
    for rgb, width, height, label in rows:
        total += 1
        decision, score = assess(rgb, width, height)
        if threshold is not None and decision is not None:
            decision = score >= threshold
        if decision is None or label == "dudoso":
            counts["nonconclusive"] += 1
        elif label == "bloqueado":
            counts["true_positive" if decision else "false_negative"] += 1
        elif label == "libre":
            counts["false_positive" if decision else "true_negative"] += 1
    decisive = counts["true_positive"] + counts["false_positive"]
    blocked = counts["true_positive"] + counts["false_negative"]
    counts["precision_blocked"] = round(counts["true_positive"] / decisive, 4) if decisive else 0.0
    counts["recall_blocked"] = round(counts["true_positive"] / blocked, 4) if blocked else 0.0
    counts["nonconclusive_pct"] = round(100 * counts["nonconclusive"] / total, 2) if total else 0.0
    return counts


def threshold_sweep(rows: Iterable[Row], assess: Assessment, thresholds: Iterable[float]) -> dict[str, float | int] | None:
    """Elige el umbral con mayor recall y precisión de bloqueado >= 80 %."""
    data = list(rows)
    candidates = []
    for threshold in thresholds:
        report = evaluate(data, assess, threshold)
        if report["precision_blocked"] >= MIN_PRECISION:
            candidates.append({**report, "threshold": threshold})
    return max(candidates, key=lambda item: (item["recall_blocked"], -item["threshold"]), default=None)


def _load_assessor(path: str) -> Assessment:
    module_name, separator, name = path.partition(":")
    if not separator:
        raise ValueError("--funcion debe tener formato paquete.modulo:funcion")
    function = getattr(importlib.import_module(module_name), name, None)
    if not callable(function):
        raise ValueError("la función indicada no es invocable")
    return function


def _load_rows(csv_path: Path) -> list[Row]:
    try:
        from PIL import Image
    except ImportError as error:
        raise RuntimeError("Pillow no está instalado; evaluación omitida") from error
    rows: list[Row] = []
    with csv_path.open(encoding="utf-8", newline="") as handle:
        for record in csv.DictReader(handle):
            label = record.get("etiqueta", "")
            image_path = csv_path.parent / record.get("archivo", "")
            if label in VALID_LABELS and image_path.is_file():
                with Image.open(image_path) as image:
                    rgb = image.convert("RGB")
                    rows.append((rgb.tobytes(), rgb.width, rgb.height, label))
    return rows


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Evalúa un detector offline; no abre la cámara.")
    parser.add_argument("--etiquetas", required=True, type=Path)
    parser.add_argument("--funcion", required=True)
    args = parser.parse_args(argv)
    try:
        report = evaluate(_load_rows(args.etiquetas), _load_assessor(args.funcion))
    except (OSError, RuntimeError, ValueError, ImportError) as error:
        print(f"EVALUACIÓN_OMITIDA: {error}")
        return 2
    print(json.dumps(report, ensure_ascii=False, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
