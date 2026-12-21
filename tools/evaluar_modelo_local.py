"""Evalúa clasificaciones locales etiquetadas sin ordenar movimiento."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Callable


def labelled_samples(root: Path) -> list[tuple[Path, str]]:
    """Fotos bajo `categoria/`, ordenadas para informes reproducibles."""
    allowed = {".jpg", ".jpeg", ".png"}
    return [(path, path.parent.name) for path in sorted(root.glob("*/*")) if path.suffix.lower() in allowed]


def _choice(scores: dict[str, float]) -> tuple[str, float]:
    return max(scores.items(), key=lambda item: item[1])


def _thresholds(records: list[tuple[str, str, float]]) -> dict[str, dict[str, float]]:
    output: dict[str, dict[str, float]] = {}
    for label in sorted({item[0] for item in records}):
        correct = [value for truth, predicted, value in records if truth == label and predicted == label]
        safe = sum(correct) / len(correct) if correct else 1.0
        output[label] = {"seguro": round(safe, 3), "dudoso": round(max(.0, safe - .2), 3), "no_basura": .2}
    return output


def evaluate(samples: list[tuple[Path, str]], classify: Callable[[Path], dict[str, float]]) -> dict:
    matrix: dict[str, dict[str, int]] = {}; records: list[tuple[str, str, float]] = []; latencies = []
    for path, truth in samples:
        started = time.perf_counter(); predicted, confidence = _choice(classify(path)); latencies.append((time.perf_counter() - started) * 1000)
        matrix.setdefault(truth, {})[predicted] = matrix.setdefault(truth, {}).get(predicted, 0) + 1
        records.append((truth, predicted, float(confidence)))
    return {"matrix": matrix, "samples": len(records), "latency_mean_ms": round(sum(latencies) / len(latencies), 3) if latencies else None,
            "thresholds": _thresholds(records)}


def _classifier(model_dir: Path):
    from robotica.vision_model import TfliteImageClassifier
    model = TfliteImageClassifier(model_dir / "model.tflite", model_dir / "labels.txt")
    return model.classify


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--dataset", type=Path, required=True); parser.add_argument("--modelo", type=Path, default=Path("models")); parser.add_argument("--salida", type=Path, required=True)
    args = parser.parse_args(); samples = labelled_samples(args.dataset)
    try: report = evaluate(samples, _classifier(args.modelo))
    except RuntimeError as error: parser.error(f"modelo opcional no disponible: {error}")
    args.salida.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"); print(json.dumps(report, ensure_ascii=False)); return 0


if __name__ == "__main__": raise SystemExit(main())
