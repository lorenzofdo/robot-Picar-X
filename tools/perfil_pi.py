"""Perfilador sintético del coste de cálculo; no abre hardware ni mueve motores."""
from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def _percentile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    low, high = int(index), min(len(ordered) - 1, int(index) + 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (index - low)


def summarise(samples: dict[str, list[float]]) -> dict[str, dict[str, float | str]]:
    result: dict[str, dict[str, float | str]] = {}
    for name, values in samples.items():
        if not values:
            continue
        maximum = max(values)
        # Umbral 500 ms: aproximación propia. En teleop.py el watchdog no es una
        # constante única (max(WATCHDOG_PERIODS / loop_hz, WATCHDOG_MIN_S)), así que no se importa.
        result[name] = {"p50_ms": round(statistics.median(values), 3), "p95_ms": round(_percentile(values, .95), 3),
                        "p99_ms": round(_percentile(values, .99), 3), "max_ms": round(maximum, 3),
                        "veredicto": "SUPERA_WATCHDOG" if maximum > 500 else "SUPERA_50MS" if maximum > 50 else "OK"}
    return result


def measure(name: str, action, cycles: int) -> tuple[str, list[float]]:
    values = []
    for _ in range(cycles):
        start = time.perf_counter_ns(); action(); values.append((time.perf_counter_ns() - start) / 1_000_000)
    return name, values


def synthetic_actions() -> dict[str, object]:
    from robotica.search_map import SearchMap
    from robotica.progress_monitor import ProgressMonitor
    grid, progress = SearchMap(), ProgressMonitor()
    return {"mapa": lambda: grid.update((0.0, 0.0, 0.0), 100.0, "VALID"),
            "progreso": lambda: progress.update(0.0, 2.0, True, 100.0)}


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--ciclos", type=int, default=1000); parser.add_argument("--salida", type=Path, required=True)
    args = parser.parse_args(); actions = synthetic_actions()
    report = summarise(dict(measure(name, action, args.ciclos) for name, action in actions.items()))
    args.salida.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False)); return 0


if __name__ == "__main__": raise SystemExit(main())
