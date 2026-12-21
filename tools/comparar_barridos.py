"""Compara barridos JSON con bootstrap reproducible, sin ejecutar el robot."""
from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path


LOWER_IS_BETTER = {"contactos", "recuperaciones", "parado_sin_motivo_s", "parado_max_s", "falsas_basuras"}


def _values(data: dict, scenario: str, metric: str) -> list[float]:
    runs = data.get("escenarios", {}).get(scenario, {}).get("ejecuciones", [])
    return [float(row[metric]) for row in runs if isinstance(row.get(metric), (int, float))]


def _bootstrap(before: list[float], after: list[float], samples: int, rng: random.Random) -> tuple[float, float]:
    values = []
    for _ in range(samples):
        left = sum(rng.choice(before) for _ in before) / len(before)
        right = sum(rng.choice(after) for _ in after) / len(after)
        values.append(right - left)
    values.sort()
    return values[int(.025 * samples)], values[max(0, math.ceil(.975 * samples) - 1)]


def _verdict(delta: float, interval: tuple[float, float], lower: bool) -> str:
    low, high = interval
    if low <= 0 <= high:
        return "NO_CONCLUYENTE"
    good = high < 0 if lower else low > 0
    return "MEJORA" if good else "EMPEORA"


def compare(before: dict, after: dict, *, metrics: tuple[str, ...], samples: int = 2000, seed: int = 1) -> dict:
    if samples < 100:
        raise ValueError("bootstrap necesita al menos 100 muestras")
    shared = sorted(set(before.get("escenarios", {})) & set(after.get("escenarios", {})))
    rng = random.Random(seed); result: dict = {}
    for scenario in shared:
        result[scenario] = {}
        for metric in metrics:
            left, right = _values(before, scenario, metric), _values(after, scenario, metric)
            if not left or not right:
                continue
            interval = _bootstrap(left, right, samples, rng)
            delta = sum(right) / len(right) - sum(left) / len(left)
            result[scenario][metric] = {"diferencia_media": round(delta, 4), "ic95": [round(x, 4) for x in interval],
                                        "veredicto": _verdict(delta, interval, metric in LOWER_IS_BETTER)}
    return result


def recommended_seeds(effect: float, deviation: float, power: float) -> int:
    if effect <= 0 or deviation < 0 or not 0 < power < 1:
        raise ValueError("efecto, desviación o potencia no válidos")
    z = 1.96 + (0.84 if power <= .8 else 1.28)
    return max(2, math.ceil(2 * (z * deviation / effect) ** 2))


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("antes", type=Path); parser.add_argument("despues", type=Path)
    parser.add_argument("--metricas", default="contactos,cobertura_pct"); parser.add_argument("--salida", type=Path, required=True)
    parser.add_argument("--muestras", type=int, default=2000); parser.add_argument("--semilla", type=int, default=1)
    args = parser.parse_args(); metrics = tuple(x.strip() for x in args.metricas.split(",") if x.strip())
    result = compare(json.loads(args.antes.read_text()), json.loads(args.despues.read_text()), metrics=metrics, samples=args.muestras, seed=args.semilla)
    args.salida.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    for scenario, rows in result.items():
        for metric, row in rows.items(): print(scenario, metric, row["diferencia_media"], row["ic95"], row["veredicto"])
    return 0


if __name__ == "__main__": raise SystemExit(main())
