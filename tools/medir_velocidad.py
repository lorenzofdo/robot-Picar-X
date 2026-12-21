"""Velocidad real del robot a partir de la telemetría de una misión (sin tocar el robot).

Lee ``datos/telemetria/mision_*.jsonl`` (y ``.1`` si rotó). Toma las muestras en
``DESPLAZAMIENTO`` con distancia ``FRESH`` dentro del alcance fiable del ultrasonido
(``--min-cm``..``--max-cm``), sin repetir la misma lectura, y las parte en tramos
continuos (un hueco de más de ``--hueco-s`` corta el tramo). En cada tramo ajusta una
recta distancia-tiempo por mínimos cuadrados: la pendiente (cambiada de signo) es la
velocidad hacia el obstáculo en cm/s. Da la mediana de los tramos válidos.

Uso: python3 tools/medir_velocidad.py datos/telemetria/mision_XXXX_r1.jsonl [--json]
Para medir: misión en línea (o esperar) con el robot en una recta, de frente a la caja o
una pared a 120-150 cm. El valor sale para la velocidad mandada en ese ensayo
(``--linea-velocidad``; 0,30 por defecto): pásalo a la odometría con
``--velocidad-cm-s V --a-velocidad 0.3``.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from datetime import datetime
from pathlib import Path

MIN_CM = 25.0
MAX_CM = 150.0
GAP_S = 1.0
MIN_SAMPLES = 5
MIN_SPAN_S = 1.5
MIN_R2 = 0.8
ODOMETRY_ASSUMED_CM_S = 6.0  # odometry_tracker.DEFAULT_REFERENCE_CM_S ("ESTIMACIÓN SIN MEDIR")


def _paths(path: Path) -> list[Path]:
    rotated = path.with_name(path.name + ".1")
    return [p for p in (rotated, path) if p.is_file()]


def read_samples(paths: list[Path], *, min_cm: float = MIN_CM, max_cm: float = MAX_CM) -> list[tuple[float, float]]:
    """(segundos, cm) ordenados, sin lecturas repetidas, solo en desplazamiento y con distancia fresca."""
    seen: set[str] = set()
    out: list[tuple[float, float]] = []
    for base in paths:
        for path in _paths(base):
            for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(row, dict) or row.get("phase_label") != "DESPLAZAMIENTO":
                    continue
                if row.get("distance_state") != "FRESH":
                    continue
                stamp, cm = row.get("distance_observed_at"), row.get("distance_cm")
                if not isinstance(stamp, str) or not isinstance(cm, (int, float)) or stamp in seen:
                    continue
                if not (math.isfinite(cm) and min_cm <= cm <= max_cm):
                    continue
                try:
                    t = datetime.fromisoformat(stamp).timestamp()
                except ValueError:
                    continue
                seen.add(stamp)
                out.append((t, float(cm)))
    out.sort()
    return out


def segments(samples: list[tuple[float, float]], gap_s: float = GAP_S) -> list[list[tuple[float, float]]]:
    groups: list[list[tuple[float, float]]] = []
    for sample in samples:
        if not groups or sample[0] - groups[-1][-1][0] > gap_s:
            groups.append([])
        groups[-1].append(sample)
    return groups


def fit(segment: list[tuple[float, float]]) -> dict:
    t0 = segment[0][0]
    xs = [t - t0 for t, _ in segment]
    ys = [cm for _, cm in segment]
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    slope = sxy / sxx if sxx > 0 else 0.0
    ss_tot = sum((y - my) ** 2 for y in ys)
    ss_res = sum((y - (my + slope * (x - mx))) ** 2 for x, y in zip(xs, ys))
    r2 = 1 - ss_res / ss_tot if ss_tot > 0 else 0.0
    return {"muestras": len(segment), "duracion_s": round(xs[-1], 2), "desde_cm": round(ys[0], 1),
            "hasta_cm": round(ys[-1], 1), "velocidad_cm_s": round(-slope, 2), "r2": round(r2, 3)}


def analyse(paths: list[Path], **limits: float) -> dict:
    # Dos rondas son independientes aunque el reloj coincida o el hueco sea corto.
    runs = [read_samples([path], **limits) for path in dict.fromkeys(paths)]
    fits = [fit(s) for samples in runs for s in segments(samples)
            if len(s) >= MIN_SAMPLES and s[-1][0] - s[0][0] >= MIN_SPAN_S]
    valid = [f for f in fits if f["r2"] >= MIN_R2 and f["velocidad_cm_s"] > 0]
    speed = round(statistics.median(f["velocidad_cm_s"] for f in valid), 2) if valid else None
    return {"muestras": sum(map(len, runs)), "tramos": fits, "tramos_validos": len(valid), "velocidad_cm_s": speed,
            "odometria_supuesta_cm_s": ODOMETRY_ASSUMED_CM_S,
            "veredicto": "MEDIDA" if speed is not None else "INCOMPLETO"}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("telemetria", nargs="+", type=Path)
    p.add_argument("--min-cm", type=float, default=MIN_CM)
    p.add_argument("--max-cm", type=float, default=MAX_CM)
    p.add_argument("--json", action="store_true")
    args = p.parse_args(argv)
    result = analyse(args.telemetria, min_cm=args.min_cm, max_cm=args.max_cm)
    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        for i, f in enumerate(result["tramos"], 1):
            print(f"tramo {i}: {f['desde_cm']} → {f['hasta_cm']} cm en {f['duracion_s']} s "
                  f"({f['muestras']} lecturas): {f['velocidad_cm_s']} cm/s, R² {f['r2']}")
        if result["velocidad_cm_s"] is None:
            print("INCOMPLETO: no hay un tramo de avance de al menos 1,5 s con 5 lecturas frescas entre "
                  f"{args.min_cm:g} y {args.max_cm:g} cm. Repite con la caja o la pared a 120-150 cm en recta.")
            return 1
        print(f"Velocidad real: {result['velocidad_cm_s']} cm/s (la odometría suponía "
              f"{ODOMETRY_ASSUMED_CM_S:g} cm/s sin medir). Para usarla: --velocidad-cm-s "
              f"{result['velocidad_cm_s']} --a-velocidad 0.3")
    return 0 if result["velocidad_cm_s"] is not None else 1


if __name__ == "__main__":
    sys.exit(main())
