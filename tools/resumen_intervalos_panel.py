#!/usr/bin/env python3
"""Resume el intervalo de sondeo del panel (datos/telemetria/mision_<id>_panel_intervalos.jsonl).

Cada línea es un lote que envía el navegador cada 5 s (web_panel.handle_intervals):
{recibido_en, instance_id, n, media_ms, p50_ms, p95_ms, max_ms, perdidas, nominal_ms}.
Los percentiles no se pueden fusionar con exactitud; se usa el mismo criterio que el informe de la misión:
  p50     = mediana de las p50 de los lotes
  p95     = el PEOR p95 de los lotes (conservador)
  máximo  = el máximo de los lotes
Veredicto "≤1 s": PASA si se registró al menos un intervalo y el máximo observado
es <= 1000 ms. El p95 y las pérdidas se muestran como diagnóstico.
Salida: 0 PASA, 1 NO PASA, 2 INCONCLUSO o error de lectura.
Solo biblioteca estándar.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any, Sequence

LIMITE_MS = 1000.0
CLAVES = ("n", "p50_ms", "p95_ms", "max_ms", "perdidas")


def _numero(valor: Any) -> float | None:
    if isinstance(valor, bool) or not isinstance(valor, (int, float)) or not math.isfinite(valor):
        return None
    return float(valor)


def leer_lotes(archivo: Path) -> list[dict[str, float]]:
    lotes = []
    with archivo.open(encoding="utf-8", errors="replace") as fh:
        for linea in fh:
            try:
                dato = json.loads(linea)
            except ValueError:
                continue
            if not isinstance(dato, dict):
                continue
            valores = {k: _numero(dato.get(k)) for k in CLAVES}
            if any(v is None for v in valores.values()) or valores["n"] < 0 or valores["perdidas"] < 0:
                continue
            lotes.append(valores)
    return lotes


def resumir(lotes: Sequence[dict[str, float]]) -> dict[str, float]:
    con_datos = sorted(l["p50_ms"] for l in lotes if l["n"] > 0)
    mitad = len(con_datos) // 2
    if not con_datos:
        p50 = 0.0
    elif len(con_datos) % 2:
        p50 = con_datos[mitad]
    else:
        p50 = (con_datos[mitad - 1] + con_datos[mitad]) / 2
    return {"n": sum(l["n"] for l in lotes), "lotes": len(lotes), "p50": p50,
            "p95": max((l["p95_ms"] for l in lotes if l["n"] > 0), default=0.0),
            "max": max((l["max_ms"] for l in lotes if l["n"] > 0), default=0.0),
            "perdidas": sum(l["perdidas"] for l in lotes)}


def _fmt(v: float) -> str:
    return f"{v:.1f}".rstrip("0").rstrip(".")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Resumen del intervalo de sondeo del panel (p50, p95, máx, n).")
    parser.add_argument("--archivo", required=True, type=Path,
                        help="datos/telemetria/mision_<id>_panel_intervalos.jsonl")
    args = parser.parse_args(argv)
    if not args.archivo.is_file():
        print(f"Error: No existe {args.archivo}.", file=sys.stderr)
        return 2
    try:
        lotes = leer_lotes(args.archivo)
    except OSError as exc:
        print(f"Error: no se pudo leer {args.archivo}: {exc}", file=sys.stderr)
        return 2
    if not lotes:
        print(f"Error: {args.archivo} sin lotes válidos.", file=sys.stderr)
        return 2
    r = resumir(lotes)
    print(f"Lotes: {int(r['lotes'])}")
    print(f"n: {int(r['n'])}")
    if r["n"] == 0:
        print(f"pérdidas: {int(r['perdidas'])}")
        print("≤1 s: INCONCLUSO (sin intervalos medidos)")
        return 2
    pasa = r["max"] <= LIMITE_MS
    print(f"p50: {_fmt(r['p50'])} ms (mediana de las p50 de los lotes)")
    print(f"p95: {_fmt(r['p95'])} ms (peor p95 de los lotes)")
    print(f"máximo: {_fmt(r['max'])} ms")
    print(f"pérdidas: {int(r['perdidas'])}")
    print(f"≤1 s: {'PASA' if pasa else 'NO PASA'} (criterio: máximo <= {_fmt(LIMITE_MS)} ms)")
    return 0 if pasa else 1


if __name__ == "__main__":
    sys.exit(main())
