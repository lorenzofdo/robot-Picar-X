#!/usr/bin/env python3
"""Puerta de aceptación del modelo v2 frente al v1 sobre las MISMAS fotos reales.

    scripts/evaluate_real_photos.sh --fotos validacion_real --modelo models/v1 --salida datos/eval_v1
    scripts/evaluate_real_photos.sh --fotos validacion_real --modelo models/v2 --salida datos/eval_v2
    python3 tools/comparar_modelos.py --v1 datos/eval_v1/evaluacion.json --v2 datos/eval_v2/evaluacion.json

Criterios (declarados ANTES de mirar los resultados; ver docs/MODELO_V2.md):

1. v2 con 0 falsos OK (residuo que el robot daría por limpio).
2. Acierto de la decisión OK/INCIDENCIA de v2 >= v1 y >= 80 %.
3. Latencia p95 de v2 <= v1 (misma máquina).

Falla cerrado: si los dos JSON no cubren exactamente las mismas fotos, son el
mismo modelo (mismo SHA-256) o falta alguna métrica, no hay veredicto (código 2).
Código 0 = ACEPTADO, 1 = RECHAZADO. Solo biblioteca estándar; no toca los modelos.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

MIN_DECISION_ACCURACY = 0.80
MAX_FALSE_OK = 0


def _number(value: object, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"falta la métrica {what} o no es un número")
    return float(value)


def _p95(values: list[float]) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    return ordered[max(1, math.ceil(0.95 * len(ordered))) - 1]


def _metrics(data: object, name: str) -> dict:
    if not isinstance(data, dict) or not isinstance(data.get("resumen"), dict):
        raise ValueError(f"{name}: no es un evaluacion.json de real_photo_eval")
    summary = data["resumen"]
    decision = summary.get("decision") if isinstance(summary.get("decision"), dict) else {}
    latency = summary.get("latencia_ms") if isinstance(summary.get("latencia_ms"), dict) else {}
    photos = data.get("fotos") if isinstance(data.get("fotos"), list) else []
    totals = [float(p["total_ms"]) for p in photos
              if isinstance(p, dict) and isinstance(p.get("total_ms"), (int, float))]
    return {
        "falsos_ok": _number(decision.get("falsos_ok"), f"{name}.decision.falsos_ok"),
        "acierto": _number(decision.get("acierto"), f"{name}.decision.acierto"),
        "p95": _number(latency.get("p95"), f"{name}.latencia_ms.p95"),
        "sha": summary.get("modelo_sha256"),
        "fotos": sorted(str(p.get("foto")) for p in photos if isinstance(p, dict)),
        "total_p95": _p95(totals),
    }


def compare(v1: object, v2: object) -> dict:
    """Veredicto {aceptado, criterios[...]}; ValueError si la comparación no es válida."""
    old, new = _metrics(v1, "v1"), _metrics(v2, "v2")
    if not old["fotos"] or old["fotos"] != new["fotos"]:
        raise ValueError("v1 y v2 no se evaluaron sobre exactamente las mismas fotos")
    if old["sha"] and old["sha"] == new["sha"]:
        raise ValueError("v1 y v2 tienen el mismo SHA-256: es el mismo modelo")
    criteria = [
        {"nombre": "falsos OK de v2 = 0", "v1": old["falsos_ok"], "v2": new["falsos_ok"],
         "ok": new["falsos_ok"] <= MAX_FALSE_OK},
        {"nombre": "acierto decisión v2 >= v1", "v1": old["acierto"], "v2": new["acierto"],
         "ok": new["acierto"] >= old["acierto"]},
        {"nombre": f"acierto decisión v2 >= {MIN_DECISION_ACCURACY:.0%}", "v1": old["acierto"],
         "v2": new["acierto"], "ok": new["acierto"] >= MIN_DECISION_ACCURACY},
        {"nombre": "latencia p95 v2 <= v1", "v1": old["p95"], "v2": new["p95"], "ok": new["p95"] <= old["p95"]},
    ]
    return {"aceptado": all(c["ok"] for c in criteria), "criterios": criteria, "fotos": len(new["fotos"]),
            "total_ms_p95": {"v1": old["total_p95"], "v2": new["total_p95"]}}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Puerta de aceptación v1 -> v2 (fotos reales, falla cerrado).")
    parser.add_argument("--v1", type=Path, required=True, help="evaluacion.json del modelo en servicio")
    parser.add_argument("--v2", type=Path, required=True, help="evaluacion.json del modelo candidato")
    args = parser.parse_args(argv)
    try:
        verdict = compare(*(json.loads(p.read_text(encoding="utf-8")) for p in (args.v1, args.v2)))
    except (OSError, ValueError) as error:
        print(f"SIN VEREDICTO: {error}", file=sys.stderr)
        return 2
    for item in verdict["criterios"]:
        print(f"[{'OK' if item['ok'] else 'FALLA'}] {item['nombre']}: v1={item['v1']:g} v2={item['v2']:g}")
    totals = verdict["total_ms_p95"]
    print(f"total_ms p95 (validación+brillo+inferencia): v1={totals['v1']} v2={totals['v2']}")
    print(f"{'ACEPTADO' if verdict['aceptado'] else 'RECHAZADO'} ({verdict['fotos']} fotos)")
    return 0 if verdict["aceptado"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
