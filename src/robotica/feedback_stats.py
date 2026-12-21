"""Estadísticas reproducibles del feedback humano sobre incidencias."""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter, defaultdict
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

INSUFFICIENT = "INSUFICIENTE"
REMOVED = frozenset({"retirada", "recogida", "recogido"})
DISMISSED = frozenset({"descartada", "descartado"})


def read_jsonl(path: Path) -> tuple[list[dict[str, Any]], int]:
    """Lee objetos JSONL y cuenta líneas corruptas sin abortar el análisis."""
    items: list[dict[str, Any]] = []
    broken = 0
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return items, broken
    for line in lines:
        if not line.strip():
            continue
        try:
            item = json.loads(line)
        except (ValueError, RecursionError):
            broken += 1
            continue
        if isinstance(item, dict):
            items.append(item)
        else:
            broken += 1
    return items, broken


def _text(value: object) -> str | None:
    return value.strip() if isinstance(value, str) and value.strip() else None


def _confidence(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        return None
    value = float(value)
    return value if math.isfinite(value) and 0 <= value <= 1 else None


def _human_status(event: Mapping[str, Any]) -> str | None:
    for key in ("status", "estado", "resultado", "event"):
        value = (_text(event.get(key)) or "").lower()
        if value in REMOVED:
            return "RECOGIDA"
        if value in DISMISSED:
            return "DESCARTADA"
    return None


def _decide(value: object) -> str | None:
    if isinstance(value, bool):
        return "INCIDENCIA" if value else "OK"
    value = (_text(value) or "").upper()
    return value if value in {"INCIDENCIA", "OK"} else None


def _precision(rows: list[dict[str, Any]], key: str) -> dict[str, dict[str, float | int]] | str:
    groups: defaultdict[str, list[dict[str, Any]]] = defaultdict(list)
    for row in rows:
        groups[_text(row.get(key)) or "SIN_DATO"].append(row)
    if not groups:
        return INSUFFICIENT
    return {name: {"precision": round(sum(row["human"] == "RECOGIDA" for row in values) / len(values), 4),
                   "n": len(values)} for name, values in sorted(groups.items())}


def _thresholds(rows: list[dict[str, Any]], minimum: int) -> dict[str, float | int] | str:
    values = [row["confidence"] for row in rows if row["confidence"] is not None]
    if len(values) < minimum:
        return f"{INSUFFICIENT} (n={len(values)})"
    dismissed = [row["confidence"] for row in rows if row["human"] == "DESCARTADA" and row["confidence"] is not None]
    removed = [row["confidence"] for row in rows if row["human"] == "RECOGIDA" and row["confidence"] is not None]
    if not dismissed or not removed:
        return f"{INSUFFICIENT} (n={len(values)})"
    low, high = round(max(dismissed), 4), round(min(removed), 4)
    if low >= high:
        return f"{INSUFFICIENT} (n={len(values)}; distribuciones solapadas)"
    return {"low": low, "high": high, "n": len(values)}


def build_feedback_stats(incidents: Iterable[Mapping[str, Any]], app_events: Iterable[Mapping[str, Any]], *,
                         minimum_samples: int = 10) -> dict[str, Any]:
    """Cruza cierres humanos con creaciones de incidencias, sin inferir ausentes."""
    created = {str(row.get("incident_id")): row for row in incidents if row.get("event") == "creada" and row.get("incident_id")}
    statuses: dict[str, str] = {}
    for event in app_events:
        incident_id, status = _text(event.get("incident_id")), _human_status(event)
        if incident_id and status:
            statuses[incident_id] = status
    rows = []
    for incident_id, incident in created.items():
        human = statuses.get(incident_id)
        if human is None:
            continue
        rows.append({"human": human, "category": incident.get("category"),
                     "verdict_source": incident.get("verdict_source") or "LOCAL",
                     "confidence": _confidence(incident.get("confidence")),
                     "local": _decide(incident.get("local_decision") or "INCIDENCIA"),
                     "api": _decide(incident.get("api_decision"))})
    agreement = Counter("acuerdos" if row["local"] == row["api"] else "desacuerdos"
                        for row in rows if row["local"] and row["api"])
    return {"evaluadas": len(rows), "precision_por_categoria": _precision(rows, "category"),
            "precision_por_verdict_source": _precision(rows, "verdict_source"),
            "tramos_confianza": _confidence_bands(rows),
            "acuerdo_local_api": dict(agreement) if agreement else INSUFFICIENT,
            "recomendacion_umbrales": _thresholds(rows, minimum_samples)}


def _confidence_bands(rows: list[dict[str, Any]]) -> dict[str, dict[str, float | int]] | str:
    labeled = [row for row in rows if row["confidence"] is not None]
    for row in labeled:
        row["band"] = "baja" if row["confidence"] < .4 else "media" if row["confidence"] < .7 else "alta"
    return _precision(labeled, "band")


def _markdown(report: Mapping[str, Any]) -> str:
    lines = ["# Estadísticas de feedback de IA", "", "Datos derivados; no se inventan cierres humanos.", ""]
    for key, value in report.items():
        lines.append(f"## {key.replace('_', ' ')}\n\n```json\n{json.dumps(value, ensure_ascii=False, sort_keys=True)}\n```")
    return "\n".join(lines) + "\n"


def write_feedback_stats(report: Mapping[str, Any], output: Path) -> tuple[Path, Path]:
    output.mkdir(parents=True, exist_ok=True)
    markdown, structured = output / "estadisticas_ia.md", output / "estadisticas_ia.json"
    markdown.write_text(_markdown(report), encoding="utf-8")
    structured.write_text(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return markdown, structured


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Resume feedback humano sin modificar incidencias.")
    parser.add_argument("--incidencias", type=Path, default=Path("datos/incidencias.jsonl"))
    parser.add_argument("--app", type=Path, default=Path("datos/incidencias_app.jsonl"))
    parser.add_argument("--salida", type=Path, default=Path("datos"))
    parser.add_argument("--minimo-muestras", type=int, default=10)
    args = parser.parse_args(argv)
    if args.minimo_muestras < 1:
        parser.error("--minimo-muestras debe ser positivo")
    incidents, broken_one = read_jsonl(args.incidencias)
    app, broken_two = read_jsonl(args.app)
    report = build_feedback_stats(incidents, app, minimum_samples=args.minimo_muestras)
    report["lineas_ilegibles"] = broken_one + broken_two
    markdown, structured = write_feedback_stats(report, args.salida)
    print(json.dumps({"markdown": str(markdown), "json": str(structured), "evaluadas": report["evaluadas"]}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
