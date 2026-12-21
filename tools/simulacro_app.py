"""Simulacro local de asignación de incidencias; no abre red ni mueve el robot."""
from __future__ import annotations

import argparse
import json
import random
import sys
import time
from tempfile import TemporaryDirectory
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

from robotica.app_store import AppStore
from robotica.incident_log import IncidentLog
from robotica.zones import parse_zone_map


def _zones():
    return parse_zone_map({"mapa": {"ancho_cm": 300, "alto_cm": 100}, "responsables": [
        {"id": key, "alias": f"Responsable {key}"} for key in ("A", "B", "C")],
        "por_defecto": ["A"], "zonas": [
        {"id": key, "nombre": f"Zona {key}", "x_cm": [index * 100, (index + 1) * 100],
         "y_cm": [0, 100], "responsables": [key]} for index, key in enumerate(("A", "B", "C"))]})


def _add_incidents(path: Path, zones) -> list[str]:
    log, now, ids = IncidentLog(path), datetime.now(timezone.utc), []
    for index, user in enumerate(("A", "B", "C")):
        zone = zones.zones[index]
        result = log.record(decision="INCIDENCIA", confidence=.9, reason="SIMULACRO", category="plastico",
                            station_id="DEMO", now=now, location={"x_cm": index * 100 + 50, "y_cm": 50},
                            zone=zone.zone_id, assignees=(user,), origin="simulacro")
        if not result.ok or result.incident is None: raise RuntimeError(result.reason)
        ids.append(result.incident.incident_id)
    return ids


def run_drill(base: Path, *, seed: int = 1) -> dict[str, object]:
    """Ejecuta tres flujos concurrentes y devuelve métricas reproducibles."""
    if (base / "incidencias.jsonl").exists():
        raise ValueError(f"{base} contiene incidencias.jsonl reales; el simulacro no escribe ahí")
    zones = _zones(); base.mkdir(parents=True, exist_ok=True)
    ids = _add_incidents(base / "incidencias.jsonl", zones)
    store = AppStore(incidents_path=base / "incidencias.jsonl", app_path=base / "app.jsonl", zones=zones)
    rng, now = random.Random(seed), datetime.now(timezone.utc)
    def one(index: int) -> tuple[bool, bool, bool, float]:
        incident_id, assigned = ids[index], "ABC"[index]
        wrong = "ABC"[(index + 1) % 3]
        started = time.monotonic()
        rejected = not store.collect(incident_id, by=wrong, now=now).ok
        acknowledged = store.acknowledge(incident_id, by=assigned, now=now).ok
        rng.random()
        collected = store.collect(incident_id, by=assigned, now=now).ok
        return rejected, acknowledged, collected, (time.monotonic() - started) * 1000
    with ThreadPoolExecutor(max_workers=3) as pool: results = list(pool.map(one, range(3)))
    states = [store.state_of(item) for item in ids]
    response_ms = [row[3] for row in results]
    return {"incidents": len(ids), "duplicates": len(ids) - len(set(ids)), "forbidden_collect_rejected": sum(r[0] for r in results),
            "acknowledged": sum(r[1] for r in results), "collected": sum(r[2] for r in results),
            "robot_can_continue": sum(store.is_acknowledged(item) for item in ids), "states": states,
            "response_mean_ms": round(sum(response_ms) / len(response_ms), 3)}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--salida", type=Path, required=True); parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args(argv)
    if (args.salida.parent / "incidencias.jsonl").exists() or args.salida.name == "incidencias.jsonl":
        print("RECHAZADO: el destino contiene incidencias.jsonl reales", file=sys.stderr); return 2
    with TemporaryDirectory(prefix="simulacro_app_") as work:
        report = run_drill(Path(work), seed=args.seed)
    args.salida.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False)); return 0


if __name__ == "__main__": raise SystemExit(main())
