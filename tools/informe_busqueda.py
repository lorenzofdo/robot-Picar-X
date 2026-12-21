"""Genera evidencia HTML autocontenida de una sesión de búsqueda ya registrada."""
from __future__ import annotations

import argparse
import html
import json
from collections import Counter
from datetime import datetime
from pathlib import Path


def _time(event: dict) -> datetime | None:
    for key in ("recorded_at", "hora", "created_at", "updated_at", "timestamp"):
        try: return datetime.fromisoformat(str(event[key]).replace("Z", "+00:00"))
        except (KeyError, ValueError): continue
    return None


def read_jsonl(session: Path) -> list[dict]:
    events: list[dict] = []
    for path in session.rglob("*.jsonl"):
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                item = json.loads(line)
                if isinstance(item, dict): events.append(item)
            except json.JSONDecodeError: pass
    return sorted(events, key=lambda item: _time(item) or datetime.min)


def _points(events: list[dict]) -> list[tuple[float, float]]:
    points: list[tuple[float, float]] = []
    for event in events:
        source = event.get("odometria") if isinstance(event.get("odometria"), dict) else event
        if isinstance(source.get("x_cm"), (int, float)) and isinstance(source.get("y_cm"), (int, float)):
            points.append((float(source["x_cm"]), float(source["y_cm"])))
    return points


def _stopped_s(events: list[dict]) -> float:
    total = 0.0
    for previous, current in zip(events, events[1:]):
        earlier, later = _time(previous), _time(current)
        state = str(previous.get("motion_state", previous.get("estado", ""))).upper()
        if earlier and later and state in {"HOLD", "STOPPED", "PARAR"}:
            total += max(0.0, (later - earlier).total_seconds())
    return round(total, 2)


def _coverage(session: Path) -> float | None:
    path = session / "robot_mapa.json"
    try:
        grid = json.loads(path.read_text(encoding="utf-8"))
        total = (float(grid["width_cm"]) / float(grid["cell_cm"])) * (float(grid["height_cm"]) / float(grid["cell_cm"]))
        return round(100 * len(grid.get("cells", [])) / total, 2) if total else None
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError):
        return None


def _svg(points: list[tuple[float, float]]) -> str:
    if not points: return '<svg viewBox="0 0 300 180"><text x="10" y="30">Sin trayectoria</text></svg>'
    xs, ys = zip(*points); span = max(max(xs)-min(xs), max(ys)-min(ys), 1.0)
    mapped = [((x-min(xs))*260/span+20, (y-min(ys))*140/span+20) for x, y in points]
    path = " ".join(f"{x:.1f},{y:.1f}" for x, y in mapped)
    return f'<svg viewBox="0 0 300 180"><polyline fill="none" stroke="#1677ff" stroke-width="3" points="{path}"/></svg>'


def build_report(session: Path, output: Path) -> dict:
    events = read_jsonl(session); points = _points(events)
    stopped, coverage = _stopped_s(events), _coverage(session)
    kinds = Counter(str(event.get("event") or event.get("estado") or "muestra") for event in events)
    incidents = [event for event in events if event.get("incident_id")]
    interventions = sum("ACK" in key.upper() or "STOP" in key.upper() for key in kinds)
    rows = "".join(f"<li>{html.escape(key)}: {value}</li>" for key, value in kinds.items())
    incident_rows = "".join(f"<li>{html.escape(str(item.get('incident_id')))} · {html.escape(str(item.get('status', item.get('event'))))}</li>" for item in incidents)
    body = ("<!doctype html><meta charset=utf-8><title>Informe búsqueda H4</title>"
            "<style>body{font-family:sans-serif;max-width:900px;margin:auto}svg{border:1px solid #aaa;width:100%}</style>"
            f"<h1>Informe de búsqueda H4</h1>{_svg(points)}<h2>Métricas</h2><ul><li>Eventos: {len(events)}</li>"
            f"<li>Trayectoria: {len(points)} puntos</li><li>Parado: {stopped} s</li><li>Cobertura: {coverage}%</li><li>Intervenciones humanas: {interventions}</li></ul>"
            f"<h2>Línea de tiempo</h2><ul>{rows}</ul><h2>Incidencias</h2><ul>{incident_rows or '<li>Sin incidencias</li>'}</ul>")
    output.parent.mkdir(parents=True, exist_ok=True); output.write_text(body, encoding="utf-8")
    return {"events": len(events), "trajectory_points": len(points), "incidents": len(incidents), "interventions": interventions,
            "stopped_s": stopped, "coverage_pct": coverage}


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--sesion", type=Path, required=True); parser.add_argument("--salida", type=Path, required=True)
    args = parser.parse_args(); print(json.dumps(build_report(args.sesion, args.salida), ensure_ascii=False)); return 0


if __name__ == "__main__": raise SystemExit(main())
