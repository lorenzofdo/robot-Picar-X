"""Resumen reproducible de una sesión H4 a partir de registros ya existentes.

Este módulo solo lee JSONL y escribe dos informes derivados. No abre red, no
lee la HAT y no inicia ni altera una misión. Las líneas JSON inválidas y los
campos incompletos se omiten y se contabilizan: un informe nunca rellena un
dato que no quedó registrado.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
from collections import Counter, defaultdict
from collections.abc import Iterable, Mapping, Sequence
from datetime import datetime
from pathlib import Path
from typing import Any

SIN_DATOS = "SIN_DATOS"


def _time(value: object) -> datetime | None:
    if not isinstance(value, str):
        return None
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None
    return parsed if parsed.tzinfo is not None else None


def _event_time(event: Mapping[str, Any]) -> datetime | None:
    for key in ("recorded_at", "logged_at", "created_at", "updated_at", "at", "timestamp"):
        value = _time(event.get(key))
        if value is not None:
            return value
    return None


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _text(value: object) -> str | None:
    return value.strip() if isinstance(value, str) and value.strip() else None


def _read_jsonl(paths: Iterable[Path]) -> tuple[list[dict[str, Any]], int]:
    events: list[dict[str, Any]] = []
    bad = 0
    for path in sorted(set(paths)):
        try:
            with path.open("r", encoding="utf-8", errors="replace") as handle:
                for line in handle:
                    if not line.strip():
                        continue
                    try:
                        item = json.loads(line)
                    except (ValueError, RecursionError):
                        bad += 1
                        continue
                    if isinstance(item, dict):
                        events.append(item)
                    else:
                        bad += 1
        except OSError:
            bad += 1
    return events, bad


def _files(session: Path, *names: str) -> list[Path]:
    """Localiza registros conocidos también dentro de ``registros/``."""
    wanted = set(names)
    return sorted(path for path in session.rglob("*.jsonl") if path.name in wanted)


def _telemetry_files(session: Path) -> list[Path]:
    telemetry = session / "telemetria"
    return sorted(telemetry.rglob("*.jsonl")) if telemetry.is_dir() else []


def _state(event: Mapping[str, Any]) -> str | None:
    exploration = event.get("exploracion")
    if isinstance(exploration, Mapping):
        return _text(exploration.get("estado"))
    return (_text(event.get("exploracion_estado")) or _text(event.get("exploration_state"))
            or _text(event.get("estado")))


def _quality(event: Mapping[str, Any]) -> str | None:
    raw = event.get("distance_quality") or event.get("ultrasonic_quality") or event.get("distance_state")
    if isinstance(event.get("distancia"), Mapping):
        distance = event["distancia"]
        raw = distance.get("calidad") or distance.get("quality") or raw
    value = (_text(raw) or "").upper()
    if value in {"OK", "VALID", "FRESH", "VALIDA", "VÁLIDA"}:
        return "OK"
    if value in {"RETENIDA", "HELD", "STALE"}:
        return "RETENIDA"
    if value in {"SIN_DATO", "INVALID", "UNKNOWN", "UNAVAILABLE", "NO_DATA"}:
        return "SIN_DATO"
    return None


def _decision(value: object) -> str | None:
    if isinstance(value, Mapping):
        for key in ("decision", "verdict", "clasificacion", "classification", "es_residuo"):
            if key in value:
                return _decision(value[key])
        return None
    if isinstance(value, bool):
        return "INCIDENCIA" if value else "OK"
    value = (_text(value) or "").upper()
    if value in {"INCIDENCIA", "RESIDUO", "WASTE", "YES", "SI", "SÍ"}:
        return "INCIDENCIA"
    if value in {"OK", "SIN_RESIDUO", "NO", "CLEAN"}:
        return "OK"
    return None


def _percentile(values: Sequence[float], percentage: float) -> float:
    ordered = sorted(values)
    return ordered[max(0, math.ceil(len(ordered) * percentage) - 1)]


def _summary(values: list[float]) -> dict[str, Any] | str:
    if not values:
        return SIN_DATOS
    return {"mediana": round(float(statistics.median(values)), 2),
            "p95": round(_percentile(values, 0.95), 2), "muestras": len(values)}


def _exploration(events: list[dict[str, Any]]) -> dict[str, Any]:
    samples = sorted(((moment, _state(event)) for event in events
                      if (moment := _event_time(event)) is not None and _state(event) is not None),
                     key=lambda item: item[0])
    if not samples:
        return {"porcentaje_tiempo": SIN_DATOS, "esquivas": SIN_DATOS,
                "atascos": SIN_DATOS, "salidas_atasco": SIN_DATOS}
    durations: defaultdict[str, float] = defaultdict(float)
    for (start, state), (end, _) in zip(samples, samples[1:]):
        durations[state] += max(0.0, (end - start).total_seconds())
    total = sum(durations.values())
    percentages: dict[str, float] | str = (dict((state, round(seconds * 100.0 / total, 2))
                                                  for state, seconds in durations.items())
                                           if total > 0 else SIN_DATOS)
    transitions = [(before, after) for (_, before), (_, after) in zip(samples, samples[1:]) if before != after]
    # Se cuentan entradas, no cada muestra repetida del mismo estado.
    esquivas = sum("ESQUIV" in after and "ESQUIV" not in before for before, after in transitions)
    if "ESQUIV" in samples[0][1]:
        esquivas += 1
    atascos = sum("ATASC" in after and "ATASC" not in before for before, after in transitions)
    if "ATASC" in samples[0][1]:
        atascos += 1
    salidas = sum("ATASC" in before and "ATASC" not in after for before, after in transitions)
    return {"porcentaje_tiempo": percentages, "esquivas": esquivas, "atascos": atascos,
            "salidas_atasco": salidas}


def _vision_overrides(events: list[dict[str, Any]]) -> int | str:
    observed = False
    total = 0
    for event in events:
        obstacle = event.get("obstaculo")
        if not isinstance(obstacle, Mapping):
            continue
        observed = True
        source = (_text(obstacle.get("fuente") or obstacle.get("decision_fuente")) or "").lower()
        if obstacle.get("vision_manda") is True or obstacle.get("vision_override") is True or source in {"vision", "camera"}:
            total += 1
    return total if observed else SIN_DATOS


def _odometry_distance(events: list[dict[str, Any]]) -> float | str:
    points: list[tuple[datetime, float, float]] = []
    for event in events:
        moment = _event_time(event)
        odo = event.get("odometria")
        if moment is None or not isinstance(odo, Mapping):
            continue
        x, y = _number(odo.get("x_cm")), _number(odo.get("y_cm"))
        if x is not None and y is not None:
            points.append((moment, x, y))
    if len(points) < 2:
        return SIN_DATOS
    points.sort(key=lambda point: point[0])
    distance = sum(math.hypot(x2 - x1, y2 - y1) for (_, x1, y1), (_, x2, y2) in zip(points, points[1:]))
    return round(distance, 2)


def _incident_metrics(incidents: list[dict[str, Any]], app_events: list[dict[str, Any]]) -> dict[str, Any]:
    created: dict[str, datetime] = {}
    categories: Counter[str] = Counter()
    sources: Counter[str] = Counter()
    collected: list[float] = []
    for event in incidents:
        incident_id = _text(event.get("incident_id"))
        if event.get("event") == "creada" and incident_id:
            when = _event_time(event)
            if when is not None:
                created[incident_id] = when
            categories[_text(event.get("category")) or "SIN_CATEGORIA"] += 1
            sources[_text(event.get("verdict_source")) or "SIN_FUENTE"] += 1
        elif event.get("event") == "estado" and incident_id and _text(event.get("status")) == "retirada":
            when = _event_time(event)
            if when is not None and incident_id in created and when >= created[incident_id]:
                collected.append((when - created[incident_id]).total_seconds())
    acknowledgements: list[float] = []
    for event in app_events:
        incident_id = _text(event.get("incident_id"))
        kind = (_text(event.get("event")) or "").lower()
        when = _event_time(event)
        if incident_id in created and when is not None and when >= created[incident_id] and kind in {"aviso_recibido", "ack", "acknowledged"}:
            acknowledgements.append((when - created[incident_id]).total_seconds())
    return {"por_categoria": dict(categories) if categories else SIN_DATOS,
            "por_verdict_source": dict(sources) if sources else SIN_DATOS,
            "reconocimiento": _summary(acknowledgements), "recogida": _summary(collected)}


def _api_metrics(telemetry: list[dict[str, Any]], api: list[dict[str, Any]]) -> tuple[dict[str, Any] | str, dict[str, int] | str]:
    latency: list[float] = []
    comparisons: Counter[str] = Counter()
    for event in [*telemetry, *api]:
        report = event.get("api_report") if isinstance(event.get("api_report"), Mapping) else event
        value = _number(report.get("latency_ms")) if isinstance(report, Mapping) else None
        if value is not None and value >= 0:
            latency.append(value)
        local = _decision(event.get("local_decision") or event.get("decision_local"))
        remote = _decision(report)
        if local and remote:
            comparisons["acuerdos" if local == remote else "desacuerdos"] += 1
    agreement: dict[str, int] | str = ({"acuerdos": comparisons["acuerdos"], "desacuerdos": comparisons["desacuerdos"]}
                                            if comparisons else SIN_DATOS)
    return _summary(latency), agreement


def build_session_report(session_dir: Path | str) -> dict[str, Any]:
    """Construye datos agregados desde ``session_dir`` sin modificar los registros."""
    session = Path(session_dir)
    telemetry, bad_telemetry = _read_jsonl(_telemetry_files(session))
    incidents, bad_incidents = _read_jsonl(_files(session, "incidencias.jsonl"))
    app, bad_app = _read_jsonl(_files(session, "incidencias_app.jsonl"))
    api, bad_api = _read_jsonl(_files(session, "informes_api.jsonl", "registro_api.jsonl", "registro_api"))
    all_events = [*telemetry, *incidents, *app, *api]
    times = [moment for event in all_events if (moment := _event_time(event)) is not None]
    duration: float | str = round((max(times) - min(times)).total_seconds(), 2) if len(times) >= 2 else SIN_DATOS
    quality = [_quality(event) for event in telemetry]
    ultrasonic: dict[str, int] | str = ({name: quality.count(name) for name in ("OK", "RETENIDA", "SIN_DATO")}
                                         if any(value is not None for value in quality) else SIN_DATOS)
    incident = _incident_metrics(incidents, app)
    api_latency, agreement = _api_metrics(telemetry, api)
    return {
        "version": 1, "duracion_s": duration, "exploracion": _exploration(telemetry),
        "ultrasonido": ultrasonic, "vision_sobrescribe": _vision_overrides(telemetry),
        "incidencias": {"por_categoria": incident["por_categoria"],
                         "por_verdict_source": incident["por_verdict_source"]},
        "acuerdo_local_api": agreement, "api_latencia_ms": api_latency,
        "tiempo_hasta_reconocimiento_s": incident["reconocimiento"],
        "tiempo_hasta_recogida_s": incident["recogida"],
        "distancia_estimada_cm": _odometry_distance(telemetry),
        "lineas_ilegibles": bad_telemetry + bad_incidents + bad_app + bad_api,
    }


def _value(value: Any) -> str:
    return "SIN_DATOS" if value == SIN_DATOS else json.dumps(value, ensure_ascii=False, sort_keys=True)


def _markdown(report: Mapping[str, Any]) -> str:
    return "\n".join((
        "# Informe automático de sesión H4", "", "Datos derivados de JSONL existentes; no se inventan mediciones.", "",
        "| Métrica | Resultado |", "|---|---|",
        f"| Duración (s) | {_value(report['duracion_s'])} |",
        f"| Estados de exploración (%) | {_value(report['exploracion']['porcentaje_tiempo'])} |",
        f"| Esquivas / atascos / salidas | {_value({key: report['exploracion'][key] for key in ('esquivas', 'atascos', 'salidas_atasco')})} |",
        f"| Ultrasonido | {_value(report['ultrasonido'])} |",
        f"| Visión sobrescribe | {_value(report['vision_sobrescribe'])} |",
        f"| Incidencias por categoría | {_value(report['incidencias']['por_categoria'])} |",
        f"| Incidencias por fuente de veredicto | {_value(report['incidencias']['por_verdict_source'])} |",
        f"| Acuerdo local/API | {_value(report['acuerdo_local_api'])} |",
        f"| Latencia API (ms) | {_value(report['api_latencia_ms'])} |",
        f"| Tiempo hasta reconocimiento (s) | {_value(report['tiempo_hasta_reconocimiento_s'])} |",
        f"| Tiempo hasta recogida (s) | {_value(report['tiempo_hasta_recogida_s'])} |",
        f"| Distancia estimada (cm) | {_value(report['distancia_estimada_cm'])} |",
        f"| Líneas ilegibles ignoradas | {_value(report['lineas_ilegibles'])} |", "",
        "`SIN_DATOS` significa que el registro no contiene evidencia suficiente para esa métrica.", "",
    ))


def write_session_report(session_dir: Path | str, output_dir: Path | str | None = None) -> tuple[Path, Path]:
    """Escribe ``informe_sesion.md`` y ``informe_sesion.json`` y devuelve sus rutas."""
    session = Path(session_dir)
    destination = Path(output_dir) if output_dir is not None else session
    destination.mkdir(parents=True, exist_ok=True)
    report = build_session_report(session)
    structured, markdown = destination / "informe_sesion.json", destination / "informe_sesion.md"
    structured.write_text(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    markdown.write_text(_markdown(report), encoding="utf-8")
    return markdown, structured


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Genera un informe H4 desde JSONL ya registrado; no mueve el robot.")
    parser.add_argument("--sesion", type=Path, required=True, help="carpeta de una sesión registrada")
    parser.add_argument("--salida", type=Path, default=None, help="carpeta para los dos informes (por defecto: --sesion)")
    args = parser.parse_args(argv)
    if not args.sesion.is_dir():
        parser.error("--sesion debe ser una carpeta existente")
    markdown, structured = write_session_report(args.sesion, args.salida)
    print(f"Informe creado: {markdown}")
    print(f"Datos estructurados: {structured}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
