"""Analiza la telemetria JSONL del banco 7.A (``--telemetria`` de la busqueda) sin actuar sobre el robot.

Criterios (GUIA_PRUEBAS_H4.md 7.A.b/c): ningun tramo de marcha atras > 1 s seguido, pausa >= 0,3 s entre tramos,
marcha atras SIN huella <= 3 s en cualquier ventana de 40 s (la marcha atras POR LA HUELLA, ``por_huella``, no consume
presupuesto, pero su tramo tambien debe ser <= 1 s), y ninguna orden AVANZAR/GIRAR con velocidad > 0 con precipicio.
Veredicto PASA / NO PASA / INCOMPLETO (faltan campos criticos o no hay ninguna parada medida: no se afirma que pase).
Los registros se escriben al cambiar algo y como latido; el fin de un tramo se conoce por el siguiente registro, asi que
las duraciones tienen la resolucion del bucle (~0,05 s): ``--tolerancia`` (0,1 s) se suma a cada limite.
Si existe ``<ruta>.1`` (rotacion) se lee tambien.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

MAX_TRAMO_S = 1.0
MIN_PAUSA_S = 0.3
MAX_VENTANA_S = 3.0
VENTANA_S = 40.0
TOLERANCIA_S = 0.1
REVERSE = "RETROCEDER"


def _read(path: Path) -> list[dict]:
    items = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            item = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(item, dict) and isinstance(item.get("t"), (int, float)) and not isinstance(item["t"], bool):
            items.append(item)
    return items


def load_events(path: Path) -> list[dict]:
    backup = path.with_name(path.name + ".1")
    events = (_read(backup) if backup.exists() else []) + _read(path)
    return sorted(events, key=lambda item: item["t"])


def _speed(item: dict) -> float:
    try:
        return float(item.get("speed") or 0)
    except (TypeError, ValueError):
        return 0.0


def _is_reverse(item: dict) -> bool:
    return item.get("action") == REVERSE and abs(_speed(item)) > 0


def reverse_spans(events: list[dict]) -> list[dict]:
    """Tramos continuos de marcha atras: ``{start, end, segments:[(inicio, fin, por_huella)]}``."""
    spans: list[dict] = []
    current: dict | None = None
    for item in events:
        if _is_reverse(item):
            huella = bool(item.get("por_huella"))
            if current is None:
                current = {"start": item["t"], "end": item["t"], "segments": [[item["t"], item["t"], huella]]}
                spans.append(current)
            elif current["segments"][-1][2] != huella:
                current["segments"][-1][1] = item["t"]
                current["segments"].append([item["t"], item["t"], huella])
        elif current is not None:
            current["end"] = current["segments"][-1][1] = item["t"]
            current = None
    if current is not None and events:
        current["end"] = current["segments"][-1][1] = events[-1]["t"]
    return spans


def analyse(events: list[dict], *, tolerance_s: float = TOLERANCIA_S, max_stop_s: float | None = None) -> dict:
    located: dict[str, int] = {}
    for item in events:
        if item.get("event") == "incidencia":
            located[str(item.get("metodo"))] = located.get(str(item.get("metodo")), 0) + 1
    events = [item for item in events if item.get("event") != "incidencia"]  # anotaciones: no son ordenes a motores
    spans = reverse_spans(events)
    durations = [round(span["end"] - span["start"], 3) for span in spans]
    budget = [(a, b) for span in spans for a, b, huella in span["segments"] if not huella]
    footprint_s = round(sum(b - a for span in spans for a, b, huella in span["segments"] if huella), 3)
    window_total, window_count = _max_reverse_window(budget)
    pauses = [round(spans[i + 1]["start"] - spans[i]["end"], 3) for i in range(len(spans) - 1)]
    short_pauses = [p for p in pauses if p < MIN_PAUSA_S - tolerance_s]
    unsafe = [item["t"] for item in events if item.get("action") in {"AVANZAR", "GIRAR"}
              and _speed(item) > 0 and item.get("cliff")]
    stops = [round(item["stop_applied_at"] - item["stop_requested_at"], 3) for item in events
             if isinstance(item.get("stop_requested_at"), (int, float))
             and isinstance(item.get("stop_applied_at"), (int, float))]
    slow_stop = max_stop_s is not None and any(latency > max_stop_s for latency in stops)
    passed = (max(durations, default=0) <= MAX_TRAMO_S + tolerance_s
              and window_total <= MAX_VENTANA_S + tolerance_s * window_count
              and not short_pauses and not unsafe and not slow_stop)
    critical_missing = _critical_missing(events)
    verdict = "NO PASA" if not passed else ("INCOMPLETO" if critical_missing else "PASA")
    return {"veredicto": verdict, "retrocesos_s": durations, "retroceso_max_40s": window_total,
            "retroceso_huella_s": footprint_s, "pausas_s": pauses, "pausas_cortas_s": short_pauses,
            "movimientos_con_precipicio": unsafe, "latencias_parada_s": stops,
            "recuperaciones": sum(int(bool(item.get("recovery"))) for item in events),
            "ayudas": sum(int(bool(item.get("help_requested"))) for item in events),
            "incidencias_por_metodo": located, "sesion_cerrada": any(item.get("event") == "fin" for item in events),
            "campos_faltantes": sorted(_missing_fields(events)), "criticos_faltantes": sorted(critical_missing)}


def _checked(events: list[dict]) -> list[dict]:
    return [item for item in events if item.get("event") != "fin"]  # el registro final solo lleva el resultado


def _critical_missing(events: list[dict]) -> set[str]:
    """Campos sin los que no se puede afirmar que la prueba pase."""
    if not events:
        return {"eventos"}
    checked = _checked(events)
    missing = {key for key in ("action", "speed", "cliff") if any(key not in event for event in checked)}
    missing |= {key for key in ("stop_requested_at", "stop_applied_at") if not any(key in event for event in events)}
    return missing


def _missing_fields(events: list[dict]) -> set[str]:
    expected = {"action", "speed", "cliff", "stop_requested_at", "stop_applied_at", "recovery", "help_requested"}
    checked = _checked(events)
    stop_keys = {"stop_requested_at", "stop_applied_at"}
    return {key for key in expected if (not any(key in e for e in events) if key in stop_keys
                                         else any(key not in event for event in checked))}


def _max_reverse_window(spans: list[tuple[float, float]]) -> tuple[float, int]:
    """(maximo de segundos de marcha atras en una ventana de 40 s, nº de tramos que caen en esa ventana)."""
    best, count = 0.0, 0
    for start, _ in spans:
        inside = [(max(a, start), min(b, start + VENTANA_S)) for a, b in spans if b > start and a < start + VENTANA_S]
        total = sum(max(0.0, b - a) for a, b in inside)
        if total > best:
            best, count = total, len(inside)
    return round(best, 3), count


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("telemetria", type=Path)
    parser.add_argument("--salida", type=Path, required=True)
    parser.add_argument("--tolerancia", type=float, default=TOLERANCIA_S, help="resolucion del bucle en s (0,1)")
    parser.add_argument("--max-parada-s", type=float, default=None, help="si se da, una latencia mayor es NO PASA")
    args = parser.parse_args()
    if not args.telemetria.is_file():
        print("INCOMPLETO: no existe el fichero de telemetria")
        return 2
    result = analyse(load_events(args.telemetria), tolerance_s=args.tolerancia, max_stop_s=args.max_parada_s)
    args.salida.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(result["veredicto"])
    return 0 if result["veredicto"] == "PASA" else 1


if __name__ == "__main__":
    raise SystemExit(main())
