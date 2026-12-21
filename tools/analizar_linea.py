"""Analiza registros JSONL de la sonda de línea (o de la misión si incluyen ``gray``).

    python tools/analizar_linea.py datos/linea/sonda_*.jsonl [--calibracion calibracion_grises.json]

Cada línea JSON debe traer ``gray`` (tres lecturas) y, si viene de la sonda,
``classes``, ``steer_deg``, ``state`` y ``reason``. Si faltan (registro de misión),
se recalculan con ``--calibracion`` reproduciendo la política con el tiempo ``t``
(o ``t_s``/``elapsed_s``). Escribe Markdown en la salida estándar. Solo lectura.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Sequence, TextIO

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotica.autonomy import MAX_STEER_DEG  # noqa: E402
from robotica.line_probe import (  # noqa: E402
    LineProbeSession,
    format_summary,
    summarize,
)

SATURATION_WARN_PCT = 20.0
OSCILLATION_WARN_PCT = 30.0
LOSS_WARN = 1
TIME_KEYS = ("t", "t_s", "elapsed_s")
GRAY_KEYS = ("gray", "grises")
REQUIRED_PROBE_KEYS = ("classes", "steer_deg", "speed_factor", "state", "reason")


class AnalysisError(ValueError):
    pass


def _gray_of(raw: dict) -> list | None:
    for key in GRAY_KEYS:
        value = raw.get(key)
        if isinstance(value, list) and len(value) == 3 and all(
                v is None or (isinstance(v, (int, float)) and not isinstance(v, bool)) for v in value):
            return value
    return None


def _time_of(raw: dict) -> float | None:
    for key in TIME_KEYS:
        value = raw.get(key)
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            return float(value)
    return None


def load_records(path: Path, session: LineProbeSession | None) -> tuple[list[dict], int]:
    """Registros normalizados y nº de líneas descartadas."""
    records: list[dict] = []
    skipped = 0
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError as exc:
        raise AnalysisError(f"no se pudo leer {path}: {exc}") from None
    for text in lines:
        if not text.strip():
            continue
        try:
            raw = json.loads(text)
        except json.JSONDecodeError:
            skipped += 1
            continue
        record = _normalize(raw, session) if isinstance(raw, dict) else None
        if record is None:
            skipped += 1
        else:
            records.append(record)
    return records, skipped


def _normalize(raw: dict, session: LineProbeSession | None) -> dict | None:
    gray = _gray_of(raw)
    t = _time_of(raw)
    if gray is None or t is None:
        return None
    if all(key in raw for key in REQUIRED_PROBE_KEYS):
        record = {**raw, "gray": gray, "t": t}
        return record if _is_valid_probe_record(record) else None
    return session.step(gray, t) if session is not None else None


def _is_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _is_valid_probe_record(record: dict) -> bool:
    classes = record.get("classes")
    return (isinstance(classes, list) and len(classes) == 3
            and all(isinstance(c, str) for c in classes)
            and _is_number(record.get("steer_deg")) and _is_number(record.get("speed_factor"))
            and isinstance(record.get("state"), str) and "reason" in record)


def duration_by_sessions(records: Sequence[dict]) -> float:
    """Suma de duraciones; cada salto atrás de ``t`` abre una sesión nueva (nunca negativa)."""
    total, start, last = 0.0, None, None
    for r in records:
        t = float(r["t"])
        if last is not None and t < last:
            total += last - start
            start = t
        elif start is None:
            start = t
        last = t
    return total + (last - start if last is not None else 0.0)


def recommendations(summary: dict) -> list[str]:
    tips: list[str] = []
    if summary["samples"] == 0:
        return tips
    if summary["saturation_pct"] >= SATURATION_WARN_PCT:
        tips.append(f"El giro satura (≥85 % de ±{MAX_STEER_DEG:g}°) el {summary['saturation_pct']:.0f} % del tiempo: "
                    "curva demasiado cerrada para el robot o kp demasiado alto.")
    if summary["sign_change_pct"] >= OSCILLATION_WARN_PCT:
        tips.append(f"El signo del giro cambia en el {summary['sign_change_pct']:.0f} % de las muestras: "
                    "oscilación; sube kd o baja kp (o revisa el ruido del sensor).")
    if summary["line_losses"] >= LOSS_WARN:
        tips.append(f"Hubo {summary['line_losses']} pérdidas de línea: revisa curva (radio >= 40 cm), "
                    "ancho de cinta y altura de los sensores.")
    if summary["invalid_samples"]:
        tips.append("Hay lecturas inválidas: revisa cableado y --grises.")
    runs = summary.get("all_line_runs", 0)
    if runs > 1:
        tips.append(f"Los tres sensores vieron LÍNEA a la vez {runs} veces: con la bahía en cruce, cada vez que no "
                    "sea la banda (curva, sombra, cruce) daría bahía. Si solo pasaste una vez por la banda, usa "
                    "--bahia-min-marcha-s (s de marcha antes de la banda) o suaviza la curva.")
    if runs:
        tips.append(f"Banda en cruce: tramo más largo {summary.get('all_line_max_s', 0.0):.2f} s con los tres en "
                    "LÍNEA; --bahia-confirmacion-s debe ser menor (p. ej. la mitad) para no pasarse la bahía.")
    if not summary["stations"] and not runs:
        tips.append("No se detectó la bahía: pasa los tres sensores por la banda (marca: recalibra con "
                    "--con-marca; banda negra: modo cruce).")
    if not tips:
        tips.append("Sin incidencias en estos datos.")
    return tips


def render_markdown(name: str, summary: dict, skipped: int) -> str:
    lines = [f"## {name}", ""]
    lines += [f"- {line}" for line in format_summary(summary) if not line.startswith("AVISO")]
    if skipped:
        lines.append(f"- Registros inválidos (mal formados, sin lecturas/tiempo o con campos no numéricos): {skipped}")
    lines += ["", "### Recomendaciones", ""]
    lines += [f"- {tip}" for tip in [*(f"AVISO: {w}" for w in summary["warnings"]), *recommendations(summary)]]
    return "\n".join(lines) + "\n"


def main(argv: Sequence[str] | None = None, stdout: TextIO | None = None) -> int:
    out = stdout if stdout is not None else sys.stdout
    parser = argparse.ArgumentParser(description="Resumen y recomendaciones de registros de la sonda de línea.")
    parser.add_argument("registros", nargs="+", type=Path, help="Uno o varios JSONL")
    parser.add_argument("--calibracion", type=Path, default=None,
                        help="Necesaria solo para registros de misión sin clasificación ni giro")
    args = parser.parse_args(argv)
    calibration = None
    try:
        if args.calibracion is not None:
            from robotica.grayscale_calibration import load_calibration
            calibration = load_calibration(args.calibracion)
        out.write("# Análisis de pista (línea)\n\n")
        for path in args.registros:
            session = LineProbeSession(calibration) if calibration is not None else None  # una por fichero
            records, skipped = load_records(path, session)
            summary = summarize(records)
            if records:
                summary["duration_s"] = duration_by_sessions(records)
            out.write(render_markdown(path.name, summary, skipped) + "\n")
    except ValueError as exc:  # AnalysisError y CalibrationError
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
