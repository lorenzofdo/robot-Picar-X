"""Sonda de pista SIN MOTORES: comprueba el seguimiento de línea moviendo el robot a mano.

Lee los tres grises (lector de solo lectura de la Robot HAT), los pasa por
``LineFollowPolicy`` con la calibración y muestra en una línea que se refresca lo
que el robot ORDENARÍA (giro y factor de velocidad). No crea ``Picarx()``, ni PWM,
ni servos, ni motores: nada de lo que muestra se ejecuta.

``LineFollowPolicy`` se enclava al perder la línea o llegar a la bahía; como esto
es solo diagnóstico, la sonda la reinicia ``EVENT_HOLD_S`` segundos después de
mostrar el evento. Cada muestra se guarda en JSONL (``LineProbeSession.step``
devuelve el registro). ``summarize`` y ``format_summary`` los reutiliza
``tools/analizar_linea.py``.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Mapping, Sequence
from datetime import datetime
import json
import math
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import sys
import time
from typing import TextIO

from robotica.autonomy import MAX_STEER_DEG
from robotica.grayscale_calibration import (
    ADC_MAX,
    CHANNEL_NAMES,
    MIN_MARGIN_SIGMA,
    MIN_STD,
    SURFACE_FLOOR,
    SURFACE_LINE,
    GrayscaleCalibration,
    load_calibration,
)
from robotica.heartbeat import ARMED_FILE, CONTROL_SUBDIR, boot_clock, default_run_dir
from robotica.line_follow import LineFollowConfig, LineFollowPolicy, LineState, StationMode

EVENT_HOLD_S = 1.0  # tiempo que se muestra LINE_LOST/STATION antes de rearmar
MAX_HZ = 20.0
MAX_DURATION_S = 3600.0
ARROW_DEAD_BAND_DEG = 3.0
SATURATION_FRACTION = 0.85  # con kp=22 el error máximo da 22° (88 % de 25°)
SIGN_DEADBAND_DEG = 2.0
UNKNOWN_SURFACE = "?"
SURFACE_LABELS = {SURFACE_FLOOR: "SUELO", SURFACE_LINE: "LÍNEA", "MARCA": "MARCA", UNKNOWN_SURFACE: "?"}
LOSS_REASON = "LINE_LOST_TIMEOUT"

Reader = Callable[[], Sequence[float | None]]
MissionCheck = Callable[[], "str | None"]

HEARTBEAT_FRESH_S = 2.0
MISSION_UNIT = "uax-mision.service"
MISSION_MODULE = "robotica.mission_cli"
CONTROL_HEARTBEAT = "control.hb"
CHECK_TIMEOUT_S = 3.0
MISSION_RUNNING_MESSAGE = ("Hay una misión en marcha: párala (Ctrl+C o PARADA) y, si las ruedas siguen "
                           "girando, usa el interruptor de la HAT")


def _command_succeeds(argv: Sequence[str]) -> bool:
    """True si el comando existe y termina con código 0; cualquier fallo cuenta como False."""
    if shutil.which(argv[0]) is None:
        return False
    try:
        return subprocess.run(list(argv), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                              timeout=CHECK_TIMEOUT_S, check=False).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def _service_active() -> bool:
    return _command_succeeds(["systemctl", "is-active", "--quiet", MISSION_UNIT])


def _process_running() -> bool:
    return _command_succeeds(["pgrep", "-f", MISSION_MODULE])


def _heartbeat_fresh(path: Path, now: float) -> bool:
    try:
        beat = float(path.read_text(encoding="ascii").split()[0])
    except (OSError, ValueError, IndexError):
        return False
    return math.isfinite(beat) and abs(now - beat) < HEARTBEAT_FRESH_S


def detect_running_mission(run_dir: Path | None = None, *, service_active: Callable[[], bool] = _service_active,
                           process_running: Callable[[], bool] = _process_running,
                           clock: Callable[[], float] = boot_clock) -> str | None:
    """Motivo por el que parece haber una misión (y quizá PWM activo), o None si no se detecta nada."""
    ctl = (run_dir if run_dir is not None else default_run_dir()) / CONTROL_SUBDIR
    if service_active():
        return f"el servicio {MISSION_UNIT} está activo"
    if (ctl / ARMED_FILE).exists():
        return f"existe {ctl / ARMED_FILE}"
    if _heartbeat_fresh(ctl / CONTROL_HEARTBEAT, clock()):
        return f"{ctl / CONTROL_HEARTBEAT} tiene un latido reciente"
    if process_running():
        return f"hay un proceso {MISSION_MODULE}"
    return None


class LineProbeSession:
    """Política + rearmado automático; determinista (el tiempo lo aporta quien llama)."""

    def __init__(self, calibration: GrayscaleCalibration, config: LineFollowConfig | None = None) -> None:
        if config is None:
            mode = StationMode.MARK if calibration.has_mark else StationMode.OFF
            config = LineFollowConfig(station_mode=mode)
        self._cal = calibration
        self._policy = LineFollowPolicy(calibration, config)
        self._use_mark = config.station_mode is StationMode.MARK
        self._event_since: float | None = None

    @property
    def station_mode(self) -> StationMode:
        return self._policy.config.station_mode

    def step(self, gray: Sequence[float | None], t_s: float) -> dict[str, object]:
        if self._event_since is not None and t_s - self._event_since >= EVENT_HOLD_S:
            self._policy.reset()
            self._event_since = None
        command = self._policy.step(gray[0], gray[1], gray[2], t_s)
        if self._policy.state is not None and self._event_since is None:
            self._event_since = t_s
        return {
            "t": round(t_s, 3), "gray": list(gray), "classes": self._classify(gray),
            "error": None if command.error is None else round(command.error, 4),
            "steer_deg": round(command.steer_deg, 2), "speed_factor": round(command.speed_factor, 3),
            "state": command.state.value, "reason": command.reason,
        }

    def _classify(self, gray: Sequence[float | None]) -> list[str]:
        out = []
        for ch, value in zip(self._cal.channels, gray):
            ok = isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) \
                and 0.0 <= value <= ADC_MAX
            out.append(ch.classify(float(value), self._use_mark) if ok else UNKNOWN_SURFACE)
        return out


def arrow(steer_deg: float) -> str:
    if steer_deg < -ARROW_DEAD_BAND_DEG:
        return "←"
    return "→" if steer_deg > ARROW_DEAD_BAND_DEG else "↑"


def format_live(record: Mapping[str, object]) -> str:
    gray = record["gray"]
    raw = " ".join(f"{name[0].upper()}={'--' if v is None else format(v, '.0f'):>5}"
                   for name, v in zip(CHANNEL_NAMES, gray))  # type: ignore[arg-type]
    classes = " ".join(f"{SURFACE_LABELS.get(c, c):<5}" for c in record["classes"])  # type: ignore[union-attr]
    error = record["error"]
    err = "  --  " if error is None else f"{error:+.2f}"
    steer = float(record["steer_deg"])  # type: ignore[arg-type]
    return (f"{raw} | {classes} | err {err} | {arrow(steer)} {steer:+5.1f}° "
            f"x{float(record['speed_factor']):.2f} | {record['state']} ({record['reason']})")  # type: ignore[arg-type]


# --------------------------------------------------------------------------- resumen

def _robust_sigma(values: Sequence[float]) -> float:
    q1, _, q3 = statistics.quantiles(values, n=4, method="inclusive")
    return max((q3 - q1) / 1.349, MIN_STD)


def _observed_margin(floor: Sequence[float], line: Sequence[float]) -> float | None:
    if len(floor) < 4 or len(line) < 4:
        return None
    pooled = math.sqrt((_robust_sigma(floor) ** 2 + _robust_sigma(line) ** 2) / 2.0)
    return abs(statistics.median(line) - statistics.median(floor)) / pooled


def _transitions(records: Sequence[Mapping[str, object]], state: str, reason: str | None = None) -> int:
    count, previous = 0, False
    for r in records:
        hit = r["state"] == state and (reason is None or r["reason"] == reason)
        count += 1 if hit and not previous else 0
        previous = hit
    return count


def _sign_change_pct(steers: Sequence[float]) -> float:
    signs = [1 if s > 0 else -1 for s in steers if abs(s) >= SIGN_DEADBAND_DEG]
    if len(signs) < 2:
        return 0.0
    return 100.0 * sum(a != b for a, b in zip(signs, signs[1:])) / (len(signs) - 1)


def summarize(records: Sequence[Mapping[str, object]]) -> dict[str, object]:
    """Resumen de una sesión; ``records`` son los dicts que produce ``LineProbeSession.step``."""
    n = len(records)
    if n == 0:
        return {"samples": 0, "warnings": ["no hay muestras"]}
    following = [r for r in records if r["state"] == LineState.FOLLOWING.value]
    steers = [float(r["steer_deg"]) for r in following]  # type: ignore[arg-type]
    per_sensor: list[dict[str, object]] = []
    warnings: list[str] = []
    for i, name in enumerate(CHANNEL_NAMES):
        by_class: dict[str, list[float]] = {}
        for r in records:
            value = r["gray"][i]  # type: ignore[index]
            if value is not None:
                by_class.setdefault(r["classes"][i], []).append(float(value))  # type: ignore[index]
        values = [v for vs in by_class.values() for v in vs]
        margin = _observed_margin(by_class.get(SURFACE_FLOOR, []), by_class.get(SURFACE_LINE, []))
        per_sensor.append({
            "name": name, "min": min(values, default=None), "max": max(values, default=None),
            "by_class": {k: (min(v), max(v), len(v)) for k, v in by_class.items()}, "margin": margin})
        warnings.extend(_sensor_warnings(name, by_class, margin))
    invalid = sum(r["state"] == LineState.SENSOR_INVALID.value for r in records)
    if invalid:
        warnings.append(f"{invalid} muestras con lectura inválida (cableado o canal incorrecto)")
    saturated = sum(abs(s) >= SATURATION_FRACTION * MAX_STEER_DEG for s in steers)
    return {
        "samples": n, "duration_s": float(records[-1]["t"]) - float(records[0]["t"]),  # type: ignore[arg-type]
        "on_line_pct": 100.0 * len(following) / n,
        "line_losses": _transitions(records, LineState.LINE_LOST.value, LOSS_REASON),
        "stations": _transitions(records, LineState.STATION.value),
        "invalid_samples": invalid,
        "saturation_pct": 100.0 * saturated / len(steers) if steers else 0.0,
        "sign_change_pct": _sign_change_pct(steers),
        "sensors": per_sensor, "warnings": warnings,
        **_all_line_runs(records),
    }


def _all_line_runs(records: Sequence[Mapping[str, object]]) -> dict[str, object]:
    """Veces (tramos seguidos) con los tres sensores en LÍNEA y el tramo más largo en segundos.

    Es lo que dispara la bahía en modo cruce: fuera de la banda (curva, sombra) no debería salir.
    """
    runs, longest, start, last = 0, 0.0, None, None
    for r in records:
        t = float(r["t"])  # type: ignore[arg-type]
        classes = r.get("classes")
        on = isinstance(classes, (list, tuple)) and len(classes) == 3 and all(k == SURFACE_LINE for k in classes)
        if on and start is None:
            runs, start = runs + 1, t
        elif not on and start is not None:
            longest, start = max(longest, (last if last is not None else t) - start), None
        last = t
    if start is not None and last is not None:
        longest = max(longest, last - start)
    return {"all_line_runs": runs, "all_line_max_s": longest}


def _sensor_warnings(name: str, by_class: Mapping[str, Sequence[float]], margin: float | None) -> list[str]:
    seen_floor, seen_line = len(by_class.get(SURFACE_FLOOR, ())), len(by_class.get(SURFACE_LINE, ()))
    if not seen_floor and not seen_line and not by_class:
        return [f"el sensor {name} no dio ninguna lectura válida"]
    if seen_line == 0:
        return [f"el sensor {name} nunca vio la línea: ¿pasó por ella o está mal calibrado/cableado?"]
    if seen_floor == 0:
        return [f"el sensor {name} nunca vio el suelo: ¿siempre sobre la línea?"]
    if margin is not None and margin < MIN_MARGIN_SIGMA:
        return [f"el sensor {name} casi no distingue línea de suelo: margen {margin:.1f}σ "
                f"(mínimo {MIN_MARGIN_SIGMA:g}σ)"]
    return []


def format_summary(summary: Mapping[str, object]) -> list[str]:
    if not summary["samples"]:
        return ["Sin muestras."]
    lines = [f"Muestras: {summary['samples']} ({summary['duration_s']:.1f} s)",
             f"Tiempo sobre la línea (FOLLOWING): {summary['on_line_pct']:.1f} % de las muestras",
             f"Pérdidas de línea: {summary['line_losses']}",
             f"Detecciones de bahía: {summary['stations']}",
             f"Tres sensores en LÍNEA a la vez (bahía en cruce): {summary.get('all_line_runs', 0)} veces, "
             f"máx. {summary.get('all_line_max_s', 0.0):.2f} s seguidos"]
    for s in summary["sensors"]:  # type: ignore[union-attr]
        parts = [f"{SURFACE_LABELS.get(k, k)} {lo:.0f}-{hi:.0f}" for k, (lo, hi, _n) in sorted(s["by_class"].items())]
        margin = "" if s["margin"] is None else f" margen {s['margin']:.1f}σ"
        rng = "sin datos" if s["min"] is None else f"{s['min']:.0f}-{s['max']:.0f}"
        lines.append(f"Sensor {s['name']}: rango {rng} [{'; '.join(parts)}]{margin}")
    lines.extend(f"AVISO: {w}" for w in summary["warnings"])  # type: ignore[union-attr]
    return lines


# --------------------------------------------------------------------------- CLI

EPILOG = """\
Montaje de la pista:
  - Cinta aislante negra de ~2 cm sobre suelo claro, pista de 2-2,5 m.
  - Curva suave de radio >= 40 cm.
  - Bahía = banda transversal de otro color (folio blanco o cinta de otro color)
    de 5-10 cm al final; el bloque va antes de la bahía.
Procedimiento:
  0. La PRIMERA vez, haz la prueba con las ruedas en el aire. La sonda se niega a arrancar
     si detecta una misión en marcha (servicio, `armed`, latido o proceso); no se puede saltar.
  1. Calibrar: scripts/calibrate_grayscale.sh --con-marca --cableado-verificado
  2. scripts/probar_linea.sh --calibracion calibracion_grises.json --cableado-verificado
     moviendo el robot CON LA MANO por la línea, la curva y la bahía (sin motores).
  3. Revisar el resumen (Ctrl+C) y, si hace falta, tools/analizar_linea.py <registro.jsonl>.
"""


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="probar_linea.sh", epilog=EPILOG, formatter_class=argparse.RawDescriptionHelpFormatter,
        description="Sonda de pista SIN MOTORES: muestra lo que ordenaría el seguimiento de línea.")
    parser.add_argument("--calibracion", required=True, help="JSON de calibrate_grayscale.sh")
    parser.add_argument("--grises", default="A0,A1,A2", help="Canales izquierdo,central,derecho (por defecto A0,A1,A2)")
    parser.add_argument("--hz", type=float, default=10.0, help=f"Frecuencia de lectura (0-{MAX_HZ:g})")
    parser.add_argument("--duracion-s", type=float, default=120.0, help="Duración máxima en segundos")
    parser.add_argument("--registro", default=None, help="JSONL de salida (por defecto datos/linea/sonda_<fecha>.jsonl)")
    parser.add_argument("--cableado-verificado", action="store_true",
                        help="Declaración de haber comprobado cada canal (sin ella no se accede a la HAT)")
    return parser


def parse_channels(text: str) -> tuple[str, str, str]:
    channels = tuple(part.strip().upper() for part in text.split(","))
    if len(channels) != 3 or len(set(channels)) != 3 or not all(re.fullmatch(r"A[0-7]", c) for c in channels):
        raise ValueError("--grises debe ser tres canales distintos A0-A7, p. ej. A0,A1,A2")
    return channels  # type: ignore[return-value]


def build_hardware_reader(channels: Sequence[str]) -> Reader:
    """Lector de solo lectura de la HAT; los imports pesados solo ocurren aquí."""
    from robotica.contracts import ObservationQuality
    from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
    from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, adc_key
    from robotica.sensor_ids import GRAYSCALE_CENTER, GRAYSCALE_LEFT, GRAYSCALE_RIGHT
    from datetime import timezone

    ids = (GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT)
    bindings = [SensorBinding(i, adc_key(c), "adc_raw", True) for i, c in zip(ids, channels)]
    reader = ReadOnlyHardwareSensorReader(RobotHatV4ReadOnlyBackend(), bindings,
                                          clock=lambda: datetime.now(timezone.utc))

    def read() -> tuple[float | None, ...]:
        out: list[float | None] = []
        for sensor_id in ids:
            obs = reader.read(sensor_id)
            ok = obs.quality is ObservationQuality.VALID and obs.value is not None
            out.append(float(obs.value) if ok else None)
        return tuple(out)

    return read


def main(argv: Sequence[str] | None = None, *, reader: Reader | None = None,
         clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep,
         stdout: TextIO | None = None, today: Callable[[], datetime] = datetime.now,
         mission_check: MissionCheck | None = None) -> int:
    """0 = sesión terminada (duración o Ctrl+C); 1 = calibración/lectura inutilizable; 2 = uso incorrecto
    o misión en marcha detectada."""
    out = stdout if stdout is not None else sys.stdout
    parser = _parser()
    args = parser.parse_args(argv)
    if not (math.isfinite(args.hz) and 0.0 < args.hz <= MAX_HZ):
        parser.error(f"--hz debe estar entre 0 (exclusivo) y {MAX_HZ:g}")
    if not (math.isfinite(args.duracion_s) and 0.0 < args.duracion_s <= MAX_DURATION_S):
        parser.error(f"--duracion-s debe estar entre 0 (exclusivo) y {MAX_DURATION_S:g}")
    try:
        channels = parse_channels(args.grises)
    except ValueError as exc:
        parser.error(str(exc))
    if not args.cableado_verificado:
        parser.error("falta --cableado-verificado: sin esa declaración no se accede a la HAT")
    reason = (mission_check or detect_running_mission)()
    if reason is not None:
        print(f"Error: {MISSION_RUNNING_MESSAGE} ({reason}).", file=sys.stderr)
        return 2
    try:
        calibration = load_calibration(args.calibracion)
        session = LineProbeSession(calibration)
    except ValueError as exc:  # CalibrationError hereda de ValueError
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    calibrated = tuple(c.channel.upper() for c in calibration.channels)
    if calibrated != channels:
        parser.error(f"--grises {','.join(channels)} no coincide con la calibración ({','.join(calibrated)}): "
                     "calibrar con unos canales y leer otros invertiría la dirección")
    log_path = Path(args.registro or f"datos/linea/sonda_{today().strftime('%Y%m%d_%H%M%S')}.jsonl")
    log_path.parent.mkdir(parents=True, exist_ok=True)
    read = reader if reader is not None else build_hardware_reader(channels)
    print("Sonda de solo lectura: no crea Picarx(), PWM, servos ni motores. La primera vez, con las ruedas "
          "en el aire. Mueve el robot con la mano; "
          f"Ctrl+C para terminar. Bahía: {session.station_mode.value}.", file=out)
    records = _run(session, read, args, clock, sleep, out, log_path)
    out.write("\n")
    print("\n".join(format_summary(summarize(records))), file=out)
    print(f"Registro: {log_path}", file=out)
    return 0


def _read_safely(read: Reader, errors: list[str]) -> tuple[float | None, ...]:
    try:
        values = tuple(read())
    except Exception as exc:  # fallo de HAT: se registra como lectura inválida, no se oculta
        if not errors:
            errors.append(f"{type(exc).__name__}: {exc}")
            print(f"\nAviso: fallo de lectura ({errors[0]})", file=sys.stderr)
        return (None, None, None)
    return values if len(values) == 3 else (None, None, None)


def _run(session: LineProbeSession, read: Reader, args: argparse.Namespace, clock: Callable[[], float],
         sleep: Callable[[float], None], out: TextIO, log_path: Path) -> list[dict[str, object]]:
    records: list[dict[str, object]] = []
    period, errors, width = 1.0 / args.hz, [], 0
    start = clock()
    next_at = start
    with log_path.open("a", encoding="utf-8") as log:
        try:
            while clock() - start < args.duracion_s:
                record = session.step(_read_safely(read, errors), clock() - start)
                records.append(record)
                log.write(json.dumps(record, ensure_ascii=False) + "\n")
                log.flush()
                line = format_live(record)
                width = max(width, len(line))
                out.write("\r" + line.ljust(width))
                out.flush()
                next_at += period
                sleep(max(0.0, next_at - clock()))
        except KeyboardInterrupt:
            pass
    return records


if __name__ == "__main__":
    raise SystemExit(main())
