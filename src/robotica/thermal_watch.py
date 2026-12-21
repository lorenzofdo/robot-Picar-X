"""Vigilancia supervisada del SoC: no es un dispositivo de parada física."""

import argparse
import math
import re
import time

from robotica import diagnostics


def sample(limit):
    """Devuelve una alarma si faltan datos o se alcanza el límite acordado."""
    temp, reason = diagnostics._run_vcgencmd("measure_temp")
    match = re.fullmatch(r"temp=(-?\d+(?:\.\d+)?)'C", temp or "")
    flags, flag_reason = diagnostics._run_vcgencmd("get_throttled")
    valid_flags = re.fullmatch(r"throttled=(0x[0-9a-fA-F]+)", flags or "")
    if match is None or valid_flags is None:
        return False, f"DESCONOCIDO: temperatura o indicadores no disponibles ({reason or flag_reason or 'formato inesperado'})"
    temperature = float(match.group(1))
    if not math.isfinite(temperature) or not -40 <= temperature <= 150:
        return False, "DESCONOCIDO: temperatura fuera de rango de lectura"
    raw = valid_flags.group(1)
    details = diagnostics.describe_throttled(raw)
    known_mask = sum(1 << bit for bit in diagnostics.THROTTLED_BITS)
    if int(raw, 16) & ~known_mask:
        return False, f"DESCONOCIDO: bits no documentados en throttled={raw}; SoC {temperature:.1f} °C"
    if temperature >= limit:
        return False, f"ALARMA: SoC {temperature:.1f} °C, límite acordado {limit:g} °C; throttled={raw} ({details})"
    if int(raw, 16) & 0xF:
        return False, f"ALARMA: indicador activo throttled={raw} ({details}); SoC {temperature:.1f} °C"
    return True, f"SoC {temperature:.1f} °C; throttled={raw} ({details})"


def main(argv=None):
    parser = argparse.ArgumentParser(description="Observa la Pi: no detiene actuadores ni otros procesos.")
    parser.add_argument("--limite", type=float, required=True, help="Umbral en °C acordado para esta prueba")
    parser.add_argument("--intervalo", type=float, default=2, help="Segundos entre muestras (1–60)")
    parser.add_argument("--duracion", type=float, default=60, help="Duración en segundos (1–3600)")
    args = parser.parse_args(argv)
    if not (math.isfinite(args.limite) and 0 < args.limite < 80):
        parser.error("el límite acordado debe ser mayor que 0 y menor de 80 °C")
    if not (math.isfinite(args.intervalo) and 1 <= args.intervalo <= 60):
        parser.error("intervalo fuera de 1–60 segundos")
    if not (math.isfinite(args.duracion) and 1 <= args.duracion <= 3600):
        parser.error("duración fuera de 1–3600 segundos")
    print("Vigilancia supervisada del SoC; no corta alimentación ni detiene otros procesos.", flush=True)
    end = time.monotonic() + args.duracion
    try:
        while True:
            ok, message = sample(args.limite)
            print(message, flush=True)
            if not ok:
                print("Detener el ensayo y aplicar el procedimiento físico aprobado.", flush=True)
                return 1
            remaining = end - time.monotonic()
            if remaining <= 0:
                return 0
            time.sleep(min(args.intervalo, remaining))
    except KeyboardInterrupt:
        print("Vigilancia interrumpida: ya no se supervisa la temperatura.", flush=True)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
