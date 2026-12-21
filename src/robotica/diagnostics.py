"""Consulta local de la Raspberry: sin SDK, red, GPIO ni control de motores.

Las lecturas son informativas y no comprueban batería, HAT, alimentación de los
motores, parada física ni inmovilidad. No sustituye un procedimiento de seguridad.
"""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
import re
import subprocess


UNKNOWN = "DESCONOCIDO"
COMMAND_TIMEOUT_S = 3
MAX_DETAIL_CHARS = 80

# Significado de los bits de `vcgencmd get_throttled` según la documentación
# de Raspberry Pi. Los indica el firmware de la Pi: falta de tensión en su
# alimentación y limitaciones de frecuencia o temperatura del procesador. No
# miden la batería, la HAT ni la alimentación de motores y servos.
THROTTLED_BITS = {
    0: "falta de tensión ahora",
    1: "frecuencia ARM limitada ahora",
    2: "limitación activa ahora",
    3: "límite térmico suave ahora",
    16: "falta de tensión desde el arranque",
    17: "frecuencia ARM limitada desde el arranque",
    18: "limitación desde el arranque",
    19: "límite térmico suave desde el arranque",
}


def _read_text(path: str) -> tuple[str | None, str]:
    """Lee un archivo del sistema y devuelve (texto, motivo si no se pudo)."""
    try:
        text = Path(path).read_text(encoding="utf-8")
    except FileNotFoundError:
        return None, "no existe"
    except PermissionError:
        return None, "sin permiso de lectura"
    except UnicodeError:
        return None, "texto no válido"
    except (OSError, ValueError) as error:
        return None, f"error de lectura ({type(error).__name__})"
    return text.strip("\x00\n\r "), ""


def _first_line(text: str | None) -> str:
    lines = (text or "").strip().splitlines()
    return lines[0][:MAX_DETAIL_CHARS] if lines else ""


def _run_vcgencmd(argument: str) -> tuple[str | None, str]:
    """Ejecuta solo una consulta informativa, con tiempo limitado y sin shell."""
    try:
        result = subprocess.run(
            ["vcgencmd", argument],
            stdin=subprocess.DEVNULL,
            check=True,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=COMMAND_TIMEOUT_S,
        )
    except FileNotFoundError:
        return None, "vcgencmd no encontrado"
    except subprocess.TimeoutExpired:
        return None, "tiempo agotado"
    except subprocess.CalledProcessError as error:
        detail = _first_line(error.stderr) or _first_line(error.stdout)
        suffix = f": {detail}" if detail else ""
        return None, (f"vcgencmd terminó con código {error.returncode}{suffix}; "
                      "puede faltar permiso (grupo video)")
    except (OSError, subprocess.SubprocessError, UnicodeError, ValueError) as error:
        return None, f"error al ejecutar vcgencmd ({type(error).__name__})"
    return result.stdout.strip(), ""


def _unknown(reason: str) -> str:
    return f"{UNKNOWN} ({reason})" if reason else UNKNOWN


def _parse(raw: str | None, reason: str, pattern: str, template: str,
           flags: int = 0) -> str:
    """Aplica el patrón; si no coincide, devuelve DESCONOCIDO con su motivo."""
    if raw is None:
        return _unknown(reason)
    match = re.search(pattern, raw, flags)
    if match is None:
        return _unknown("formato inesperado")
    return template.format(*match.groups())


def collect() -> dict[str, str]:
    """Obtiene lecturas actuales; un dato ausente se marca DESCONOCIDO y su motivo."""
    model, model_reason = _read_text("/proc/device-tree/model")
    meminfo, meminfo_reason = _read_text("/proc/meminfo")
    temp, temp_reason = _run_vcgencmd("measure_temp")
    throttled, throttled_reason = _run_vcgencmd("get_throttled")

    if model is None:
        model_value = _unknown(model_reason)
    else:
        model_value = model or _unknown("vacío")

    return {
        "fecha_local": datetime.now().astimezone().isoformat(timespec="seconds"),
        "modelo": model_value,
        "memoria_total": _parse(meminfo, meminfo_reason, r"^MemTotal:\s+(\d+)\s+kB\s*$",
                                "{} kB", re.MULTILINE),
        "temperatura_soc": _parse(temp, temp_reason, r"\Atemp=(-?\d+(?:\.\d+)?)'C\Z", "{} °C"),
        "throttled": _parse(throttled, throttled_reason, r"\Athrottled=(0x[0-9a-fA-F]+)\Z", "{}"),
    }


def describe_throttled(raw: str) -> str:
    """Traduce el valor hexadecimal de get_throttled; vacío si no es válido."""
    if not re.fullmatch(r"0x[0-9a-fA-F]+", raw):
        return ""
    value = int(raw, 16)
    if value == 0:
        return "ningún indicador activo desde el arranque"
    names = [name for bit, name in THROTTLED_BITS.items() if value & (1 << bit)]
    known_mask = sum(1 << bit for bit in THROTTLED_BITS)
    if value & ~known_mask:
        names.append("bits no documentados activos")
    return "; ".join(names)


def main() -> None:
    data = collect()
    throttled_text = describe_throttled(data["throttled"])
    throttled_line = data["throttled"] + (f" -> {throttled_text}" if throttled_text else "")
    print("Diagnóstico informativo de la Raspberry (solo lectura)")
    print(f"Fecha local: {data['fecha_local']} (reloj no verificado; puede no estar sincronizado)")
    print(f"Modelo: {data['modelo']}")
    print(f"Memoria total del sistema: {data['memoria_total']}")
    print(f"Temperatura del SoC: {data['temperatura_soc']}")
    print("  Lectura puntual del procesador en este instante; no es la máxima")
    print("  ni la de batería, HAT o motores.")
    print(f"Indicadores throttled: {throttled_line}")
    print("  Avisos del firmware de la Pi desde el último arranque: falta de tensión en su")
    print("  alimentación y limitación de frecuencia o por temperatura del procesador.")
    print("  No mide batería, HAT ni la alimentación de motores y servos, y puede no")
    print("  captar caídas muy breves.")
    print("No verifica batería, corte de motores ni inmovilidad; no autoriza movimiento.")


if __name__ == "__main__":
    main()
