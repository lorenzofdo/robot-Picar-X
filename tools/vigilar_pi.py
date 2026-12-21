"""Muestrea salud de una Pi; degrade con claridad si vcgencmd no existe."""
from __future__ import annotations

import argparse
import csv
import logging
import os
import shutil
import subprocess
import time
from pathlib import Path


_LOG = logging.getLogger("vigilar_pi")


def command(text: list[str]) -> str | None:
    try:
        return subprocess.run(text, capture_output=True, text=True, timeout=2, check=False).stdout.strip() or None
    except (OSError, subprocess.TimeoutExpired):
        return None


def _system_value(path: Path) -> str | None:
    try: return path.read_text(encoding="utf-8").strip()
    except OSError: return None


def _memory_available() -> int | None:
    text = _system_value(Path("/proc/meminfo"))
    for line in (text or "").splitlines():
        if line.startswith("MemAvailable:"): return int(line.split()[1]) * 1024
    return None


def sample(path: Path) -> dict[str, object]:
    throttled = command(["vcgencmd", "get_throttled"])
    temperature = command(["vcgencmd", "measure_temp"])
    usage = shutil.disk_usage(path)
    return {"epoch_s": round(time.time(), 3), "temperature": temperature, "throttled": throttled,
            "disk_free_bytes": usage.free, "cpu_load_1m": round(os.getloadavg()[0], 3),
            "cpu_freq_khz": _system_value(Path("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq")),
            "ram_available_bytes": _memory_available(), "vcgencmd": "OK" if throttled is not None else "NO_DISPONIBLE"}


def _parse_flag(raw: object) -> int | None:
    if not raw:
        return None
    try:
        return int(str(raw).split("=")[-1], 16)
    except ValueError:
        _LOG.warning("valor de vcgencmd no interpretable, se ignora: %r", raw)
        return None


def summarise(rows: list[dict]) -> dict[str, bool | int]:
    flags = [flag for flag in (_parse_flag(row.get("throttled")) for row in rows) if flag is not None]
    combined = 0
    for flag in flags: combined |= flag
    return {"samples": len(rows), "subtension": bool(combined & 0x50005), "estrangulamiento": bool(combined & 0xA000A)}


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--duracion-s", type=int, default=60); parser.add_argument("--salida", type=Path, required=True)
    args = parser.parse_args(); rows = []
    for index in range(max(1, args.duracion_s)):
        rows.append(sample(args.salida.parent));
        if index + 1 < args.duracion_s: time.sleep(1)
    args.salida.parent.mkdir(parents=True, exist_ok=True)
    with args.salida.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys()); writer.writeheader(); writer.writerows(rows)
    print(summarise(rows)); return 0


if __name__ == "__main__": raise SystemExit(main())
