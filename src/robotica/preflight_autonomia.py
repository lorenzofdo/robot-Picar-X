"""Comprobación H4 de solo lectura antes de iniciar autonomía.

No importa ni crea objetos de motor, servo, cámara o Robot HAT. La función
principal recibe lectores inyectables para que la misión decida después qué
hacer con el veredicto.
"""

from __future__ import annotations

import argparse
import enum
import json
import math
import os
import shutil
import socket
import subprocess
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from statistics import median, pstdev
from typing import Any

MIN_BRIGHTNESS = 20.0
MAX_BRIGHTNESS = 235.0
MIN_VALID_ULTRASONIC = 8
MAX_ULTRASONIC_SPREAD_CM = 15.0
MIN_DISK_BYTES = 100 * 1024 * 1024
# 7,2 V: margen sobre el umbral BAJA de battery_watch (7,0 V); con 7,0 V el robot pasaba el preflight
# y quedaba en BAJA nada más arrancar los motores (caída de tensión bajo carga).
MIN_BATTERY_V = 7.2
BATTERY_SAMPLES = 3
ULTRASONIC_READINGS = 10
ULTRASONIC_ATTEMPTS = 2  # intentos por lectura (HardwareBusy o eco perdido)
ULTRASONIC_GAP_S = 0.06  # el HC-SR04 necesita ~60 ms entre disparos
API_NAMES = ("UAX_API_PROVIDER", "UAX_API_MODEL", "UAX_API_KEY")


class Verdict(enum.StrEnum):
    GO = "GO"
    AVISO = "AVISO"
    NO_GO = "NO_GO"


@dataclass(frozen=True)
class Check:
    name: str
    status: str
    detail: str
    values: dict[str, Any]


@dataclass(frozen=True)
class PreflightReaders:
    camera: Callable[[], tuple[bytes, int, int] | None]
    ultrasonic: Callable[[], float | None]
    grayscale: Callable[[], tuple[float, float, float] | None]
    calibration: Callable[[], bool]
    battery: Callable[[], float | None]
    disk_free: Callable[[], int | None]
    temperature: Callable[[], float | None]
    api_configured: Callable[[], bool]
    app_alive: Callable[[], bool]


@dataclass(frozen=True)
class PreflightReport:
    checks: tuple[Check, ...]
    verdict: Verdict

    @property
    def exit_code(self) -> int:
        return 2 if self.verdict is Verdict.NO_GO else 1 if self.verdict is Verdict.AVISO else 0

    def to_dict(self) -> dict[str, Any]:
        return {"veredicto": self.verdict, "exit_code": self.exit_code,
                "checks": [{"name": item.name, "status": item.status,
                            "detail": item.detail, "values": item.values} for item in self.checks]}


def _safe(call: Callable[[], Any]) -> Any:
    try:
        return call()
    except Exception:
        return None


def _check_camera(reader: PreflightReaders) -> Check:
    frame = _safe(reader.camera)
    if not frame or not frame[0]:
        return Check("cámara", "FALLO", "sin fotograma", {})
    rgb, width, height = frame
    brightness = round(sum(rgb) / len(rgb), 1)
    status = "OK" if MIN_BRIGHTNESS <= brightness <= MAX_BRIGHTNESS else "AVISO"
    return Check("cámara", status, "brillo razonable" if status == "OK" else "brillo extremo",
                 {"brillo": brightness, "ancho": width, "alto": height})


def _read_ultrasonic(reader: PreflightReaders, sleep: Callable[[float], None]) -> float | None:
    for attempt in range(ULTRASONIC_ATTEMPTS):
        if attempt:
            sleep(ULTRASONIC_GAP_S)
        value = _safe(reader.ultrasonic)  # HardwareBusy u otra excepción = lectura inválida
        if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value > 0:
            return float(value)
    return None


def _check_ultrasonic(reader: PreflightReaders, sleep: Callable[[float], None] = time.sleep) -> Check:
    values: list[float] = []
    for index in range(ULTRASONIC_READINGS):
        if index:
            sleep(ULTRASONIC_GAP_S)
        if (value := _read_ultrasonic(reader, sleep)) is not None:
            values.append(value)
    spread = round(max(values) - min(values), 2) if len(values) > 1 else None
    status = "OK" if len(values) >= MIN_VALID_ULTRASONIC and spread is not None and spread <= MAX_ULTRASONIC_SPREAD_CM else "FALLO"
    return Check("ultrasonido", status, "lecturas estables" if status == "OK" else "lecturas insuficientes o inestables",
                 {"validas": len(values), "dispersión_cm": spread})


def _check_battery(reader: PreflightReaders, sleep: Callable[[float], None] = time.sleep) -> Check:
    samples: list[float] = []
    for index in range(BATTERY_SAMPLES):
        if index:
            sleep(ULTRASONIC_GAP_S)
        value = _safe(reader.battery)
        if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
            samples.append(float(value))
    return _check_value("batería", median(samples) if samples else None, MIN_BATTERY_V, "voltios")


def _check_grayscale(reader: PreflightReaders) -> Check:
    values = _safe(reader.grayscale)
    calibrated = _safe(reader.calibration) is True
    valid = isinstance(values, tuple) and len(values) == 3 and all(isinstance(value, (int, float)) and value >= 0 for value in values)
    status = "OK" if calibrated and valid else "FALLO"
    return Check("grises", status, "calibración y lecturas disponibles" if status == "OK" else "falta calibración o lectura",
                 {"calibrado": calibrated, "lecturas": values if valid else None})


def _check_value(name: str, value: Any, minimum: float, unit: str) -> Check:
    status = "OK" if isinstance(value, (int, float)) and value >= minimum else "FALLO"
    return Check(name, status, "valor suficiente" if status == "OK" else "valor ausente o insuficiente", {unit: value})


def _check_temperature(reader: PreflightReaders) -> Check:
    value = _safe(reader.temperature)
    if value is None:
        return Check("temperatura", "AVISO", "no disponible", {})
    status = "OK" if value < 75 else "FALLO"
    return Check("temperatura", status, "temperatura aceptable" if status == "OK" else "temperatura alta", {"celsius": value})


def _check_path(name: str, path: Path, suffix: str | None = None) -> Check:
    good = path.is_file() and (suffix is None or path.suffix == suffix)
    return Check(name, "OK" if good else "FALLO", "disponible" if good else "no disponible", {"ruta": str(path)})


def _check_zones(path: Path) -> Check:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        valid = isinstance(data.get("mapa"), dict) and isinstance(data.get("zonas"), list)
    except (OSError, ValueError, AttributeError):
        valid = False
    return Check("zonas", "OK" if valid else "FALLO", "formato válido" if valid else "zonas inválidas", {"ruta": str(path)})


def run_preflight(readers: PreflightReaders, *, model_path: Path, zones_path: Path,
                  require_grayscale: bool = True,
                  sleep: Callable[[float], None] = time.sleep) -> PreflightReport:
    """Ejecuta comprobaciones sin enviar órdenes físicas ni abrir red externa.

    ``require_grayscale=False`` (precipicio sin grises, autorizado con nombre) degrada los grises a AVISO."""
    grayscale = (_check_grayscale(readers) if require_grayscale
                 else Check("grises", "AVISO", "omitidos: sin protección de precipicio autorizada", {}))
    checks = [
        _check_camera(readers), _check_ultrasonic(readers, sleep), grayscale,
        _check_value("disco", _safe(readers.disk_free), MIN_DISK_BYTES, "bytes_libres"),
        _check_temperature(readers), _check_battery(readers, sleep),
        _check_path("modelo", model_path, ".tflite"),
        Check("api", "OK" if _safe(readers.api_configured) else "AVISO", "configurada" if _safe(readers.api_configured) else "no configurada", {}),
        Check("app", "OK" if _safe(readers.app_alive) else "AVISO", "escucha local" if _safe(readers.app_alive) else "no responde", {}),
        _check_zones(zones_path),
    ]
    verdict = Verdict.NO_GO if any(item.status == "FALLO" for item in checks) else Verdict.AVISO if any(item.status == "AVISO" for item in checks) else Verdict.GO
    return PreflightReport(tuple(checks), verdict)


def _disk_free() -> int | None:
    try:
        return shutil.disk_usage(".").free
    except OSError:
        return None


def _temperature() -> float | None:
    try:
        result = subprocess.run(["vcgencmd", "measure_temp"], capture_output=True, text=True, timeout=2, check=False)
        return float(result.stdout.partition("=")[2].partition("'")[0])
    except (OSError, ValueError, subprocess.SubprocessError):
        return None


def _app_alive() -> bool:
    try:
        with socket.create_connection(("127.0.0.1", 8091), timeout=0.3):
            return True
    except OSError:
        return False


def _unavailable() -> None:
    return None


def _api_configured() -> bool:
    return all(bool(os.environ.get(name)) for name in API_NAMES)


def _battery() -> float | None:
    """Usa el lector perezoso de T4 si está disponible; nunca inicializa motores."""
    try:
        from robotica.battery_watch import _robot_hat_reader
        return _robot_hat_reader()()
    except Exception:
        return None


def _readers() -> PreflightReaders:
    return PreflightReaders(_unavailable, _unavailable, _unavailable, lambda: False, _battery,
                            _disk_free, _temperature, _api_configured, _app_alive)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Preflight H4 de solo lectura; no autoriza movimiento.")
    parser.add_argument("--modelo", type=Path, required=True)
    parser.add_argument("--zonas", type=Path, required=True)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    report = run_preflight(_readers(), model_path=args.modelo, zones_path=args.zonas)
    output = json.dumps(report.to_dict(), ensure_ascii=False) if args.json else f"{report.verdict}: {len(report.checks)} comprobaciones"
    print(output)
    return report.exit_code


if __name__ == "__main__":
    raise SystemExit(main())
