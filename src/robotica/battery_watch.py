"""Vigilancia de batería de solo lectura para una batería 2S.

Los umbrales son provisionales y deben medirse con el paquete real. Este módulo
no ordena movimiento, no corta alimentación y no importa ``robot_hat`` hasta
que se invoca la CLI.

Fuente de la API de la HAT: https://github.com/sunfounder/robot-hat/tree/2.5.x
"""

from __future__ import annotations

import argparse
import enum
import math
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

# Umbrales para 2 celdas 18650 en serie (PiCar-X): 8,4 V llena (4,2 V/celda), 7,4 V nominal, corte de celda
# ~3,0 V (6,0 V el pack; hoja de datos típica de 18650). BAJA = 7,0 V (3,5 V/celda, ~20 % restante) y
# CRITICA = 6,6 V (3,3 V/celda): con carga de motores la tensión cae, así que se deja margen sobre 6,0 V.
# Siguen siendo provisionales hasta medirlos con el paquete real.
DEFAULT_LOW_V = 7.0
DEFAULT_CRITICAL_V = 6.6
DEFAULT_WINDOW_SIZE = 5
MIN_PLAUSIBLE_V = 5.0
MAX_PLAUSIBLE_V = 9.0


class BatteryLevel(enum.StrEnum):
    """Estado informativo; nunca se emplea para detener el robot."""

    OK = "OK"
    BAJA = "BAJA"
    CRITICA = "CRITICA"
    SIN_DATO = "SIN_DATO"


@dataclass(frozen=True)
class BatteryState:
    voltage_v: float | None
    average_v: float | None
    level: BatteryLevel
    sample_count: int


class BatteryWatch:
    """Calcula una media móvil de tensión sin depender de hardware."""

    def __init__(self, window_size: int = DEFAULT_WINDOW_SIZE,
                 low_v: float = DEFAULT_LOW_V,
                 critical_v: float = DEFAULT_CRITICAL_V) -> None:
        if window_size < 1:
            raise ValueError("window_size debe ser al menos 1")
        if not MIN_PLAUSIBLE_V <= critical_v < low_v <= MAX_PLAUSIBLE_V:
            raise ValueError("umbrales de batería incoherentes")
        self._samples: deque[float] = deque(maxlen=window_size)
        self._low_v = low_v
        self._critical_v = critical_v

    def update(self, volts: float | None) -> BatteryState:
        """Añade una lectura plausible y devuelve el estado informativo."""
        value = _valid_voltage(volts)
        if value is not None:
            self._samples.append(value)
        average = _average(self._samples)
        return BatteryState(value, average, self._level(average), len(self._samples))

    def _level(self, average: float | None) -> BatteryLevel:
        if average is None:
            return BatteryLevel.SIN_DATO
        if average <= self._critical_v:
            return BatteryLevel.CRITICA
        if average <= self._low_v:
            return BatteryLevel.BAJA
        return BatteryLevel.OK


def _valid_voltage(value: float | None) -> float | None:
    if value is None or not isinstance(value, (float, int)):
        return None
    numeric = float(value)
    if not math.isfinite(numeric) or not MIN_PLAUSIBLE_V <= numeric <= MAX_PLAUSIBLE_V:
        return None
    return round(numeric, 2)


def _average(samples: deque[float]) -> float | None:
    return round(sum(samples) / len(samples), 2) if samples else None


def _robot_hat_reader() -> Callable[[], float | None]:
    """Resuelve de forma perezosa la función documentada por Robot HAT."""
    def read() -> float | None:
        try:
            from robot_hat import get_battery_voltage
            return float(get_battery_voltage())
        except Exception:
            return None
    return read


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Lee la batería sin actuar sobre el robot.")
    parser.add_argument("--cada", type=float, default=2.0, metavar="SEGUNDOS")
    args = parser.parse_args(argv)
    if args.cada <= 0:
        parser.error("--cada debe ser mayor que cero")
    watch, read = BatteryWatch(), _robot_hat_reader()
    try:
        while True:
            state = watch.update(read())
            value = "SIN_DATO" if state.voltage_v is None else f"{state.voltage_v:.2f} V"
            average = "SIN_DATO" if state.average_v is None else f"{state.average_v:.2f} V"
            print(f"batería={value}; media={average}; estado={state.level}")
            time.sleep(args.cada)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
