"""Mundo mínimo y registro JSONL compartidos por todo el paquete falso ``robot_hat``.

Verdad física que codifica (medida en el robot el 17-11-2026, ver
``robot_hat_motion_backend``): el motor izquierdo es P12/D5 y avanza con velocidad
POSITIVA; el derecho es P13/D4 y avanza con velocidad NEGATIVA. Si el código manda el
mismo signo a los dos motores, el robot falso gira sobre sí mismo y la distancia al
frente no disminuye.

El registro (una línea JSON por llamada) va a la ruta de ``FAKE_ROBOT_HAT_LOG``; sin la
variable no se escribe nada. ``t`` es ``time.monotonic()`` (CLOCK_MONOTONIC en Linux, el
mismo reloj en todos los procesos).
"""

from __future__ import annotations

import json
import os
import threading
import time

LOCK = threading.RLock()
LEFT_PWM = "P12"
RIGHT_PWM = "P13"
MAX_CM = 400.0


def log(event: str, **fields) -> None:
    path = os.environ.get("FAKE_ROBOT_HAT_LOG")
    if not path:
        return
    record = {"t": time.monotonic(), "src": "robot_hat", "ev": event, **fields}
    with LOCK, open(path, "a", encoding="utf-8") as handle:
        handle.write(json.dumps(record) + "\n")


class World:
    """Robot en línea recta hacia una caja a ``FAKE_BOX_CM`` cm (100 por defecto)."""

    def __init__(self) -> None:
        self.box_cm = float(os.environ.get("FAKE_BOX_CM", "100"))
        self.cm_per_s_per_pct = float(os.environ.get("FAKE_CM_S_PER_PCT", "1.0"))
        self.speeds = {LEFT_PWM: 0.0, RIGHT_PWM: 0.0}
        self.travelled_cm = 0.0
        self._at = time.monotonic()

    def _advance(self) -> None:
        now = time.monotonic()
        forward_pct = (self.speeds[LEFT_PWM] - self.speeds[RIGHT_PWM]) / 2.0
        self.travelled_cm = max(0.0, self.travelled_cm + forward_pct * self.cm_per_s_per_pct * (now - self._at))
        self._at = now

    def set_speed(self, pwm_channel: str, percent: float) -> None:
        with LOCK:
            self._advance()
            self.speeds[pwm_channel] = float(percent)

    def distance_cm(self) -> float:
        with LOCK:
            self._advance()
            return round(max(0.0, min(MAX_CM, self.box_cm - self.travelled_cm)), 2)


WORLD = World()
