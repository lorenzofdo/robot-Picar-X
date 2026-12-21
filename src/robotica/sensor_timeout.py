"""Tope de tiempo para lecturas de sensores (hilo + join, como la batería).

Una lectura colgada (I2C/ADC/ultrasonido) no debe bloquear el bucle de control:
si vence el tope se lanza ``SensorTimeout`` y la misión se detiene enclavada.

Tope por defecto 0,3 s: una lectura de ultrasonido sin eco tarda ~0,2 s, el tick
es 0,1 s y el enlace caduca a los 0,5 s; más de 0,3 s ya es un sensor colgado y
no se puede esperar más sin acercarse al tiempo de enlace. La primera lectura
(carga del SDK, robot parado y sin armar) tiene un tope mayor.
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from typing import Any

SENSOR_READ_TIMEOUT_S = 0.3
SENSOR_FIRST_READ_TIMEOUT_S = 5.0


class SensorTimeout(RuntimeError):
    """La lectura del sensor no respondió dentro del tope."""


def bounded(read: Callable[[], Any], timeout_s: float = SENSOR_READ_TIMEOUT_S, *,
            first_timeout_s: float | None = None) -> Callable[[], Any]:
    """Envuelve ``read``: se ejecuta en un hilo daemon y se espera como mucho ``timeout_s``.

    Si un hilo anterior sigue colgado no se lanza otro (nunca dos accesos al bus a la vez):
    falla de inmediato con ``SensorTimeout``.
    """
    state: dict[str, Any] = {"worker": None, "first": True}

    def call() -> Any:
        worker = state["worker"]
        if worker is not None and worker.is_alive():
            raise SensorTimeout("lectura anterior aún colgada")
        limit = first_timeout_s if (state["first"] and first_timeout_s is not None) else timeout_s
        state["first"] = False
        box: dict[str, Any] = {}

        def target() -> None:
            try:
                box["value"] = read()
            except BaseException as error:  # noqa: BLE001 - se reenvía al llamador
                box["error"] = error

        worker = threading.Thread(target=target, name="lectura-sensor", daemon=True)
        state["worker"] = worker
        worker.start()
        worker.join(limit)
        if worker.is_alive():
            raise SensorTimeout(f"sin respuesta en {limit:g} s")
        if "error" in box:
            raise box["error"]
        return box.get("value")

    return call
