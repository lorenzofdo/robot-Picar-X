"""Piezas de seguridad del modo MANDO que no dependen del controlador.

* ``HardwareGate``: un único cerrojo para toda la E/S de la HAT (motores, dirección, servos de
  cámara). Las órdenes de movimiento esperan un tiempo corto y se saltan el ciclo si está ocupado;
  la PARADA (``urgent``) lo intenta igualmente aunque no consiga el cerrojo.
* ``TeleopLimits`` / ``TeleopReply``: configuración y respuesta del controlador (se reexportan desde
  ``robotica.teleop``) y las lecturas protegidas de supervisor, distancia y precipicio.
* ``LatestReading``: hilo lector que publica la última lectura de un sensor lento con su hora; el bucle
  de control nunca espera al sensor y nunca se lanzan dos lecturas a la vez.
* ``DistanceTracker``: conserva la última distancia válida unos instantes y mide cuánto lleva el
  robot sin ninguna lectura válida (el modo ciego no puede durar para siempre).

Solo biblioteca estándar.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import logging
from math import isfinite
import threading
import time
from typing import Any

LOGGER = logging.getLogger(__name__)
HW_LOCK_TIMEOUT_S = 0.15
HOLD_DISTANCE_S = 0.5
BLIND_LIMIT_S = 3.0
READER_JOIN_S = 0.2


def is_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value))


def in_range(value: object, low: float, high: float) -> bool:
    return is_number(value) and low <= float(value) <= high  # type: ignore[arg-type]


def clamp(value: float, bounds: tuple[float, float]) -> float:
    return max(bounds[0], min(bounds[1], value))


def guarded(action: Callable[[], Any], what: str) -> None:
    try:
        action()
    except Exception as exc:  # noqa: BLE001 - cada paso del cierre se intenta aunque falle otro
        LOGGER.error("cierre: no se pudo %s: %s", what, exc)


class HardwareBusy(RuntimeError):
    """La HAT está ocupada (p. ej. un servo de cámara en marcha): se omite la orden no urgente."""


class HardwareGate:
    def __init__(self) -> None:
        self._lock = threading.Lock()

    def call(self, action: Callable[[], Any], *, urgent: bool = False, timeout: float = HW_LOCK_TIMEOUT_S) -> Any:
        got = self._lock.acquire(timeout=timeout)
        if not got and not urgent:
            raise HardwareBusy("HAT ocupada")
        try:
            return action()
        finally:
            if got:
                self._lock.release()


class LatestReading:
    """Lee ``read`` en un hilo daemon propio y publica ``(valor, hora)`` de la última lectura.

    Un único hilo lee en bucle: si ``read`` se cuelga no se lanza otra lectura (nunca dos accesos
    al bus a la vez) y la lectura publicada simplemente envejece. ``read`` debe capturar sus errores.
    """

    def __init__(self, read: Callable[[], Any], *, period_s: float, name: str,
                 monotonic: Callable[[], float] = time.monotonic) -> None:
        self._read, self._period_s, self._name, self._monotonic = read, period_s, name, monotonic
        self._latest: tuple[Any, float] | None = None  # asignación atómica: se publica de una vez
        self._halt = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def latest(self) -> tuple[Any, float] | None:
        return self._latest

    def start(self) -> None:
        if self.running:
            return
        self._halt.clear()
        self._thread = threading.Thread(target=self._run, name=self._name, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._halt.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(READER_JOIN_S)  # si está colgado en el bus se abandona (es daemon)

    def _run(self) -> None:
        while not self._halt.is_set():
            value = self._read()
            self._latest = (value, self._monotonic())
            self._halt.wait(self._period_s)


class DistanceTracker:
    def __init__(self, hold_s: float = HOLD_DISTANCE_S, blind_limit_s: float = BLIND_LIMIT_S) -> None:
        self._hold_s, self._blind_limit_s = hold_s, blind_limit_s
        self._last: float | None = None
        self._last_at = 0.0
        self._blind_since: float | None = None

    def update(self, raw: float | None, now: float) -> float | None:
        """Distancia efectiva: la lectura, o la última válida si es reciente; None si no hay."""
        if raw is not None:
            self._last, self._last_at, self._blind_since = raw, now, None
            return raw
        if self._blind_since is None:
            self._blind_since = self._last_at if self._last is not None else now
        if self._last is not None and now - self._last_at <= self._hold_s:
            return self._last
        return None

    def blind_expired(self, now: float) -> bool:
        return self._blind_since is not None and now - self._blind_since >= self._blind_limit_s


@dataclass(frozen=True)
class TeleopLimits:
    max_speed: float = 0.6
    max_reverse_speed: float = 0.35
    blind_speed: float = 0.25
    blind_expired_speed: float = 0.15  # tras blind_limit_s sin ninguna lectura válida
    # Potencia mínima con el joystick movido: por debajo los motores no vencen el rozamiento.
    # El recorrido del joystick se reparte entre min_moving_speed y el tope (0 = desactivado).
    min_moving_speed: float = 0.0
    max_steering_deg: float = 30.0
    command_ttl_s: float = 0.4
    driver_lease_s: float = 2.0
    obstacle_stop_cm: float = 20.0
    obstacle_slow_cm: float = 45.0
    accel_per_s: float = 1.5
    loop_hz: float = 20.0
    blind_limit_s: float = BLIND_LIMIT_S
    distance_hold_s: float = HOLD_DISTANCE_S  # se conserva la última distancia válida este tiempo
    pan_limits_deg: tuple[float, float] = (-35.0, 35.0)
    tilt_limits_deg: tuple[float, float] = (-35.0, 35.0)

    def __post_init__(self) -> None:
        for name in ("max_speed", "max_reverse_speed", "blind_speed", "blind_expired_speed"):
            if not is_number(getattr(self, name)) or not 0 < getattr(self, name) <= 1:
                raise ValueError(f"{name} debe estar en (0, 1]")
        for name in ("max_steering_deg", "command_ttl_s", "driver_lease_s", "accel_per_s", "loop_hz",
                     "obstacle_stop_cm", "blind_limit_s"):
            if not is_number(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"{name} debe ser un número finito > 0")
        if not is_number(self.distance_hold_s) or self.distance_hold_s < 0:
            raise ValueError("distance_hold_s debe ser un número finito >= 0")
        if not is_number(self.min_moving_speed) or not 0 <= self.min_moving_speed <= self.max_speed:
            raise ValueError("min_moving_speed debe estar en [0, max_speed]")
        if self.blind_expired_speed > self.blind_speed:
            raise ValueError("blind_expired_speed no puede superar blind_speed")
        if not is_number(self.obstacle_slow_cm) or self.obstacle_slow_cm <= self.obstacle_stop_cm:
            raise ValueError("obstacle_slow_cm debe ser mayor que obstacle_stop_cm")
        for name in ("pan_limits_deg", "tilt_limits_deg"):
            low, high = getattr(self, name)
            if not (is_number(low) and is_number(high)) or low > high:
                raise ValueError(f"{name} debe ser (mínimo, máximo) finitos")


@dataclass(frozen=True)
class TeleopReply:
    accepted: bool
    reason: str


def read_supervisor(check: Callable[[], tuple[bool, str]] | None) -> tuple[bool, str]:
    if check is None:
        return True, "OK"
    try:
        ready, reason = check()
        return bool(ready), str(reason)
    except Exception as exc:  # noqa: BLE001 - sin saber el estado, no se mueve
        return False, f"error del supervisor: {type(exc).__name__}"


def read_distance_cm(read: Callable[[], float | None]) -> float | None:
    try:
        value = read()
    except Exception:  # noqa: BLE001 - sin lectura: marcha lenta, no caída
        return None
    return float(value) if is_number(value) and value > 0 else None  # type: ignore[operator]


def read_cliff(check: Callable[[], str | None] | None) -> str | None:
    if check is None:
        return None
    try:
        reason = check()
    except Exception as exc:  # noqa: BLE001 - sin saber si hay suelo, no se avanza
        return f"ERROR_PRECIPICIO:{type(exc).__name__}"
    return str(reason) if reason else None
