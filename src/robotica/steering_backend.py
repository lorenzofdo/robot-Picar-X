"""Servo de dirección del PiCar-X (por defecto canal P1 de la Robot HAT V4;
P0 y P2 mueven la cámara en nuestro robot, medido el 24-11-2026).

No importa ``robot_hat`` al importar ni al construir: el SDK se carga en la
primera orden. El ángulo se limita siempre a ±25° y se suma una corrección de
centrado (``offset_deg``) que hay que medir en banco. Verificad en banco, con
las ruedas elevadas, que el canal mueve la dirección y no la cámara, y que el
signo es el esperado (positivo = derecha) antes de usarlo en suelo.
"""

from __future__ import annotations

from collections.abc import Callable
from importlib import import_module
from math import isfinite
import re
from typing import Any, Protocol

from robotica.autonomy import MAX_STEER_DEG

MAX_OFFSET_DEG = 15.0
_PWM_CHANNEL = re.compile(r"P(1[01]|[0-9])")


class SteeringBackend(Protocol):
    def set_steering(self, angle_deg: float) -> None: ...

    def center(self) -> None: ...


class RobotHatV4SteeringBackend:
    """Dirección con ``robot_hat.Servo``; nunca usa ``Picarx()``."""

    def __init__(
        self,
        *,
        channel: str = "P1",
        offset_deg: float = 0.0,
        invert: bool = False,
        sdk_loader: Callable[[], Any] | None = None,
    ) -> None:
        if not isinstance(channel, str) or not _PWM_CHANNEL.fullmatch(channel):
            raise ValueError("channel debe ser P0..P11")
        if not _finite(offset_deg) or abs(offset_deg) > MAX_OFFSET_DEG:
            raise ValueError(f"offset_deg debe estar entre ±{MAX_OFFSET_DEG}")
        self.channel = channel
        self.offset_deg = float(offset_deg)
        self.invert = bool(invert)
        self._sdk_loader = sdk_loader or (lambda: import_module("robot_hat"))
        self._servo: Any | None = None
        self.last_angle_deg: float | None = None

    def set_steering(self, angle_deg: float) -> None:
        if not _finite(angle_deg):
            raise ValueError("angle_deg debe ser finito")
        clamped = max(-MAX_STEER_DEG, min(MAX_STEER_DEG, float(angle_deg)))
        physical = (-clamped if self.invert else clamped) + self.offset_deg
        # El límite se aplica también después de sumar la corrección: nunca más de ±25°.
        physical = max(-MAX_STEER_DEG, min(MAX_STEER_DEG, physical))
        self._get_servo().angle(physical)
        self.last_angle_deg = clamped

    def center(self) -> None:
        self.set_steering(0.0)

    def _get_servo(self) -> Any:
        if self._servo is None:
            self._servo = getattr(self._sdk_loader(), "Servo")(self.channel)
        return self._servo


class NullSteering:
    """Dirección ausente: para ensayos solo en recta (modo ESPERAR)."""

    def __init__(self) -> None:
        self.last_angle_deg: float | None = None

    def set_steering(self, angle_deg: float) -> None:
        if _finite(angle_deg) and abs(float(angle_deg)) > 0:
            raise RuntimeError("sin servo de dirección no se puede girar")
        self.last_angle_deg = 0.0

    def center(self) -> None:
        self.last_angle_deg = 0.0


def _finite(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value))
