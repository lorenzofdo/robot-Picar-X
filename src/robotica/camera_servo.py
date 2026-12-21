"""Servos de la cámara (pan/tilt) del PiCar-X sobre la Robot HAT V4.

Mismo patrón que ``steering_backend``: el SDK ``robot_hat`` se carga en la
primera orden, los canales se validan por regex y el ángulo se limita antes y
después de sumar la corrección de centrado. Los movimientos se hacen con una
rampa lenta (pasos pequeños a velocidad máxima limitada) para no dar tirones a
la cámara. Cualquier fallo del SDK sale como ``CameraServoError`` para que quien
lo use pueda degradar (p. ej. desactivar la vigilancia) sin parar la misión.

Convención lógica: pan positivo = derecha, tilt positivo = arriba. Los canales
reales y el signo se miden en banco con ``scripts/check_camera_servo.sh``.

Posición inicial: el SDK no puede leer dónde está un servo al arrancar. Se SUPONE
que está en la posición de aparcamiento (pan 0, tilt ``PARK_TILT_DEG`` dentro de sus
límites), que es donde ``park()`` lo deja al terminar; la primera orden de cada eje
lo avisa en el log y la rampa parte de ahí. Si el servo estuviera en otro sitio, la
primera orden puede dar un movimiento brusco: por eso se aparca siempre al final.

Límite físico: tras invertir y sumar el centrado, el ángulo se recorta a la envolvente
de los límites lógicos del eje (espejada si está invertido), no a un rango simétrico.
"""

from __future__ import annotations

from collections.abc import Callable
import logging
from importlib import import_module
from math import ceil, isfinite
import re
import time
from typing import Any, Protocol

from robotica.steering_backend import MAX_OFFSET_DEG

LOGGER = logging.getLogger(__name__)
DEFAULT_STEERING_CHANNEL = "P1"
PARK_TILT_DEG = -30.0
_PWM_CHANNEL = re.compile(r"P(1[01]|[0-9])")


class CameraServoError(RuntimeError):
    """El servo de cámara o el SDK fallaron; quien lo use debe degradar."""


class CameraServoBackend(Protocol):
    def set_pan(self, deg: float) -> None: ...

    def set_tilt(self, deg: float) -> None: ...

    def park(self) -> None: ...


class RobotHatCameraServo:
    """Pan y tilt con ``robot_hat.Servo``; nunca usa ``Picarx()``."""

    def __init__(
        self,
        pan_channel: str,
        tilt_channel: str,
        *,
        steering_channel: str = DEFAULT_STEERING_CHANNEL,
        pan_offset: float = 0.0,
        tilt_offset: float = 0.0,
        invert_pan: bool = False,
        invert_tilt: bool = False,
        pan_limits: tuple[float, float] = (-35.0, 35.0),
        tilt_limits: tuple[float, float] = (-35.0, 20.0),
        max_deg_per_s: float = 60.0,
        step_deg: float = 3.0,
        sdk_loader: Callable[[], Any] | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        _validate_channels(pan_channel, tilt_channel, steering_channel)
        for name, offset in (("pan_offset", pan_offset), ("tilt_offset", tilt_offset)):
            if not _finite(offset) or abs(offset) > MAX_OFFSET_DEG:
                raise ValueError(f"{name} debe estar entre ±{MAX_OFFSET_DEG}")
        for name, value in (("max_deg_per_s", max_deg_per_s), ("step_deg", step_deg)):
            if not _finite(value) or value <= 0:
                raise ValueError(f"{name} debe ser un número finito > 0")
        self._axes = {
            "pan": _Axis(pan_channel, float(pan_offset), bool(invert_pan), _limits(pan_limits)),
            "tilt": _Axis(tilt_channel, float(tilt_offset), bool(invert_tilt), _limits(tilt_limits)),
        }
        self._max_deg_per_s = float(max_deg_per_s)
        self._step_deg = float(step_deg)
        self._sdk_loader = sdk_loader or (lambda: import_module("robot_hat"))
        self._sleep = sleep
        self._servos: dict[str, Any] = {}
        # Posición supuesta (aparcamiento) hasta la primera orden de cada eje; se avisa una vez por eje.
        self._position = {"pan": self._axes["pan"].clamp(0.0), "tilt": self._axes["tilt"].clamp(PARK_TILT_DEG)}
        self._assumed = {"pan", "tilt"}
        self.last_pan_deg: float | None = None
        self.last_tilt_deg: float | None = None

    def set_pan(self, deg: float) -> None:
        self._move("pan", deg)
        self.last_pan_deg = self._position["pan"]

    def set_tilt(self, deg: float) -> None:
        self._move("tilt", deg)
        self.last_tilt_deg = self._position["tilt"]

    def park(self) -> None:
        """Pan al centro y tilt hacia abajo (mirando al suelo)."""
        self.set_pan(0.0)
        self.set_tilt(PARK_TILT_DEG)

    def _move(self, name: str, deg: float) -> None:
        if not _finite(deg):
            raise ValueError("deg debe ser un número finito")
        axis = self._axes[name]
        target = axis.clamp(float(deg))
        if name in self._assumed:
            self._assumed.discard(name)
            LOGGER.warning("servo de cámara %s (%s): posición inicial supuesta = aparcamiento (%+g°); "
                           "la primera orden puede ser brusca si no estaba ahí", name, axis.channel,
                           self._position[name])
        start = self._position[name]
        delta = target - start
        steps = max(1, ceil(abs(delta) / self._step_deg - 1e-9))
        pause = abs(delta) / steps / self._max_deg_per_s
        for i in range(1, steps + 1):
            position = target if i == steps else start + delta * i / steps
            self._write(name, axis, position)
            self._position[name] = position
            if i < steps:
                self._sleep(pause)

    def _write(self, name: str, axis: "_Axis", logical: float) -> None:
        try:
            servo = self._servos.get(name)
            if servo is None:
                servo = getattr(self._sdk_loader(), "Servo")(axis.channel)
                self._servos[name] = servo
            servo.angle(axis.physical(logical))
        except Exception as exc:  # noqa: BLE001 - cualquier fallo del SDK/bus se tipa
            raise CameraServoError(f"servo de cámara {name} ({axis.channel}): {exc}") from exc


class NullCameraServo:
    """Servo de cámara ausente (vigilancia desactivada): no mueve nada."""

    def __init__(self) -> None:
        self.last_pan_deg: float | None = None
        self.last_tilt_deg: float | None = None

    def set_pan(self, deg: float) -> None:
        _require_finite(deg)
        self.last_pan_deg = float(deg)

    def set_tilt(self, deg: float) -> None:
        _require_finite(deg)
        self.last_tilt_deg = float(deg)

    def park(self) -> None:
        self.last_pan_deg = 0.0
        self.last_tilt_deg = PARK_TILT_DEG


class _Axis:
    def __init__(self, channel: str, offset: float, invert: bool, limits: tuple[float, float]) -> None:
        self.channel = channel
        self.offset = offset
        self.invert = invert
        self.limits = limits
        # Envolvente física: los límites lógicos espejados si el eje está invertido.
        self.physical_limits = (-limits[1], -limits[0]) if invert else limits

    def clamp(self, deg: float) -> float:
        return max(self.limits[0], min(self.limits[1], deg))

    def physical(self, logical: float) -> float:
        value = (-logical if self.invert else logical) + self.offset
        # Tras sumar el centrado se vuelve a limitar a la envolvente física (espejada si está invertido).
        low, high = self.physical_limits
        return max(low, min(high, value))


def _validate_channels(pan: object, tilt: object, steering: object) -> None:
    for name, channel in (("pan_channel", pan), ("tilt_channel", tilt), ("steering_channel", steering)):
        if not isinstance(channel, str) or not _PWM_CHANNEL.fullmatch(channel):
            raise ValueError(f"{name} debe ser P0..P11")
    if pan == tilt:
        raise ValueError("pan_channel y tilt_channel no pueden ser el mismo canal")
    if steering in (pan, tilt):
        raise ValueError(f"el canal {steering} es el de la dirección: no se puede usar para la cámara")


def _limits(limits: tuple[float, float]) -> tuple[float, float]:
    try:
        low, high = limits
    except (TypeError, ValueError) as exc:
        raise ValueError("los límites deben ser (mínimo, máximo)") from exc
    if not (_finite(low) and _finite(high)) or not low <= 0 <= high or low >= high:
        raise ValueError("los límites deben ser finitos con mínimo <= 0 <= máximo")
    return float(low), float(high)


def _require_finite(deg: object) -> None:
    if not _finite(deg):
        raise ValueError("deg debe ser un número finito")


def _finite(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value))
