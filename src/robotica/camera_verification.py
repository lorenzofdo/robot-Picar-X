"""Contraste de la verificación en banco de los servos de la cámara con la configuración de la misión.

``scripts/check_camera_servo.sh`` añade una entrada por canal probado a
``registros/verificacion_servo_camara.json`` (lista JSON). Para activar la vigilancia con la
cámara real hace falta que, para cada canal usado, la ÚLTIMA entrada de ese canal sea válida
(``estado`` completa y conclusión ``ok``), que el eje medido (pan/tilt) sea el que la misión le
asigna con ``--pan-pin``/``--tilt-pin``, y se aplican el signo (``invertir_sugerido``) y el rango
útil medido (``rango_util``) como límites del servo.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import isfinite
from pathlib import Path
from typing import Any

DEFAULT_VERIFICATION_PATH = "registros/verificacion_servo_camara.json"
CODE_MISSING = "CAMERA_VERIFICATION_MISSING"


class CameraVerificationError(ValueError):
    """La verificación en banco falta, no es válida o no cuadra con la configuración; ``code`` es el motivo."""

    def __init__(self, code: str) -> None:
        super().__init__(code)
        self.code = code


@dataclass(frozen=True)
class AxisSettings:
    channel: str
    invert: bool
    limits: tuple[float, float]


@dataclass(frozen=True)
class CameraVerification:
    pan: AxisSettings
    tilt: AxisSettings


def _number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value):
        return None
    return float(value)


def _load_entries(path: Path) -> list[Any]:
    try:
        loaded = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise CameraVerificationError(CODE_MISSING) from error
    if not isinstance(loaded, list):
        raise CameraVerificationError(CODE_MISSING)
    return loaded


def _last_entry(entries: list[Any], channel: str) -> dict[str, Any]:
    for item in reversed(entries):
        if isinstance(item, dict) and item.get("canal") == channel:
            return item
    raise CameraVerificationError(f"{CODE_MISSING}_CHANNEL:{channel}")


def _axis_settings(entry: dict[str, Any], channel: str, expected_axis: str) -> AxisSettings:
    conclusion = entry.get("conclusion")
    conclusion = conclusion if isinstance(conclusion, dict) else {}
    not_ok = CameraVerificationError(f"CAMERA_VERIFICATION_NOT_OK:{channel}")
    if entry.get("estado") != "completa" or conclusion.get("ok") is not True:
        raise not_ok
    axis = entry.get("eje")
    if axis not in ("pan", "tilt"):
        raise not_ok
    invert = conclusion.get("invertir_sugerido")
    ranges = entry.get("rango_util")
    ranges = ranges if isinstance(ranges, dict) else {}
    high, low = _number(ranges.get("positivo_deg")), _number(ranges.get("negativo_deg"))
    if not isinstance(invert, bool) or high is None or low is None:
        raise not_ok
    limits = (min(low, 0.0), max(high, 0.0))
    if limits[0] >= limits[1]:
        raise not_ok
    if axis != expected_axis:
        raise CameraVerificationError(f"CAMERA_VERIFICATION_AXIS_MISMATCH:{channel}")
    return AxisSettings(channel, invert, limits)


def load_camera_verification(path: str | Path, pan_pin: str, tilt_pin: str) -> CameraVerification:
    """Ajustes medidos de ``pan_pin`` (eje pan) y ``tilt_pin`` (eje tilt); lanza ``CameraVerificationError``."""
    entries = _load_entries(Path(path))
    return CameraVerification(
        pan=_axis_settings(_last_entry(entries, pan_pin), pan_pin, "pan"),
        tilt=_axis_settings(_last_entry(entries, tilt_pin), tilt_pin, "tilt"),
    )
