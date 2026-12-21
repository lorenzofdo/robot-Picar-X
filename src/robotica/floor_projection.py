"""Proyección pinhole pura entre píxeles y suelo del robot."""

from __future__ import annotations

import math
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


@dataclass(frozen=True)
class Mark:
    u: float
    v: float
    x_cm: float
    y_cm: float


@dataclass(frozen=True)
class CameraCalibration:
    width: int
    height: int
    height_cm: float
    hfov_deg: float
    vfov_deg: float
    tilt_offset_deg: float = 0.0

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0 or self.height_cm <= 0:
            raise ValueError("tamaño y altura deben ser positivos")

    def pixel_to_floor(self, u: float, v: float, *, pan_deg: float, tilt_deg: float) -> tuple[float, float] | None:
        bearing, down = self._angles(u, v, pan_deg, tilt_deg)
        if down <= 0:
            return None
        distance = self.height_cm / math.tan(math.radians(down))
        return distance * math.cos(math.radians(bearing)), distance * math.sin(math.radians(bearing))

    def floor_to_pixel(self, x_cm: float, y_cm: float, *, pan_deg: float, tilt_deg: float) -> tuple[float, float] | None:
        distance = math.hypot(x_cm, y_cm)
        if distance <= 0:
            return None
        bearing = math.degrees(math.atan2(y_cm, x_cm)) - pan_deg
        down = math.degrees(math.atan2(self.height_cm, distance))
        u = self.width / 2 + self._fx() * math.tan(math.radians(bearing))
        vertical = down + tilt_deg - self.tilt_offset_deg
        v = self.height / 2 + self._fy() * math.tan(math.radians(vertical))
        return (u, v) if 0 <= u < self.width and 0 <= v < self.height else None

    def _angles(self, u: float, v: float, pan_deg: float, tilt_deg: float) -> tuple[float, float]:
        bearing = pan_deg + math.degrees(math.atan2(u - self.width / 2, self._fx()))
        down = -tilt_deg + self.tilt_offset_deg + math.degrees(math.atan2(v - self.height / 2, self._fy()))
        return bearing, down

    def _fx(self) -> float:
        return self.width / 2 / math.tan(math.radians(self.hfov_deg / 2))

    def _fy(self) -> float:
        return self.height / 2 / math.tan(math.radians(self.vfov_deg / 2))


@dataclass(frozen=True)
class FitResult:
    calibration: CameraCalibration
    mean_error_cm: float


def fit_from_marks(marks: Iterable[Mark], *, width: int, height: int, hfov_deg: float, vfov_deg: float,
                   initial_height_cm: float, initial_tilt_offset_deg: float, tilt_deg: float) -> FitResult:
    """Ajusta altura y offset por búsqueda coordenada, sin bibliotecas numéricas."""
    samples = tuple(marks)
    if len(samples) < 4:
        raise ValueError("hacen falta al menos cuatro marcas")
    best = (initial_height_cm, initial_tilt_offset_deg)
    step = 4.0
    for _ in range(8):
        candidates = ((best[0] + dh, best[1] + dt) for dh in (-step, 0, step) for dt in (-step, 0, step / 2))
        best = min((item for item in candidates if item[0] > 1), key=lambda item: _error(samples, width, height, hfov_deg, vfov_deg, item, tilt_deg))
        step /= 2
    camera = CameraCalibration(width, height, best[0], hfov_deg, vfov_deg, best[1])
    return FitResult(camera, round(_error(samples, width, height, hfov_deg, vfov_deg, best, tilt_deg), 3))


def _error(marks: tuple[Mark, ...], width: int, height: int, hfov: float, vfov: float,
           params: tuple[float, float], tilt_deg: float) -> float:
    camera = CameraCalibration(width, height, params[0], hfov, vfov, params[1])
    errors = []
    for mark in marks:
        point = camera.pixel_to_floor(mark.u, mark.v, pan_deg=0, tilt_deg=tilt_deg)
        if point is not None:
            errors.append(math.hypot(point[0] - mark.x_cm, point[1] - mark.y_cm))
    return sum(errors) / len(errors) if errors else float("inf")


def load_calibration(path: Path | str | None) -> tuple[CameraCalibration, float] | None:
    """Lee el JSON de ``tools/calibrar_camara_suelo.py``: (calibración, error medio cm) o None.

    None si no hay ruta, el fichero no existe o no es válido: sin calibración no se proyecta nada.
    """
    if path is None:
        return None
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        camera = CameraCalibration(int(data["width"]), int(data["height"]), float(data["height_cm"]),
                                   float(data["hfov_deg"]), float(data["vfov_deg"]),
                                   float(data.get("tilt_offset_deg", 0.0)))
        error = float(data.get("error_medio_cm", 0.0))
        valid = all(math.isfinite(v) for v in (camera.height_cm, camera.hfov_deg, camera.vfov_deg,
                                               camera.tilt_offset_deg, error))
        if not valid or not 0 < camera.hfov_deg < 180 or not 0 < camera.vfov_deg < 180:
            return None
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return camera, max(0.0, error)
