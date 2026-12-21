"""Localiza y fusiona avistamientos de residuos sin controlar el robot."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable

from robotica.blob_candidates import find_candidates
from robotica.camera_grabber import Frame
from robotica.floor_projection import CameraCalibration

MAX_RANGE_CM = 300.0  # más lejos el ángulo al suelo es tan pequeño que el error se dispara
BOX_BASE_FRACTION = 0.75  # punto de apoyo en el suelo: tres cuartos hacia abajo de la caja
FALLBACK_V_FRACTION = 0.85  # sin caja ni blob: centro inferior de la imagen
ANCHOR_BOX, ANCHOR_BLOB, ANCHOR_IMAGE = "caja", "blob", "centro_inferior"


@dataclass(frozen=True)
class MapPose:
    x_cm: float
    y_cm: float
    heading_deg: float


@dataclass(frozen=True)
class Sighting:
    x_cm: float
    y_cm: float
    uncertainty_cm: float


def locate_residue(u: float, v: float, pan_deg: float, tilt_deg: float, pose: MapPose,
                   calibration: CameraCalibration, odometry_uncertainty_cm: float) -> Sighting:
    """Convierte un centro de detección a coordenadas del mapa de la búsqueda.

    Marco del mapa (search_state.map_pose / search_map): x hacia delante desde la
    salida, y POSITIVA A LA DERECHA, ``heading_deg`` en grados HORARIOS con 0 = +x.
    ``floor_projection`` devuelve (adelante, derecha) respecto al robot (bearing
    positivo hacia la derecha), que ya es el mismo sentido que el mapa; por eso la
    rotación horaria es: adelante = (cos h, sin h), derecha = (-sin h, cos h).
    Con h = 90 el robot mira a +y y su derecha apunta a -x.
    """
    floor = calibration.pixel_to_floor(u, v, pan_deg=pan_deg, tilt_deg=tilt_deg)
    if floor is None:
        raise ValueError("el píxel no intersecta el suelo")
    angle = math.radians(pose.heading_deg)  # horario, 0 = +x
    forward, right = floor
    x = pose.x_cm + forward * math.cos(angle) - right * math.sin(angle)
    y = pose.y_cm + forward * math.sin(angle) + right * math.cos(angle)
    uncertainty = max(0.0, odometry_uncertainty_cm) + 0.08 * math.hypot(*floor)
    return Sighting(round(x, 3), round(y, 3), round(uncertainty, 3))


def merge_sightings(sightings: Iterable[Sighting], *, threshold_cm: float = 30.0) -> tuple[Sighting, bool]:
    """Fusiona avistamientos próximos con pesos inversos a la incertidumbre."""
    values = tuple(sightings)
    if not values:
        raise ValueError("hace falta al menos un avistamiento")
    same = all(math.hypot(value.x_cm - values[0].x_cm, value.y_cm - values[0].y_cm) <= threshold_cm for value in values[1:])
    if not same:
        return values[0], False
    weights = [1 / max(value.uncertainty_cm, 0.1) ** 2 for value in values]
    total = sum(weights)
    x = sum(value.x_cm * weight for value, weight in zip(values, weights)) / total
    y = sum(value.y_cm * weight for value, weight in zip(values, weights)) / total
    return Sighting(round(x, 3), round(y, 3), round(math.sqrt(1 / total), 3)), True


@dataclass(frozen=True)
class FrameSighting:
    x_cm: float
    y_cm: float
    uncertainty_cm: float
    anchor: str  # de dónde salió el píxel: caja | blob | centro_inferior


def _valid_box(box: Any, frame: Frame) -> tuple[float, float, float, float] | None:
    try:
        x, y, w, h = (float(v) for v in box)
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (x, y, w, h)) or w <= 0 or h <= 0:
        return None
    if x >= frame.width or y >= frame.height or x + w <= 0 or y + h <= 0:
        return None
    return x, y, w, h


def pick_pixel(frame: Frame, box: Any = None) -> tuple[float, float, str]:
    """Píxel (u, v) del residuo en el fotograma: caja del modelo > mejor blob > centro inferior."""
    valid = _valid_box(box, frame) if box is not None else None
    anchor = ANCHOR_BOX
    if valid is None:
        try:
            blobs = find_candidates(frame)
        except Exception:  # noqa: BLE001 - el blob es solo una ayuda; sin él, centro inferior
            blobs = ()
        if blobs:
            top = blobs[0]
            valid, anchor = (float(top.x), float(top.y), float(top.width), float(top.height)), ANCHOR_BLOB
    if valid is None:
        return frame.width / 2, frame.height * FALLBACK_V_FRACTION, ANCHOR_IMAGE
    x, y, w, h = valid
    u = min(max(x + w / 2, 0.0), frame.width - 1.0)
    v = min(max(y + h * BOX_BASE_FRACTION, 0.0), frame.height - 1.0)
    return u, v, anchor


def locate_in_frame(frame: Frame, box: Any, pan_deg: float, tilt_deg: float, pose: MapPose,
                    calibration: CameraCalibration, *, calibration_error_cm: float = 0.0,
                    odometry_uncertainty_cm: float = 10.0) -> FrameSighting | None:
    """Posición de la basura en el mapa a partir del fotograma, o None si no se puede estimar."""
    u, v, anchor = pick_pixel(frame, box)
    # el píxel está en el tamaño del fotograma; la calibración puede ser de otro tamaño
    cu, cv = u * calibration.width / frame.width, v * calibration.height / frame.height
    floor = calibration.pixel_to_floor(cu, cv, pan_deg=pan_deg, tilt_deg=tilt_deg)
    if floor is None or math.hypot(*floor) > MAX_RANGE_CM:
        return None
    sighting = locate_residue(cu, cv, pan_deg, tilt_deg, pose, calibration,
                              odometry_uncertainty_cm + max(0.0, calibration_error_cm))
    return FrameSighting(sighting.x_cm, sighting.y_cm, sighting.uncertainty_cm, anchor)
