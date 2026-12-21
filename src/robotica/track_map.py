"""Plano de la pista para el mapa de residuos: tramos, bahías y posición sobre la línea.

La pista se describe en ``pista.json`` como una lista de tramos que se recorren en
orden desde la salida (``x=0, y=0``, mirando hacia +x; +y queda a la izquierda):

    {"nombre": "Pista del reto",
     "tramos": [{"tipo": "recta", "cm": 60},
                {"tipo": "curva", "radio_cm": 60, "grados": 60, "sentido": "izquierda"},
                {"tipo": "recta", "cm": 50}],
     "bahias": [{"id": "BAHIA-1", "cm": 172.8}]}

``cm`` de cada bahía es la distancia recorrida por la línea desde la salida hasta
la banda de la bahía. Con eso se dibuja la pista y se sabe dónde está cada bahía
sin sensores de posición. Por defecto se usa la misma pista que el simulador.

Módulo puro: solo lee el JSON y hace geometría; no toca hardware.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from os import PathLike
from pathlib import Path
from typing import Any

MAX_TRAMOS = 30
MAX_BAHIAS = 12
MAX_TOTAL_CM = 2000.0
MAX_FILE_BYTES = 64 * 1024
POSITION_SOURCES = ("simulacion", "odometria", "bahia")


@dataclass(frozen=True)
class Segment:
    kind: str  # "recta" | "curva"
    length_cm: float
    radius_cm: float = 0.0
    turn: int = 0  # +1 izquierda, -1 derecha


@dataclass(frozen=True)
class Bay:
    bay_id: str
    s_cm: float


@dataclass(frozen=True)
class Pose:
    x_cm: float
    y_cm: float
    heading_deg: float
    source: str

    def to_dict(self) -> dict[str, Any]:
        return {"x_cm": round(self.x_cm, 1), "y_cm": round(self.y_cm, 1),
                "heading_deg": round(self.heading_deg, 1), "source": self.source}


class TrackMap:
    def __init__(self, name: str, segments: tuple[Segment, ...], bays: tuple[Bay, ...]) -> None:
        if not segments:
            raise ValueError("la pista necesita al menos un tramo")
        self.name = name
        self.segments = segments
        self.length_cm = sum(seg.length_cm for seg in segments)
        if self.length_cm > MAX_TOTAL_CM:
            raise ValueError(f"la pista no puede medir más de {MAX_TOTAL_CM:.0f} cm")
        ids = [bay.bay_id for bay in bays]
        if len(set(ids)) != len(ids):
            raise ValueError("hay bahías con el mismo id")
        for bay in bays:
            if not 0 <= bay.s_cm <= self.length_cm:
                raise ValueError(f"la bahía {bay.bay_id} está fuera de la pista (0-{self.length_cm:.0f} cm)")
        self.bays = tuple(sorted(bays, key=lambda bay: bay.s_cm))

    # --- geometría ------------------------------------------------------
    def point_at(self, s_cm: float) -> tuple[float, float, float]:
        """(x, y, rumbo en grados) a ``s_cm`` cm de la salida, recorriendo la línea."""
        s = min(max(float(s_cm), 0.0), self.length_cm)
        x = y = heading = 0.0
        for seg in self.segments:
            step = min(s, seg.length_cm)
            x, y, heading = _advance(x, y, heading, seg, step)
            s -= step
            if s <= 0:
                break
        return x, y, math.degrees(heading)

    def polyline(self, step_cm: float = 5.0) -> list[tuple[float, float]]:
        step = max(1.0, float(step_cm))
        count = max(1, math.ceil(self.length_cm / step))
        return [self.point_at(i * self.length_cm / count)[:2] for i in range(count + 1)]

    def bay_pose(self, bay_id: str) -> Pose | None:
        for bay in self.bays:
            if bay.bay_id == bay_id:
                x, y, heading = self.point_at(bay.s_cm)
                return Pose(x, y, heading, "bahia")
        return None

    def to_dict(self) -> dict[str, Any]:
        """Lo que necesita el mapa del panel: línea, bahías y límites para el dibujo."""
        line = [[round(x, 1), round(y, 1)] for x, y in self.polyline()]
        bays = []
        for bay in self.bays:
            x, y, heading = self.point_at(bay.s_cm)
            bays.append({"id": bay.bay_id, "cm": round(bay.s_cm, 1), "x_cm": round(x, 1),
                         "y_cm": round(y, 1), "heading_deg": round(heading, 1)})
        return {"nombre": self.name, "longitud_cm": round(self.length_cm, 1), "linea": line, "bahias": bays}


def _advance(x: float, y: float, heading: float, seg: Segment, step: float) -> tuple[float, float, float]:
    if seg.kind == "recta" or step == 0:
        return x + step * math.cos(heading), y + step * math.sin(heading), heading
    turn = seg.turn * step / seg.radius_cm
    cx = x - seg.turn * seg.radius_cm * math.sin(heading)
    cy = y + seg.turn * seg.radius_cm * math.cos(heading)
    new_heading = heading + turn
    return (cx + seg.turn * seg.radius_cm * math.sin(new_heading),
            cy - seg.turn * seg.radius_cm * math.cos(new_heading), new_heading)


# --- carga y validación -------------------------------------------------
def _number(value: Any, name: str, low: float, high: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} debe ser un número")
    if not low <= value <= high:
        raise ValueError(f"{name} debe estar entre {low:g} y {high:g}")
    return float(value)


def _text(value: Any, name: str, max_chars: int = 40) -> str:
    if not isinstance(value, str) or not value.strip() or len(value) > max_chars:
        raise ValueError(f"{name} debe ser un texto de 1 a {max_chars} caracteres")
    return value.strip()


def track_from_dict(data: Any) -> TrackMap:
    if not isinstance(data, dict):
        raise ValueError("la pista debe ser un objeto JSON")
    raw_segments = data.get("tramos")
    if not isinstance(raw_segments, list) or not 1 <= len(raw_segments) <= MAX_TRAMOS:
        raise ValueError(f"'tramos' debe ser una lista de 1 a {MAX_TRAMOS} tramos")
    segments = []
    for index, raw in enumerate(raw_segments, start=1):
        if not isinstance(raw, dict):
            raise ValueError(f"el tramo {index} debe ser un objeto")
        kind = raw.get("tipo")
        if kind == "recta":
            segments.append(Segment("recta", _number(raw.get("cm"), f"tramo {index}: cm", 1, MAX_TOTAL_CM)))
        elif kind == "curva":
            radius = _number(raw.get("radio_cm"), f"tramo {index}: radio_cm", 10, 500)
            degrees = _number(raw.get("grados"), f"tramo {index}: grados", 1, 360)
            side = raw.get("sentido")
            if side not in ("izquierda", "derecha"):
                raise ValueError(f"tramo {index}: sentido debe ser 'izquierda' o 'derecha'")
            segments.append(Segment("curva", radius * math.radians(degrees), radius,
                                    1 if side == "izquierda" else -1))
        else:
            raise ValueError(f"tramo {index}: tipo debe ser 'recta' o 'curva'")
    raw_bays = data.get("bahias", [])
    if not isinstance(raw_bays, list) or len(raw_bays) > MAX_BAHIAS:
        raise ValueError(f"'bahias' debe ser una lista de como mucho {MAX_BAHIAS}")
    bays = []
    for index, raw in enumerate(raw_bays, start=1):
        if not isinstance(raw, dict):
            raise ValueError(f"la bahía {index} debe ser un objeto")
        bays.append(Bay(_text(raw.get("id"), f"bahía {index}: id"),
                        _number(raw.get("cm"), f"bahía {index}: cm", 0, MAX_TOTAL_CM)))
    name = _text(data.get("nombre", "Pista"), "nombre", 80)
    return TrackMap(name, tuple(segments), tuple(bays))


def load_track(path: str | PathLike[str]) -> TrackMap:
    target = Path(path)
    if target.stat().st_size > MAX_FILE_BYTES:
        raise ValueError("pista.json es demasiado grande")
    return track_from_dict(json.loads(target.read_text(encoding="utf-8")))


DEFAULT_TRACK = {
    "nombre": "Pista del simulador (recta, curva a la izquierda y bahía)",
    "tramos": [{"tipo": "recta", "cm": 60},
               {"tipo": "curva", "radio_cm": 60, "grados": 60, "sentido": "izquierda"},
               {"tipo": "recta", "cm": 50}],
    "bahias": [{"id": "BAHIA-1", "cm": 60 + 60 * math.pi / 3 + 50}],
}


def default_track() -> TrackMap:
    return track_from_dict(DEFAULT_TRACK)


def clean_position(value: Any) -> dict[str, Any] | None:
    """Posición válida para guardar con una incidencia, o None."""
    if not isinstance(value, dict) or value.get("source") not in POSITION_SOURCES:
        return None
    try:
        x = _number(value.get("x_cm"), "x_cm", -10000, 10000)
        y = _number(value.get("y_cm"), "y_cm", -10000, 10000)
    except ValueError:
        return None
    out: dict[str, Any] = {"x_cm": round(x, 1), "y_cm": round(y, 1), "source": value["source"]}
    heading = value.get("heading_deg")
    if isinstance(heading, (int, float)) and not isinstance(heading, bool) and math.isfinite(heading):
        out["heading_deg"] = round(float(heading), 1)
    return out
