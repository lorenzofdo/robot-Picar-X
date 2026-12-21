"""Zonas del mapa de la búsqueda y responsables de limpieza de cada una.

Lee ``config/zonas.json`` (local, no versionado: puede llevar los alias reales
del equipo) o, si no existe, ``config/zonas.example.json`` (alias de ejemplo
"Responsable A/B/C"). Las coordenadas son las de la odometría: origen en la
salida del robot, x hacia delante al arrancar, en centímetros. No mueve el robot.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

DEFAULT_PATH = Path("config/zonas.json")
EXAMPLE_PATH = Path("config/zonas.example.json")
NO_ZONE_ID = "SIN_ZONA"
MAX_FILE_BYTES = 256 * 1024
MAX_ID_CHARS = 32
MAX_TEXT_CHARS = 64


@dataclass(frozen=True)
class Zone:
    zone_id: str
    name: str
    x_cm: tuple[float, float]
    y_cm: tuple[float, float]
    assignees: tuple[str, ...]

    def contains(self, x_cm: float, y_cm: float) -> bool:
        return self.x_cm[0] <= x_cm <= self.x_cm[1] and self.y_cm[0] <= y_cm <= self.y_cm[1]

    def to_dict(self) -> dict[str, object]:
        return {"id": self.zone_id, "nombre": self.name, "x_cm": list(self.x_cm),
                "y_cm": list(self.y_cm), "responsables": list(self.assignees)}


@dataclass(frozen=True)
class Responsible:
    responsible_id: str
    alias: str


@dataclass(frozen=True)
class ZoneMap:
    width_cm: float
    height_cm: float
    zones: tuple[Zone, ...]
    responsibles: tuple[Responsible, ...]
    default_assignees: tuple[str, ...]

    def zone_for(self, x_cm: float, y_cm: float) -> Zone | None:
        """Primera zona que contiene el punto; None si no está en ninguna (o no es finito)."""
        if not (_is_number(x_cm) and _is_number(y_cm)):
            return None
        return next((z for z in self.zones if z.contains(float(x_cm), float(y_cm))), None)

    def assignees(self, zone: Zone | None) -> tuple[str, ...]:
        """Responsables de la zona; sin zona, los de ``por_defecto``."""
        return zone.assignees if zone is not None else self.default_assignees

    def locate(self, x_cm: float, y_cm: float) -> tuple[str, tuple[str, ...]]:
        """(id de zona o ``SIN_ZONA``, responsables) de un punto."""
        zone = self.zone_for(x_cm, y_cm)
        return (zone.zone_id if zone else NO_ZONE_ID), self.assignees(zone)

    def zone_by_id(self, zone_id: str | None) -> Zone | None:
        return next((z for z in self.zones if z.zone_id == zone_id), None)

    def alias_of(self, responsible_id: str) -> str | None:
        return next((r.alias for r in self.responsibles if r.responsible_id == responsible_id), None)

    def to_dict(self) -> dict[str, object]:
        return {
            "mapa": {"ancho_cm": self.width_cm, "alto_cm": self.height_cm},
            "zonas": [z.to_dict() for z in self.zones],
            "responsables": [{"id": r.responsible_id, "alias": r.alias} for r in self.responsibles],
            "por_defecto": list(self.default_assignees),
        }


def _is_number(value: object) -> bool:
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and math.isfinite(float(value)))


def _text(value: object, what: str, max_chars: int = MAX_TEXT_CHARS) -> str:
    if not isinstance(value, str) or not value.strip() or len(value.strip()) > max_chars \
            or not value.strip().isprintable():
        raise ValueError(f"{what} no es un texto válido")
    return value.strip()


def _range(value: object, what: str) -> tuple[float, float]:
    if not isinstance(value, list) or len(value) != 2 or not all(_is_number(v) for v in value):
        raise ValueError(f"{what} debe ser [mínimo, máximo]")
    low, high = float(value[0]), float(value[1])
    if low >= high:
        raise ValueError(f"{what}: el mínimo debe ser menor que el máximo")
    return low, high


def _ids(value: object, what: str, known: set[str] | None = None) -> tuple[str, ...]:
    if not isinstance(value, list) or not value:
        raise ValueError(f"{what} debe ser una lista no vacía")
    ids = tuple(_text(v, what, MAX_ID_CHARS) for v in value)
    if len(set(ids)) != len(ids):
        raise ValueError(f"{what} tiene identificadores repetidos")
    if known is not None and not set(ids) <= known:
        raise ValueError(f"{what} nombra responsables que no existen")
    return ids


def _parse_responsibles(data: object) -> tuple[Responsible, ...]:
    if not isinstance(data, list) or not data:
        raise ValueError("falta la lista de responsables")
    result = tuple(Responsible(_text(r.get("id"), "id de responsable", MAX_ID_CHARS),
                               _text(r.get("alias"), "alias de responsable"))
                   for r in data if isinstance(r, dict))
    if len(result) != len(data) or len({r.responsible_id for r in result}) != len(result):
        raise ValueError("responsables mal formados o repetidos")
    return result


def parse_zone_map(data: object) -> ZoneMap:
    """Valida el JSON de zonas; ValueError con el motivo si es inválido."""
    if not isinstance(data, dict):
        raise ValueError("el archivo de zonas debe ser un objeto JSON")
    mapa = data.get("mapa")
    if not isinstance(mapa, dict) or not _is_number(mapa.get("ancho_cm")) \
            or not _is_number(mapa.get("alto_cm")) or mapa["ancho_cm"] <= 0 or mapa["alto_cm"] <= 0:
        raise ValueError("mapa necesita ancho_cm y alto_cm positivos")
    responsibles = _parse_responsibles(data.get("responsables"))
    known = {r.responsible_id for r in responsibles}
    raw_zones = data.get("zonas")
    if not isinstance(raw_zones, list) or not all(isinstance(z, dict) for z in raw_zones):
        raise ValueError("zonas debe ser una lista de objetos")
    zones = tuple(Zone(_text(z.get("id"), "id de zona", MAX_ID_CHARS), _text(z.get("nombre"), "nombre de zona"),
                       _range(z.get("x_cm"), "x_cm"), _range(z.get("y_cm"), "y_cm"),
                       _ids(z.get("responsables"), "responsables de zona", known)) for z in raw_zones)
    ids = [z.zone_id for z in zones]
    if len(set(ids)) != len(ids) or NO_ZONE_ID in ids:
        raise ValueError("ids de zona repetidos o reservados")
    return ZoneMap(float(mapa["ancho_cm"]), float(mapa["alto_cm"]), zones, responsibles,
                   _ids(data.get("por_defecto"), "por_defecto", known))


def load_zones(path: str | Path | None = None) -> ZoneMap:
    """Carga ``path``; sin ruta, ``config/zonas.json`` y si falta, el ejemplo."""
    chosen = Path(path) if path is not None else (DEFAULT_PATH if DEFAULT_PATH.is_file() else EXAMPLE_PATH)
    try:
        if chosen.stat().st_size > MAX_FILE_BYTES:
            raise ValueError("el archivo de zonas es demasiado grande")
        return parse_zone_map(json.loads(chosen.read_text(encoding="utf-8")))
    except (OSError, json.JSONDecodeError) as error:
        raise ValueError(f"no se pudo leer {chosen.name}: {type(error).__name__}") from None
