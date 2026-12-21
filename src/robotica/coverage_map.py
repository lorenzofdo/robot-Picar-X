"""Mapa de cobertura H4 a partir de telemetría e incidencias ya registradas.

No consulta la HAT ni manda órdenes. Las poses provienen de odometría estimada;
por ello el SVG nunca debe interpretarse como una localización física medida.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from html import escape
import json
import math
from pathlib import Path
from typing import Any, Iterable, Mapping


@dataclass(frozen=True)
class Zone:
    identifier: str
    name: str
    x_cm: float
    y_cm: float
    width_cm: float
    height_cm: float


@dataclass(frozen=True)
class MapConfig:
    width_cm: float
    height_cm: float
    zones: tuple[Zone, ...]


@dataclass(frozen=True)
class MapIncident:
    incident_id: str
    status: str
    category: str
    x_cm: float
    y_cm: float


@dataclass(frozen=True)
class CoverageResult:
    config: MapConfig
    cell_cm: int
    visited_cells: frozenset[tuple[int, int]]
    route: tuple[tuple[float, float], ...]
    avoidance_points: tuple[tuple[float, float], ...]
    stuck_points: tuple[tuple[float, float], ...]
    incidents: tuple[MapIncident, ...]
    zone_percentages: Mapping[str, float | None]


def _number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _mapping(value: object) -> Mapping[str, Any]:
    return value if isinstance(value, Mapping) else {}


def _first_number(source: Mapping[str, Any], names: Iterable[str]) -> float | None:
    for name in names:
        number = _number(source.get(name))
        if number is not None:
            return number
    return None


def _bounds(source: Mapping[str, Any]) -> tuple[float, float, float, float] | None:
    x = _first_number(source, ("x_cm", "x"))
    y = _first_number(source, ("y_cm", "y"))
    width = _first_number(source, ("ancho_cm", "width_cm", "ancho", "width"))
    height = _first_number(source, ("alto_cm", "height_cm", "alto", "height"))
    if None in (x, y, width, height) or width <= 0 or height <= 0:
        return None
    return x, y, width, height


def parse_map_config(data: Mapping[str, Any]) -> MapConfig:
    """Parsea el contrato mínimo de zonas, rechazando un mapa ambiguo."""
    map_data = _mapping(data.get("mapa") or data.get("map"))
    width = _first_number(map_data, ("ancho_cm", "width_cm", "ancho", "width"))
    height = _first_number(map_data, ("alto_cm", "height_cm", "alto", "height"))
    if width is None or height is None or width <= 0 or height <= 0:
        raise ValueError("zonas: mapa debe declarar ancho_cm y alto_cm positivos")
    zones: list[Zone] = []
    raw_zones = data.get("zonas", data.get("zones", ()))
    if not isinstance(raw_zones, list):
        raise ValueError("zonas: zonas debe ser una lista")
    for index, raw in enumerate(raw_zones):
        zone = _mapping(raw)
        bounds = _bounds(zone)
        if bounds is None:
            raise ValueError(f"zonas: geometría no válida en zona {index + 1}")
        identifier = str(zone.get("id", f"zona-{index + 1}"))
        zones.append(Zone(identifier, str(zone.get("nombre", identifier)), *bounds))
    return MapConfig(width, height, tuple(zones))


def load_map_config(path: str | Path) -> MapConfig:
    with Path(path).open(encoding="utf-8") as handle:
        data = json.load(handle)
    if not isinstance(data, Mapping):
        raise ValueError("zonas: el JSON raíz debe ser un objeto")
    return parse_map_config(data)


def _clip(point: tuple[float, float], config: MapConfig) -> tuple[float, float]:
    return max(0.0, min(config.width_cm, point[0])), max(0.0, min(config.height_cm, point[1]))


def _extract_point(record: Mapping[str, Any]) -> tuple[float, float] | None:
    for key in ("odometria", "odometry", "pose", "posicion", "position", "ubicacion", "location"):
        nested = _mapping(record.get(key))
        x, y = _first_number(nested, ("x_cm", "x")), _first_number(nested, ("y_cm", "y"))
        if x is not None and y is not None:
            return x, y
    x, y = _first_number(record, ("x_cm", "x")), _first_number(record, ("y_cm", "y"))
    return (x, y) if x is not None and y is not None else None


def _event_state(record: Mapping[str, Any]) -> str:
    nested = _mapping(record.get("exploracion") or record.get("exploration"))
    return " ".join(str(part).upper() for part in (record.get("event"), record.get("estado"), nested.get("estado")))


def _incident(record: Mapping[str, Any], config: MapConfig) -> MapIncident | None:
    point = _extract_point(record)
    identifier = record.get("incident_id", record.get("id"))
    if point is None or not isinstance(identifier, str) or not identifier:
        return None
    return MapIncident(identifier, str(record.get("status", "pendiente")),
                       str(record.get("category", "sin_clase")), *_clip(point, config))


def _cell(point: tuple[float, float], config: MapConfig, cell_cm: int) -> tuple[int, int]:
    columns = max(1, math.ceil(config.width_cm / cell_cm))
    rows = max(1, math.ceil(config.height_cm / cell_cm))
    return min(columns - 1, int(point[0] / cell_cm)), min(rows - 1, int(point[1] / cell_cm))


def _percentage(zone: Zone, cells: frozenset[tuple[int, int]], cell_cm: int) -> float | None:
    all_cells = {(column, row) for column in range(math.ceil((zone.x_cm + zone.width_cm) / cell_cm))
                 for row in range(math.ceil((zone.y_cm + zone.height_cm) / cell_cm))
                 if zone.x_cm <= (column + .5) * cell_cm < zone.x_cm + zone.width_cm
                 and zone.y_cm <= (row + .5) * cell_cm < zone.y_cm + zone.height_cm}
    return None if not all_cells else 100 * len(all_cells & cells) / len(all_cells)


def build_coverage(telemetry: Iterable[Mapping[str, Any]], incidents: Iterable[Mapping[str, Any]],
                   zones: Mapping[str, Any] | MapConfig, *, cell_cm: int = 10) -> CoverageResult:
    """Agrupa poses en celdas de 10 cm y conserva eventos representables."""
    if not isinstance(cell_cm, int) or cell_cm <= 0:
        raise ValueError("cell_cm debe ser entero positivo")
    config = zones if isinstance(zones, MapConfig) else parse_map_config(zones)
    route, avoided, stuck, visited = [], [], [], set()
    for record in telemetry:
        if not isinstance(record, Mapping):
            continue
        point = _extract_point(record)
        if point is None:
            continue
        point = _clip(point, config)
        route.append(point)
        visited.add(_cell(point, config, cell_cm))
        state = _event_state(record)
        if "ESQUIV" in state:
            avoided.append(point)
        if "ATASC" in state:
            stuck.append(point)
    found = tuple(item for record in incidents if isinstance(record, Mapping)
                  if (item := _incident(record, config)) is not None)
    cells = frozenset(visited)
    percentages = {zone.identifier: _percentage(zone, cells, cell_cm) for zone in config.zones}
    return CoverageResult(config, cell_cm, cells, tuple(route), tuple(avoided), tuple(stuck), found, percentages)


def _screen(point: tuple[float, float], result: CoverageResult, scale: float) -> tuple[float, float]:
    return point[0] * scale + 30, (result.config.height_cm - point[1]) * scale + 30


def _svg_text(text: str, x: float, y: float, *, size: int = 12) -> str:
    return f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}">{escape(text)}</text>'


def _incident_color(status: str) -> str:
    return {"retirada": "#1b7f3b", "descartada": "#777", "avisada": "#2463a8"}.get(status.lower(), "#c22")


def render_svg(result: CoverageResult) -> str:
    """Crea un SVG autocontenido, apto para adjuntar sin dependencias web."""
    scale, width = 4.0, result.config.width_cm * 4 + 280
    height = result.config.height_cm * 4 + 100
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0f}" height="{height:.0f}" viewBox="0 0 {width:.0f} {height:.0f}">',
             '<rect width="100%" height="100%" fill="white"/>', '<g font-family="sans-serif">']
    for zone in result.config.zones:
        x, y = _screen((zone.x_cm, zone.y_cm + zone.height_cm), result, scale)
        parts.extend([f'<rect x="{x:.1f}" y="{y:.1f}" width="{zone.width_cm * scale:.1f}" height="{zone.height_cm * scale:.1f}" fill="#e7f2ff" stroke="#589"/>',
                      _svg_text(f"{zone.name}: {result.zone_percentages[zone.identifier] or 0:.1f}%", x + 3, y + 15)])
    for column, row in result.visited_cells:
        x, y = _screen((column * result.cell_cm, (row + 1) * result.cell_cm), result, scale)
        parts.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{result.cell_cm * scale:.1f}" height="{result.cell_cm * scale:.1f}" fill="#8ed081" opacity=".55"/>')
    if result.route:
        points = " ".join(f"{x:.1f},{y:.1f}" for x, y in (_screen(point, result, scale) for point in result.route))
        parts.append(f'<polyline points="{points}" fill="none" stroke="#174a8b" stroke-width="2"/>')
    for point, color, label in ((p, "#f39c12", "E") for p in result.avoidance_points):
        x, y = _screen(point, result, scale); parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="{color}"/><text x="{x + 6:.1f}" y="{y:.1f}">{label}</text>')
    for point in result.stuck_points:
        x, y = _screen(point, result, scale); parts.append(f'<path d="M{x-5:.1f},{y-5:.1f} L{x+5:.1f},{y+5:.1f} M{x+5:.1f},{y-5:.1f} L{x-5:.1f},{y+5:.1f}" stroke="#b11" stroke-width="2"/>')
    for incident in result.incidents:
        x, y = _screen((incident.x_cm, incident.y_cm), result, scale)
        parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="6" fill="{_incident_color(incident.status)}"/><title>{escape(incident.incident_id)}: {escape(incident.category)} ({escape(incident.status)})</title>')
    legend_x = result.config.width_cm * scale + 55
    parts.extend([_svg_text("Mapa de cobertura", legend_x, 45, size=16),
                  _svg_text("Verde: celda visitada (10 cm)", legend_x, 70),
                  _svg_text("Azul: ruta · Naranja E: esquiva", legend_x, 90),
                  _svg_text("Rojo X: atasco · punto: incidencia", legend_x, 110),
                  _svg_text("Posición estimada (odometría); no equivale a localización medida.", 30, height - 35),
                  f'<line x1="30" y1="{height - 20:.1f}" x2="{30 + result.cell_cm * scale:.1f}" y2="{height - 20:.1f}" stroke="black" stroke-width="3"/>',
                  _svg_text(f"{result.cell_cm} cm", 30, height - 5)])
    if not result.route and not result.incidents:
        parts.append(_svg_text("SIN DATOS: no hay poses ni incidencias representables.", 30, 22, size=14))
    return "".join(parts) + "</g></svg>"


def _json_lines(path: Path) -> list[Mapping[str, Any]]:
    records: list[Mapping[str, Any]] = []
    try:
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                value = json.loads(line)
                if isinstance(value, Mapping): records.append(value)
            except json.JSONDecodeError:
                continue
    except OSError:
        pass
    return records


def generate_map(session: str | Path, zones: str | Path, output: str | Path) -> CoverageResult:
    """Lee JSONL de sesión sin modificarlo y escribe el SVG solicitado."""
    telemetry: list[Mapping[str, Any]] = []; incidents: list[Mapping[str, Any]] = []
    for file in Path(session).rglob("*.jsonl"):
        target = incidents if "incidenc" in file.name.lower() else telemetry
        target.extend(_json_lines(file))
    result = build_coverage(telemetry, incidents, load_map_config(zones))
    Path(output).write_text(render_svg(result), encoding="utf-8")
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Genera un SVG de cobertura estimada; no mueve el robot.")
    parser.add_argument("--sesion", required=True, type=Path)
    parser.add_argument("--zonas", required=True, type=Path)
    parser.add_argument("--salida", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        result = generate_map(args.sesion, args.zonas, args.salida)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        parser.error(str(error))
    print(f"SVG generado: {args.salida} · celdas visitadas: {len(result.visited_cells)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
