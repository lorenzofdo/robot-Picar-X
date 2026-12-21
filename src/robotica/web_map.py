"""Datos del mapa de residuos del panel (``/mapa``): plano, incidencias, fotos y exportación.

El panel solo ve lo que este módulo deja pasar:

- incidencias con campos en lista blanca (sin rutas ni hashes) y su posición;
- la foto de una incidencia solo si está dentro de la carpeta de fotos de la
  misión, es un JPEG regular y no supera el tamaño máximo (el cliente solo da el
  id, nunca una ruta);
- cerrar una incidencia como ``retirada`` o ``descartada`` con ``IncidentLog``,
  que solo añade un evento y no se puede deshacer;
- exportar a CSV (celdas que empiezan por ``= + - @`` neutralizadas) y a GeoJSON
  en coordenadas locales de la pista (cm, no latitud/longitud).

Nada de esto mueve el robot ni cambia la misión.
"""

from __future__ import annotations

import csv
import io
import json
import logging
import os
import re
import stat
from collections.abc import Callable
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

LOGGER = logging.getLogger(__name__)
MAX_PHOTO_BYTES = 3 * 1024 * 1024
MAX_FIELD_CHARS = 200
_ID_RE = re.compile(r"^INC-[0-9A-Za-z-]{1,60}$")
_PHOTO_SUFFIXES = (".jpg", ".jpeg")
FINAL_STATUSES = ("retirada", "descartada")
CSV_FIELDS = ("id", "hora", "estacion", "categoria", "confianza", "motivo", "estado",
              "x_cm", "y_cm", "fuente_posicion", "cerrada", "nota")


def _text(value: Any) -> str | None:
    return None if value is None else str(value)[:MAX_FIELD_CHARS]


def _number(value: Any) -> float | None:
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


def public_incident(item: dict) -> dict[str, Any]:
    position = item.get("position") if isinstance(item.get("position"), dict) else None
    return {
        "id": _text(item.get("incident_id")),
        "hora": _text(item.get("created_at")),
        "estacion": _text(item.get("station_id")),
        "categoria": _text(item.get("category")),
        "confianza": _number(item.get("confidence")),
        "motivo": _text(item.get("reason")),
        "estado": _text(item.get("status")),
        "cerrada": _text(item.get("updated_at")),
        "nota": _text(item.get("note")),
        "con_foto": bool(item.get("photo")),
        "posicion": None if position is None else {
            "x_cm": _number(position.get("x_cm")), "y_cm": _number(position.get("y_cm")),
            "fuente": _text(position.get("source")),
        },
    }


class WasteMapSource:
    def __init__(self, *, track: dict | None, incidents: Callable[[], list[dict]], photos_dir: Path,
                 log: Any, clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc)) -> None:
        self._track = track
        self._incidents = incidents
        self._photos_dir = Path(photos_dir)
        self._log = log
        self._clock = clock

    def track_payload(self) -> dict[str, Any]:
        return {"pista": self._track}

    def _items(self) -> list[dict]:
        return list(self._incidents())

    def incidents_payload(self) -> dict[str, Any]:
        try:
            return {"incidencias": [public_incident(item) for item in self._items()]}
        except Exception:  # noqa: BLE001 - registro ilegible: el mapa sigue sin incidencias
            LOGGER.warning("Mapa: fallo al leer las incidencias.")
            return {"incidencias": [], "error": "INCIDENCIAS_NO_DISPONIBLES"}

    def photo_bytes(self, incident_id: str | None) -> tuple[int, bytes]:
        """(estado HTTP, JPEG) de la foto de una incidencia; el cliente solo elige el id."""
        if not incident_id or not _ID_RE.match(incident_id):
            return 400, b""
        try:
            item = next((i for i in self._items() if i.get("incident_id") == incident_id), None)
            photo = item.get("photo") if item else None
            if not photo:
                return 404, b""
            path = Path(photo)
            if path.suffix.lower() not in _PHOTO_SUFFIXES:
                return 404, b""
            base = self._photos_dir.resolve()
            target = path.resolve() if path.is_absolute() else Path.cwd().joinpath(path).resolve()
            if not target.is_relative_to(base) or not target.is_file():
                # Registro hecho desde otra carpeta: se busca solo por nombre DENTRO de la de fotos.
                target = base.joinpath(path.name).resolve()
                if not target.is_relative_to(base):
                    return 404, b""
            fd = os.open(target, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_BINARY", 0))
            with os.fdopen(fd, "rb") as handle:
                info = os.fstat(handle.fileno())
                if not stat.S_ISREG(info.st_mode):
                    return 404, b""
                data = handle.read(MAX_PHOTO_BYTES + 1)
        except Exception:  # noqa: BLE001
            LOGGER.warning("Mapa: no se pudo leer la foto de una incidencia.")
            return 404, b""
        return (413, b"") if len(data) > MAX_PHOTO_BYTES else (200, data)

    def close_incident(self, body: Any) -> tuple[int, dict[str, Any]]:
        """Marca una incidencia como retirada o descartada (no mueve el robot)."""
        if not isinstance(body, dict):
            return 400, {"accepted": False, "reason": "JSON_INVALIDO"}
        incident_id, status, note = body.get("id"), body.get("estado"), body.get("nota")
        if not isinstance(incident_id, str) or not _ID_RE.match(incident_id):
            return 400, {"accepted": False, "reason": "ID_INVALIDO"}
        if status not in FINAL_STATUSES:
            return 400, {"accepted": False, "reason": "ESTADO_INVALIDO"}
        if note is not None and (not isinstance(note, str) or not note.strip()):
            note = None
        try:
            result = self._log.update_status(incident_id, status=status, now=self._clock(), note=note)
        except Exception:  # noqa: BLE001
            LOGGER.warning("Mapa: no se pudo cerrar la incidencia.")
            return 500, {"accepted": False, "reason": "REGISTRO_NO_DISPONIBLE"}
        if not getattr(result, "ok", False):
            return 409, {"accepted": False, "reason": str(getattr(result, "reason", "RECHAZADA"))[:120]}
        return 200, {"accepted": True, "reason": status.upper()}

    # --- exportación ----------------------------------------------------
    def _rows(self) -> list[dict[str, Any]]:
        rows = []
        for item in self.incidents_payload()["incidencias"]:
            position = item["posicion"] or {}
            rows.append({"id": item["id"], "hora": item["hora"], "estacion": item["estacion"],
                         "categoria": item["categoria"], "confianza": item["confianza"],
                         "motivo": item["motivo"], "estado": item["estado"],
                         "x_cm": position.get("x_cm"), "y_cm": position.get("y_cm"),
                         "fuente_posicion": position.get("fuente"), "cerrada": item["cerrada"],
                         "nota": item["nota"]})
        return rows

    def csv_bytes(self) -> bytes:
        out = io.StringIO()
        writer = csv.DictWriter(out, fieldnames=CSV_FIELDS, lineterminator="\n")
        writer.writeheader()
        for row in self._rows():
            writer.writerow({key: _csv_safe(value) for key, value in row.items()})
        return ("﻿" + out.getvalue()).encode("utf-8")  # BOM: Excel abre bien las tildes

    def geojson_bytes(self) -> bytes:
        features = []
        for row in self._rows():
            if row["x_cm"] is None or row["y_cm"] is None:
                continue
            properties = {key: value for key, value in row.items() if key not in ("x_cm", "y_cm")}
            features.append({"type": "Feature", "properties": properties,
                             "geometry": {"type": "Point", "coordinates": [row["x_cm"], row["y_cm"]]}})
        collection = {"type": "FeatureCollection",
                      "nota": "Coordenadas locales de la pista en cm (x hacia delante desde la salida, "
                              "y a la izquierda); no son latitud y longitud.",
                      "pista": self._track, "features": features}
        return json.dumps(collection, ensure_ascii=False, indent=1).encode("utf-8")


def _csv_safe(value: Any) -> Any:
    if isinstance(value, str) and value[:1] in ("=", "+", "-", "@", "\t", "\r"):
        return "'" + value
    return value
