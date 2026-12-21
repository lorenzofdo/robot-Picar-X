"""Datos del modelo local para la misión: umbral validado, versión y SHA-256 de un archivo.

Una sola fuente del umbral de confianza: ``--confianza-minima`` si se da; si no, ``umbral_validado`` de
``<modelo-dir>/metadata.json`` si existe y es válido; si no, ``DEFAULT_MIN_CONFIDENCE``. Solo lee archivos.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

DEFAULT_MIN_CONFIDENCE = 0.7
MIN_ALLOWED, MAX_ALLOWED = 0.5, 0.99  # mismo rango que --confianza-minima
METADATA_FILENAME = "metadata.json"
SOURCE_DEFAULT, SOURCE_METADATA, SOURCE_CLI = "defecto", METADATA_FILENAME, "--confianza-minima"
_CHUNK = 1 << 20


def read_metadata(model_dir: str | Path | None) -> dict[str, Any]:
    """Contenido de metadata.json o {} si falta, no es JSON o no es un objeto."""
    if model_dir is None:
        return {}
    try:
        data = json.loads((Path(model_dir) / METADATA_FILENAME).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def resolve_min_confidence(explicit: float | None, model_dir: str | Path | None) -> tuple[float, str]:
    """(umbral, origen): explícito, ``umbral_validado`` del modelo o 0,7."""
    if explicit is not None:
        return float(explicit), SOURCE_CLI
    value = read_metadata(model_dir).get("umbral_validado")
    if isinstance(value, (int, float)) and not isinstance(value, bool) and MIN_ALLOWED <= value <= MAX_ALLOWED:
        return float(value), SOURCE_METADATA
    return DEFAULT_MIN_CONFIDENCE, SOURCE_DEFAULT


def model_version(model_dir: str | Path | None) -> str | None:
    """``version`` de metadata.json o, si no hay, ``fecha_utc``; None si no hay ninguna."""
    meta = read_metadata(model_dir)
    for key in ("version", "fecha_utc"):
        if isinstance(meta.get(key), str) and meta[key]:
            return meta[key][:64]
    return None


def file_sha256(path: str | Path) -> str | None:
    """SHA-256 de un archivo (None si no se puede leer)."""
    digest = hashlib.sha256()
    try:
        with open(path, "rb") as handle:
            for chunk in iter(lambda: handle.read(_CHUNK), b""):
                digest.update(chunk)
    except OSError:
        return None
    return digest.hexdigest()
