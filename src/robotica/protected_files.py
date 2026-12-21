"""Nombres de ficheros de datos vivos que ninguna limpieza puede tocar."""
from __future__ import annotations

from pathlib import Path

PROTECTED_NAMES = frozenset({
    "incidencias.jsonl",
    "incidencias_app.jsonl",
    "app_usuarios.json",
    "robot_estado.json",
    "robot_mapa.json",
})
PROTECTED_PREFIXES = ("app_usuarios",)


def is_protected(path: Path) -> bool:
    """True si el nombre del fichero es dato vivo, en cualquier subcarpeta."""
    name = Path(path).name
    return name in PROTECTED_NAMES or name.startswith(PROTECTED_PREFIXES)
