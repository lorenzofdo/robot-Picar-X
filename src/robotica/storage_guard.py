"""Planificador conservador de limpieza de datos locales."""
from __future__ import annotations

import json
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from pathlib import Path

from robotica.protected_files import is_protected


@dataclass(frozen=True)
class CleanupPlan:
    files: tuple[Path, ...]
    bytes_reclaimed: int


def _inside(path: Path, root: Path) -> bool:
    try:
        path.resolve().relative_to(root.resolve())
    except ValueError:
        return False
    return True


def protected_photos(incidents: Path, root: Path | None = None) -> set[str]:
    """Fotos de incidencias pendientes: nunca entran en la limpieza.

    Las rutas relativas se resuelven respecto a ``root`` (raíz de datos), no al cwd.
    """
    base = (root if root is not None else incidents.parent.parent).resolve()
    protected: set[str] = set()
    if not incidents.exists():
        return protected
    for line in incidents.read_text(encoding="utf-8").splitlines():
        try:
            event = json.loads(line)
            photo = event.get("photo")
            if isinstance(photo, str) and event.get("status", "pendiente") == "pendiente":
                protected.add(str((base / photo).resolve()))
        except json.JSONDecodeError:
            continue
    return protected


def plan_cleanup(root: Path, *, keep_days: int, now: datetime) -> CleanupPlan:
    """Selecciona solo ficheros antiguos dentro de capturas/ y datos/."""
    if keep_days < 0 or now.tzinfo is None:
        raise ValueError("retención o fecha no válida")
    root = root.resolve()
    allowed = (root / "capturas", root / "datos")
    protected = protected_photos(root / "datos" / "incidencias.jsonl", root)
    cutoff = now - timedelta(days=keep_days)
    files: list[Path] = []
    for folder in allowed:
        if not folder.is_dir():
            continue
        for item in folder.rglob("*"):
            if not item.is_file() or is_protected(item) or not _inside(item, folder):
                continue
            modified = datetime.fromtimestamp(item.stat().st_mtime, timezone.utc)
            if modified < cutoff and str(item.resolve()) not in protected:
                files.append(item)
    files.sort()
    return CleanupPlan(tuple(files), sum(path.stat().st_size for path in files))


def apply_cleanup(plan: CleanupPlan, root: Path) -> int:
    """Borra exactamente el plan ya revisado y solo bajo las dos raíces permitidas."""
    root = root.resolve()
    allowed = (root / "capturas", root / "datos")
    removed = 0
    for path in plan.files:
        if not any(_inside(path, folder) for folder in allowed):
            raise ValueError("el plan contiene una ruta no permitida")
        if is_protected(path):
            raise ValueError("el plan contiene un fichero protegido")
        if path.exists():
            path.unlink()
            removed += 1
    return removed
