"""Archiva sesiones cerradas; simula por defecto y protege ficheros activos."""
from __future__ import annotations

import argparse
import tarfile
from dataclasses import dataclass
from pathlib import Path


from robotica.protected_files import PROTECTED_NAMES as ACTIVE, is_protected


@dataclass(frozen=True)
class ArchivePlan:
    files: tuple[Path, ...]
    archive: Path


def plan(root: Path, archive: Path) -> ArchivePlan:
    root = root.resolve(); selected = []
    for path in root.rglob("*"):
        if path.is_file() and not is_protected(path) and path.resolve() != archive.resolve():
            selected.append(path)
    return ArchivePlan(tuple(sorted(selected)), archive)


def apply(plan_data: ArchivePlan, root: Path) -> int:
    root = root.resolve(); plan_data.archive.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(plan_data.archive, "w:gz") as archive:
        for path in plan_data.files:
            if root not in path.resolve().parents:
                raise ValueError("ruta fuera de datos")
            archive.add(path, arcname=path.resolve().relative_to(root))
    return len(plan_data.files)


def main() -> int:
    parser = argparse.ArgumentParser(); parser.add_argument("--datos", type=Path, default=Path("datos")); parser.add_argument("--archivo", type=Path, required=True); parser.add_argument("--confirmo", action="store_true")
    args = parser.parse_args(); planned = plan(args.datos, args.archivo)
    for item in planned.files: print(item)
    print(f"SIMULACIÓN: {len(planned.files)} ficheros -> {planned.archive}")
    if args.confirmo: print(f"ARCHIVADOS: {apply(planned, args.datos)}")
    return 0


if __name__ == "__main__": raise SystemExit(main())
