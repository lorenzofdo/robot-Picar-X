"""Prepara RealWaste (UCI) como carpetas ``dataset/<clase_proyecto>/`` para el entrenamiento.

    python tools/prepare_realwaste.py --origen RealWaste --destino dataset

Copia (no mueve) cada foto como ``realwaste_<claseorig>_<archivo>``; con
--enlazar usa enlaces duros si el sistema lo permite. Excluye Vegetation (podría
confundirse con plantas vivas). Es idempotente: no duplica ni sobrescribe.
Escribe ATTRIBUTION.txt (CC BY 4.0). Solo biblioteca estándar.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import sys
from pathlib import Path
from typing import Callable

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from robotica.waste_classes import REALWASTE_EXCLUDED, REALWASTE_TO_PROJECT  # noqa: E402

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
ATTRIBUTION_FILENAME = "ATTRIBUTION.txt"
ATTRIBUTION_TEXT = (
    "Las fotos con prefijo realwaste_ proceden del conjunto RealWaste:\n"
    "Single, S., Iranmanesh, S., Raad, R. (2023). RealWaste. UCI Machine Learning Repository. "
    "https://doi.org/10.24432/C5SS4G\n"
    "Licencia: CC BY 4.0 (https://creativecommons.org/licenses/by/4.0/). "
    "Se han copiado y renombrado sin modificar la imagen; la clase se reasigna "
    "al esquema del proyecto (Cardboard y Paper -> carton_papel, etc.). Vegetation no se usa.\n"
)


def normalize_folder(name: str) -> str:
    """Minúsculas y espacios/guiones/guiones bajos unificados a un espacio."""
    return re.sub(r"[\s_\-]+", " ", name.strip().lower())


def safe_token(text: str) -> str:
    """Parte de nombre de archivo sin separadores ni caracteres raros."""
    return re.sub(r"[^a-z0-9.\-]+", "-", text.lower()).strip("-") or "x"


def target_name(original_folder: str, file_name: str) -> str:
    stem = safe_token(normalize_folder(original_folder).replace(" ", "-"))
    return f"realwaste_{stem}_{Path(file_name).name}"


def _place(source: Path, destination: Path, link: bool) -> str:
    """Copia o enlaza; devuelve 'nuevo' u 'existente'. No sobrescribe."""
    if destination.exists():
        return "existente"
    if link:
        try:
            os.link(source, destination)
            return "nuevo"
        except OSError:
            pass  # otro volumen o sin soporte: copia normal
    shutil.copy2(source, destination)
    return "nuevo"


def _images(folder: Path) -> list[Path]:
    return sorted(p for p in folder.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)


def prepare(origin: Path, destination: Path, *, max_per_class: int | None = None, link: bool = False,
            report: Callable[[str], None] = print) -> dict:
    """Prepara el dataset; devuelve un resumen {'nuevas', 'existentes', 'por_clase', ...}."""
    if not origin.is_dir():
        raise ValueError(f"no existe el directorio de RealWaste: {origin}")
    if max_per_class is not None and max_per_class < 1:
        raise ValueError("--max-por-clase debe ser >= 1")
    summary = {"nuevas": 0, "existentes": 0, "por_clase": {}, "excluidas": [], "desconocidas": []}
    taken: dict[str, int] = {}
    for folder in sorted(p for p in origin.iterdir() if p.is_dir()):
        key = normalize_folder(folder.name)
        if key in REALWASTE_EXCLUDED:
            report(f"Se excluye {folder.name}: {REALWASTE_EXCLUDED[key]}.")
            summary["excluidas"].append(folder.name)
            continue
        project_class = REALWASTE_TO_PROJECT.get(key)
        if project_class is None:
            report(f"AVISO: carpeta desconocida, se ignora: {folder.name}")
            summary["desconocidas"].append(folder.name)
            continue
        out_dir = destination / project_class
        out_dir.mkdir(parents=True, exist_ok=True)
        limit = max_per_class
        for image in _images(folder):
            if limit is not None and taken.get(folder.name, 0) >= limit:
                break
            state = _place(image, out_dir / target_name(folder.name, image.name), link)
            taken[folder.name] = taken.get(folder.name, 0) + 1
            summary["nuevas" if state == "nuevo" else "existentes"] += 1
            summary["por_clase"][project_class] = summary["por_clase"].get(project_class, 0) + 1
    destination.mkdir(parents=True, exist_ok=True)
    (destination / ATTRIBUTION_FILENAME).write_text(ATTRIBUTION_TEXT, encoding="utf-8")
    return summary


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--origen", type=Path, required=True, help="directorio descomprimido de RealWaste")
    parser.add_argument("--destino", type=Path, default=Path("dataset"))
    parser.add_argument("--max-por-clase", type=int, default=None,
                        help="máximo de fotos por carpeta original de RealWaste (pruebas rápidas)")
    parser.add_argument("--enlazar", action="store_true", help="enlace duro en vez de copia, si el SO lo permite")
    args = parser.parse_args(argv)
    try:
        summary = prepare(args.origen, args.destino, max_per_class=args.max_por_clase, link=args.enlazar)
    except ValueError as error:
        print(f"ERROR: {error}")
        return 2
    print(f"Nuevas: {summary['nuevas']}; ya existentes: {summary['existentes']}; por clase: {summary['por_clase']}")
    print(f"Atribución escrita en {args.destino / ATTRIBUTION_FILENAME}")
    print("AVISO: RealWaste no da ID de objeto: cada foto es su propio grupo al dividir train/val/test.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
