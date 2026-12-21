"""Prepara TrashNet (MIT) como carpetas ``<destino>/<clase_proyecto>/`` para el recorte y pegado.

    python tools/prepare_trashnet.py --zip dataset-resized.zip --destino dataset_trashnet

TrashNet: https://github.com/garythung/trashnet (Gary Thung y Mindy Yang, 2017),
licencia MIT. Se usa ``data/dataset-resized.zip`` (512x384, fondo de cartulina
blanca). Las fotos NO se usan con su fondo original: solo como recortes pegados
sobre suelos (tools/paste_augment.py), porque el fondo blanco sería un atajo.
Es idempotente y solo usa la biblioteca estándar.
"""

from __future__ import annotations

import argparse
import collections
from pathlib import Path, PurePosixPath
import sys
import zipfile

TRASHNET_TO_PROJECT = {
    "paper": "carton_papel", "cardboard": "carton_papel", "glass": "vidrio",
    "plastic": "plastico", "metal": "metal", "trash": "otros_residuos",
}
ATTRIBUTION_TEXT = (
    "Las fotos con prefijo trashnet_ proceden de TrashNet (Gary Thung y Mindy Yang, 2017), "
    "https://github.com/garythung/trashnet, licencia MIT (Copyright (c) 2017 Gary Thung). "
    "Version dataset-resized (512x384), fondo de cartulina blanca. Mapeo: paper/cardboard->carton_papel, "
    "glass->vidrio, plastic->plastico, metal->metal, trash->otros_residuos.\n"
)


def project_target(member: str, destination: Path) -> Path | None:
    """Ruta de destino de un miembro del zip, o None si no es una foto de una clase conocida."""
    path = PurePosixPath(member)
    if path.suffix.lower() != ".jpg" or "__MACOSX" in path.parts or len(path.parts) < 2:
        return None
    original = path.parts[-2].lower()
    project = TRASHNET_TO_PROJECT.get(original)
    if project is None:
        return None
    return destination / project / f"trashnet_{original}_{path.name}"


def prepare(zip_path: Path, destination: Path) -> dict[str, int]:
    counts: collections.Counter[str] = collections.Counter()
    with zipfile.ZipFile(zip_path) as archive:
        for member in archive.namelist():
            target = project_target(member, destination)
            if target is None:
                continue
            target.parent.mkdir(parents=True, exist_ok=True)
            if not target.exists():
                target.write_bytes(archive.read(member))
            counts[target.parent.name] += 1
    (destination / "ATTRIBUTION.txt").write_text(ATTRIBUTION_TEXT, encoding="utf-8")
    return dict(counts)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Prepara TrashNet en las clases del proyecto.")
    parser.add_argument("--zip", type=Path, required=True, help="dataset-resized.zip de TrashNet")
    parser.add_argument("--destino", type=Path, required=True)
    args = parser.parse_args(argv)
    if not args.zip.is_file():
        print(f"ERROR: no existe {args.zip}", file=sys.stderr)
        return 2
    print("Fotos por clase:", prepare(args.zip, args.destino))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
