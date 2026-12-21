"""Genera de forma manual etiquetas CSV para fotos ya existentes de suelo."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

VALID_LABELS = frozenset({"libre", "bloqueado", "dudoso"})
IMAGE_SUFFIXES = frozenset({".jpg", ".jpeg", ".png"})


def image_files(folder: Path) -> list[Path]:
    return sorted(path for path in folder.iterdir() if path.suffix.lower() in IMAGE_SUFFIXES)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Etiqueta fotos existentes; no abre ninguna cámara.")
    parser.add_argument("--capturas", type=Path, default=Path("capturas"))
    parser.add_argument("--salida", type=Path, default=Path("capturas/etiquetas_suelo.csv"))
    args = parser.parse_args(argv)
    if not args.capturas.is_dir():
        print("ETIQUETADO_OMITIDO: no existe la carpeta de capturas")
        return 2
    args.salida.parent.mkdir(parents=True, exist_ok=True)
    with args.salida.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=("archivo", "etiqueta"))
        writer.writeheader()
        for image in image_files(args.capturas):
            while True:
                label = input(f"{image.name} [libre/bloqueado/dudoso/saltar]: ").strip().lower()
                if label == "saltar":
                    break
                if label in VALID_LABELS:
                    writer.writerow({"archivo": image.name, "etiqueta": label})
                    break
                print("Etiqueta no válida.")
    print(f"Etiquetas guardadas en {args.salida}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
