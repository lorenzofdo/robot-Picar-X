"""Inventario del dataset: procedencia, licencia y huella de cada foto (para docs/ia.md).

    python tools/dataset_manifest.py --dataset dataset --salida datos/manifiesto

Recorre ``<dataset>/<clase>/`` y, para cada imagen, deduce su origen por el
nombre que le ponen las herramientas del proyecto:

- ``realwaste_*``           RealWaste (UCI), CC BY 4.0, requiere atribución.
- ``trashnet_*``            TrashNet, MIT.
- ``<clase>_<grupo>_paste<k>.jpg``  composición: objeto recortado (de RealWaste,
  TrashNet o foto propia, según el grupo ``rw-``/``own-trashnet``/``own-``) pegado
  sobre un suelo de Poly Haven (CC0); ``fondo-*`` es un suelo limpio sin objeto.
- ``<clase>_<grupo>_<AAAAMMDDTHHMMSS>_<n>.jpg``  foto propia del equipo (cámara del robot).
- Cualquier otro nombre: origen DESCONOCIDO. No debe usarse para entrenar hasta
  documentar su licencia (el programa termina con código 1 si hay alguno).

Escribe ``manifiesto.csv`` (una fila por foto, con SHA-256) y ``resumen.json``
(recuentos por clase y origen, y una huella única del dataset: si cambia una
sola foto, cambia la huella). No copia ni modifica fotos. Solo biblioteca estándar.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import re
import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from robotica.waste_classes import WASTE_CLASSES  # noqa: E402

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
OWN_PHOTO = re.compile(r"^(?P<grupo>[a-z0-9-]{1,32})_\d{8}T\d{6}_\d{3}$")
PASTE = re.compile(r"^(?P<grupo>[a-z0-9.\-]+)_paste\d+$")

SOURCES = {
    "realwaste": ("RealWaste (UCI, doi:10.24432/C5SS4G)", "CC BY 4.0"),
    "trashnet": ("TrashNet (github.com/garythung/trashnet)", "MIT"),
    "propia": ("Foto propia del equipo (cámara del robot)", "propia del equipo"),
    "composicion": ("Composición: objeto recortado + suelo Poly Haven", "según objeto; fondo CC0"),
    "fondo": ("Suelo Poly Haven deformado, sin objeto", "CC0 1.0"),
    "desconocido": ("DESCONOCIDO", "DESCONOCIDA: no usar sin documentar"),
}
OBJECT_LICENSES = {"realwaste": "CC BY 4.0", "trashnet": "MIT", "propia": "propia del equipo"}


@dataclass(frozen=True)
class Entry:
    class_name: str
    file_name: str
    source: str
    object_source: str | None
    group: str
    license: str
    size_bytes: int
    sha256: str


def classify_name(class_name: str, file_name: str) -> tuple[str, str | None, str]:
    """(origen, origen del objeto si es composición, grupo) a partir del nombre de archivo."""
    stem = Path(file_name).stem
    if stem.startswith("realwaste_"):
        return "realwaste", None, stem
    if stem.startswith("trashnet_"):
        return "trashnet", None, stem
    prefix = f"{class_name}_"
    rest = stem[len(prefix):] if stem.startswith(prefix) else None
    if rest is not None:
        paste = PASTE.match(rest)
        if paste:
            group = paste.group("grupo")
            if group.startswith("fondo-"):
                return "fondo", None, group
            if group.startswith("rw-"):
                return "composicion", "realwaste", group
            if group.startswith("own-trashnet"):
                return "composicion", "trashnet", group
            if group.startswith("own-"):
                return "composicion", "propia", group
            return "composicion", None, group
        own = OWN_PHOTO.match(rest)
        if own:
            return "propia", None, own.group("grupo")
    return "desconocido", None, stem


def _license(source: str, object_source: str | None) -> str:
    if source == "composicion":
        if object_source is None:
            return "objeto DESCONOCIDO; fondo CC0"
        return f"objeto {OBJECT_LICENSES[object_source]}; fondo CC0"
    return SOURCES[source][1]


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def build_manifest(dataset: Path) -> tuple[list[Entry], list[str]]:
    """Entradas ordenadas por clase y archivo, y avisos (carpetas que no son clases)."""
    if not dataset.is_dir():
        raise ValueError(f"no existe el dataset {dataset}")
    warnings = [f"carpeta {p.name} ignorada: no es una clase del proyecto"
                for p in sorted(dataset.iterdir()) if p.is_dir() and p.name not in WASTE_CLASSES]
    entries: list[Entry] = []
    for name in WASTE_CLASSES:
        folder = dataset / name
        if not folder.is_dir():
            continue
        for path in sorted(p for p in folder.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES):
            source, object_source, group = classify_name(name, path.name)
            entries.append(Entry(name, path.name, source, object_source, group, _license(source, object_source),
                                 path.stat().st_size, _sha256(path)))
    return entries, warnings


def fingerprint(entries: list[Entry]) -> str:
    """Huella única del dataset: SHA-256 de 'clase/archivo sha256' ordenado."""
    digest = hashlib.sha256()
    for e in sorted(entries, key=lambda e: (e.class_name, e.file_name)):
        digest.update(f"{e.class_name}/{e.file_name} {e.sha256}\n".encode("utf-8"))
    return digest.hexdigest()


def summarize(entries: list[Entry]) -> dict:
    counts: dict[str, dict[str, int]] = {}
    for e in entries:
        key = e.source if e.object_source is None else f"{e.source}:{e.object_source}"
        counts.setdefault(e.class_name, {}).setdefault(key, 0)
        counts[e.class_name][key] += 1
    duplicates = len(entries) - len({e.sha256 for e in entries})
    unknown = [f"{e.class_name}/{e.file_name}" for e in entries if "DESCONOC" in e.license]
    return {
        "fotos": len(entries),
        "huella_dataset_sha256": fingerprint(entries),
        "por_clase_y_origen": counts,
        "grupos_por_clase": {c: len({e.group for e in entries if e.class_name == c}) for c in counts},
        "fotos_repetidas_mismo_contenido": duplicates,
        "origen_desconocido": unknown,
        "requiere_atribucion_realwaste": any("realwaste" in (e.source, e.object_source) for e in entries),
        "licencias": {k: v[1] for k, v in SOURCES.items()},
    }


def markdown_table(summary: dict) -> str:
    """Tabla clase × origen para docs/ia.md."""
    sources = sorted({s for row in summary["por_clase_y_origen"].values() for s in row})
    lines = ["| Clase | " + " | ".join(sources) + " | Total | Grupos |",
             "| --- |" + " --- |" * (len(sources) + 2)]
    for name, row in summary["por_clase_y_origen"].items():
        lines.append(f"| {name} | " + " | ".join(str(row.get(s, 0)) for s in sources)
                     + f" | {sum(row.values())} | {summary['grupos_por_clase'][name]} |")
    lines.append(f"\nHuella del dataset (SHA-256): `{summary['huella_dataset_sha256']}`, "
                 f"{summary['fotos']} fotos.")
    return "\n".join(lines) + "\n"


def write_outputs(output_dir: Path, entries: list[Entry], summary: dict, warnings: list[str]) -> list[Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path, json_path, md_path = (output_dir / n for n in ("manifiesto.csv", "resumen.json", "resumen.md"))
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["clase", "archivo", "origen", "origen_objeto", "grupo", "licencia", "bytes", "sha256"])
        for e in entries:
            writer.writerow([e.class_name, e.file_name, e.source, e.object_source or "", e.group, e.license,
                             e.size_bytes, e.sha256])
    json_path.write_text(json.dumps({**summary, "avisos": warnings}, ensure_ascii=False, indent=2) + "\n",
                         encoding="utf-8")
    md_path.write_text(markdown_table(summary), encoding="utf-8")
    return [csv_path, json_path, md_path]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dataset", type=Path, default=Path("dataset"))
    parser.add_argument("--salida", type=Path, default=Path("datos/manifiesto"))
    args = parser.parse_args(argv)
    try:
        entries, warnings = build_manifest(args.dataset)
    except ValueError as error:
        print(f"Error: {error}", file=sys.stderr)
        return 2
    if not entries:
        print(f"Error: no hay imágenes en {args.dataset}/<clase>/", file=sys.stderr)
        return 2
    summary = summarize(entries)
    paths = write_outputs(args.salida, entries, summary, warnings)
    for warning in warnings:
        print(f"AVISO: {warning}")
    print(markdown_table(summary))
    print("Archivos: " + ", ".join(str(p) for p in paths))
    if summary["fotos_repetidas_mismo_contenido"]:
        print(f"AVISO: {summary['fotos_repetidas_mismo_contenido']} foto(s) con contenido repetido")
    if summary["origen_desconocido"]:
        print(f"ERROR: {len(summary['origen_desconocido'])} foto(s) de origen desconocido; "
              "documenta su licencia antes de entrenar:", file=sys.stderr)
        for item in summary["origen_desconocido"][:20]:
            print(f"  {item}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
