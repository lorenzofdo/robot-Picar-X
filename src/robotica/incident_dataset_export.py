"""Exporta fotos de incidencias cerradas para reentrenamiento, de forma segura."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
from pathlib import Path
from typing import Any, Mapping

from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES

REMOVED = "retirada"
DISMISSED = "descartada"


def _events(path: Path) -> list[Mapping[str, Any]]:
    result: list[Mapping[str, Any]] = []
    try:
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                event = json.loads(line)
            except ValueError:
                continue
            if isinstance(event, Mapping):
                result.append(event)
    except OSError:
        pass
    return result


def _closed(events: list[Mapping[str, Any]]) -> list[dict[str, Any]]:
    incidents: dict[str, dict[str, Any]] = {}
    for event in events:
        identifier = event.get("incident_id")
        if not isinstance(identifier, str):
            continue
        if event.get("event") == "creada":
            incidents[identifier] = dict(event)
        elif event.get("event") == "estado" and identifier in incidents:
            incidents[identifier]["status"] = event.get("status")
            incidents[identifier]["local_api_disagree"] = bool(event.get("local_api_disagree", False))
    return list(incidents.values())


def _sha256(path: Path) -> str | None:
    try:
        return hashlib.sha256(path.read_bytes()).hexdigest()
    except OSError:
        return None


def _label(item: Mapping[str, Any]) -> str | None:
    status = item.get("status")
    if status == DISMISSED:
        return CLEAN_CLASS
    category = item.get("category")
    return category if status == REMOVED and category in WASTE_CLASSES else None


def export_feedback(log_path: Path | str, output_dir: Path | str, *, only_doubtful: bool = False,
                    photo_root: Path | str = Path("capturas")) -> dict[str, int]:
    """Copia fotos cerradas, sin sobrescribir ni salir de la carpeta destino."""
    target = Path(output_dir).resolve()
    allowed_root = Path(photo_root).resolve()
    target.mkdir(parents=True, exist_ok=True)
    known = {row["sha256"] for row in _manifest_rows(target / "manifest.csv") if row.get("sha256")}
    result = {"copiadas": 0, "duplicadas": 0, "omitidas": 0}
    rows: list[dict[str, str]] = []
    for item in _closed(_events(Path(log_path))):
        if only_doubtful and not item.get("local_api_disagree"):
            result["omitidas"] += 1; continue
        label, raw_photo = _label(item), item.get("photo")
        photo = Path(raw_photo).resolve() if isinstance(raw_photo, str) else None
        if photo is not None and allowed_root not in photo.parents:
            result["omitidas"] += 1; continue
        digest = _sha256(photo) if photo else None
        if label is None or digest is None:
            result["omitidas"] += 1; continue
        if digest in known:
            result["duplicadas"] += 1; continue
        folder = (target / label).resolve()
        if target not in folder.parents:
            result["omitidas"] += 1; continue
        folder.mkdir(exist_ok=True)
        destination = folder / photo.name
        if destination.exists():
            destination = folder / f"{digest[:12]}_{photo.name}"
        shutil.copy2(photo, destination)
        known.add(digest); result["copiadas"] += 1
        rows.append({"sha256": digest, "origen": str(photo), "destino": str(destination.relative_to(target)), "categoria": label})
    _append_manifest(target / "manifest.csv", rows)
    return result


def _manifest_rows(path: Path) -> list[dict[str, str]]:
    try:
        with path.open(encoding="utf-8", newline="") as handle:
            return list(csv.DictReader(handle))
    except OSError:
        return []


def _append_manifest(path: Path, rows: list[dict[str, str]]) -> None:
    if not rows:
        return
    exists = path.exists()
    with path.open("a", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=("sha256", "origen", "destino", "categoria"))
        if not exists: writer.writeheader()
        writer.writerows(rows)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Exporta incidencias cerradas a dataset_feedback.")
    parser.add_argument("--incidencias", type=Path, default=Path("datos/incidencias.jsonl"))
    parser.add_argument("--salida", type=Path, default=Path("dataset_feedback"))
    parser.add_argument("--solo-dudosas", action="store_true")
    args = parser.parse_args(argv)
    print(json.dumps(export_feedback(args.incidencias, args.salida, only_doubtful=args.solo_dudosas), ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
