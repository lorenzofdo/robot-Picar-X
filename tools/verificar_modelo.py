"""Verifica una carpeta de modelo antes de instalarla (solo biblioteca estándar, corre en la Pi).

Comprueba que existen ``model.tflite``, ``labels.txt`` y ``metadata.json``; que el SHA-256 de
``model.tflite`` coincide con la huella declarada para model.tflite o model_int8.tflite; y que
``labels.txt`` tiene >= 2 clases del proyecto, sin repetidas ni desconocidas, e incluye
``sin_residuo`` (sin ella el modelo no podría dar nunca OK). Imprime el SHA-256 en la
última línea de la salida estándar. Código 0 = válido, 1 = inválido (motivo en stderr).
Avisa (stderr, sin fallar) si falta ``umbral_validado``.
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES  # noqa: E402

MODEL = "model.tflite"
LABELS = "labels.txt"
METADATA = "metadata.json"


class ModelFolderError(ValueError):
    pass


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def check_labels(path: Path) -> list[str]:
    labels = [line.strip() for line in Path(path).read_text(encoding="utf-8").splitlines() if line.strip()]
    unknown = [name for name in labels if name not in WASTE_CLASSES]
    if len(labels) < 2:
        raise ModelFolderError(f"labels.txt necesita al menos 2 clases (tiene {len(labels)})")
    if unknown:
        raise ModelFolderError("labels.txt tiene clases desconocidas: " + ", ".join(unknown))
    if len(set(labels)) != len(labels):
        raise ModelFolderError("labels.txt tiene clases repetidas")
    if CLEAN_CLASS not in labels:
        raise ModelFolderError(f"labels.txt no incluye {CLEAN_CLASS}: el modelo nunca podría dar OK")
    return labels


def verify_model_dir(folder: Path) -> tuple[str, dict]:
    """Devuelve (sha256 del modelo, metadata) o lanza ModelFolderError."""
    folder = Path(folder)
    for name in (MODEL, LABELS, METADATA):
        if not (folder / name).is_file():
            raise ModelFolderError(f"falta {name} en {folder}")
    try:
        metadata = json.loads((folder / METADATA).read_text(encoding="utf-8"))
        expected = metadata["archivos"][MODEL]["sha256"]
    except (ValueError, KeyError, TypeError) as error:
        raise ModelFolderError(f"metadata.json no declara archivos.{MODEL}.sha256 ({error!r})") from error
    actual = sha256_file(folder / MODEL)
    if actual != expected:
        int8 = metadata["archivos"].get("model_int8.tflite")
        if not isinstance(int8, dict) or actual != int8.get("sha256"):
            raise ModelFolderError(f"el SHA-256 de {MODEL} ({actual}) NO coincide con metadata.json ({expected})")
        print("Variante verificada: model_int8.tflite instalada como model.tflite", file=sys.stderr)
    labels = check_labels(folder / LABELS)
    declared = metadata.get("clases")
    if declared is not None and declared != labels:
        raise ModelFolderError("las clases de labels.txt no coinciden con metadata.json (clases)")
    return actual, metadata


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        print("uso: verificar_modelo.py CARPETA", file=sys.stderr)
        return 2
    try:
        sha, metadata = verify_model_dir(Path(args[0]))
    except (ModelFolderError, OSError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    if "umbral_validado" not in metadata:
        print("AVISO: metadata.json sin umbral_validado: este modelo NO se ha validado "
              "(tools/elegir_umbral.py).", file=sys.stderr)
    print(sha)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
