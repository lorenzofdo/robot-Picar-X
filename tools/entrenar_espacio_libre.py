"""Entrena centroides de histogramas con fotos etiquetadas; requiere Pillow y numpy."""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def _deps():
    try:
        import numpy as np
        from PIL import Image
    except ImportError as error:
        raise RuntimeError("faltan numpy y Pillow: instala el extra opcional de IA") from error
    return np, Image


def _histogram(image, bins: int, np):
    rgb = np.asarray(image.convert("RGB"), dtype=np.uint8)
    luma = (299 * rgb[..., 0] + 587 * rgb[..., 1] + 114 * rgb[..., 2]) // 1000
    return np.histogram(luma, bins=bins, range=(0, 256), density=True)[0]


def train(directory: Path, output: Path, *, bins: int = 16) -> dict:
    np, Image = _deps(); groups = {"libre": [], "bloqueado": []}
    for label_path in directory.glob("*.json"):
        item = json.loads(label_path.read_text(encoding="utf-8")); label = item.get("label")
        if label in groups: groups[label].append(_histogram(Image.open(directory / item["image"]), bins, np))
    if not groups["libre"] or not groups["bloqueado"]:
        raise ValueError("hacen falta fotos libres y bloqueadas")
    free, blocked = np.mean(groups["libre"], axis=0), np.mean(groups["bloqueado"], axis=0)
    output.parent.mkdir(parents=True, exist_ok=True); np.savez(output, free_mean=free, blocked_mean=blocked, bins=bins)
    return {"libre": len(groups["libre"]), "bloqueado": len(groups["bloqueado"]), "bins": bins}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__); parser.add_argument("dataset", type=Path)
    parser.add_argument("--modelo", type=Path, required=True); parser.add_argument("--bins", type=int, default=16)
    args = parser.parse_args()
    try: print(json.dumps(train(args.dataset, args.modelo, bins=args.bins)))
    except (RuntimeError, ValueError) as error: parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
