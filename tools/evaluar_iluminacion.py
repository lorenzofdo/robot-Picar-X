"""Evalúa cambios sintéticos de luz sin acceder a cámara ni motores."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from robotica.camera_grabber import Frame
from robotica.vision_obstacle import VisionFreeSpace


def _variant(frame: Frame, shift: int) -> Frame:
    data = bytes(max(0, min(255, value + shift)) for value in frame.rgb)
    return Frame(frame.width, frame.height, data, frame.captured_at)


def evaluate(reference: Frame, samples: list[Frame]) -> dict:
    vision = VisionFreeSpace()
    vision.calibrate(reference)
    variants = {"brillo_menos": _variant(reference, -50), "brillo_mas": _variant(reference, 50)}
    outcome = {name: [vision.assess(sample).blocked for sample in samples] for name in variants}
    return {"samples": len(samples), "variants": outcome, "note": "Usar fotos reales de suelo y obstáculos para validar umbrales."}


def _load_ppm(path: Path) -> Frame | None:
    """Lee un P6 binario (255) sin dependencias; None si el archivo no es válido."""
    try:
        raw = path.read_bytes()
        parts = raw.split(None, 4)
        if len(parts) < 5 or parts[0] != b"P6" or parts[3] != b"255":
            return None
        width, height, body = int(parts[1]), int(parts[2]), parts[4]
        if len(body) != width * height * 3:
            return None
        return Frame(width, height, body, 0.0)
    except (OSError, ValueError):
        return None


def load_frames(folder: Path) -> list[Frame]:
    if not folder.is_dir():
        return []
    frames = (_load_ppm(path) for path in sorted(folder.glob("*.ppm")))
    return [frame for frame in frames if frame is not None]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--salida", type=Path, required=True)
    parser.add_argument("--imagenes", type=Path, required=True, help="carpeta con fotos .ppm (P6) de suelo")
    args = parser.parse_args(argv)
    frames = load_frames(args.imagenes)
    if not frames:
        print(f"no hay imágenes .ppm válidas en {args.imagenes}", file=sys.stderr)
        return 2
    result = evaluate(frames[0], frames)
    args.salida.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
