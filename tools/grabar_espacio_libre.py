"""Captura una foto etiquetada de espacio libre; no mueve el robot."""
from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path


def capture(label: str, directory: Path, *, runner=subprocess.run) -> Path:
    if label not in {"libre", "bloqueado"}:
        raise ValueError("etiqueta debe ser libre o bloqueado")
    directory.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    image = directory / f"{stamp}_{label}.jpg"
    runner(["rpicam-still", "--nopreview", "--timeout", "1000", "--output", str(image)], check=True)
    image.with_suffix(".json").write_text(json.dumps({"image": image.name, "label": label}), encoding="utf-8")
    return image


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--etiqueta", choices=("libre", "bloqueado"), required=True)
    parser.add_argument("--salida", type=Path, default=Path("datos/espacio_libre"))
    args = parser.parse_args(); print(capture(args.etiqueta, args.salida)); return 0


if __name__ == "__main__":
    raise SystemExit(main())
