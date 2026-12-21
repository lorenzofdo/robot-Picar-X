"""Guía offline para ajustar cámara a partir de marcas de cinta."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from robotica.floor_projection import Mark, fit_from_marks


def _marks(path: Path) -> list[Mark]:
    with path.open(encoding="utf-8", newline="") as handle:
        return [Mark(float(row["u"]), float(row["v"]), float(row["x_cm"]), float(row["y_cm"])) for row in csv.DictReader(handle)]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Ajusta cámara desde CSV u,v,x_cm,y_cm; no abre la cámara.")
    parser.add_argument("--marcas", required=True, type=Path)
    parser.add_argument("--salida", default=Path("calibracion_camara.json"), type=Path)
    parser.add_argument("--altura-inicial-cm", type=float, required=True)
    parser.add_argument("--tilt-deg", type=float, required=True)
    parser.add_argument("--hfov-deg", type=float, default=70)
    parser.add_argument("--vfov-deg", type=float, default=55)
    args = parser.parse_args(argv)
    result = fit_from_marks(_marks(args.marcas), width=320, height=240, hfov_deg=args.hfov_deg, vfov_deg=args.vfov_deg,
                            initial_height_cm=args.altura_inicial_cm, initial_tilt_offset_deg=0, tilt_deg=args.tilt_deg)
    data = {**result.calibration.__dict__, "error_medio_cm": result.mean_error_cm}
    args.salida.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(data, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
