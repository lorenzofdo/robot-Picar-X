"""Reproduce decisiones grabadas contra un Explorer; no usa hardware.

Uso: python tools/reproducir_grabacion.py --sesion <carpeta con ciclos.jsonl.gz>
Reconstruye ExploreInputs de cada ciclo y compara el ExploreCommand obtenido
con el grabado. Usa un Explorer con la configuración por defecto y rng
sembrado (--semilla), igual que la sesión grabada.
"""
from __future__ import annotations

import argparse
import json
import random
import sys
from dataclasses import asdict, is_dataclass
from pathlib import Path

from robotica.explore import Explorer, ExploreInputs
from robotica.grabador_sesion import read_records, to_plain
from robotica.obstacle_fusion import ObstacleView
from robotica.vision_obstacle import VisionAssessment

_TUPLE_FIELDS = ("position_cm", "arc_free_cm")


def _pair(value: object) -> tuple | None:
    return tuple(value) if isinstance(value, (list, tuple)) else value


def rebuild_inputs(data: dict) -> ExploreInputs:
    """Inversa de to_plain: restaura dataclasses anidados y tuplas aplanadas."""
    fields = dict(data)
    view = dict(fields["view"])
    vision = view.get("vision")
    if isinstance(vision, dict):
        view["vision"] = VisionAssessment(**vision)
    fields["view"] = ObstacleView(**view)
    for name in _TUPLE_FIELDS:
        if name in fields:
            fields[name] = _pair(fields[name])
    return ExploreInputs(**fields)


def _plain_command(command: object) -> object:
    return to_plain(asdict(command) if is_dataclass(command) else command)


def replay(records: list[dict], explorer: object) -> dict:
    differences = []
    for index, record in enumerate(records):
        inputs, expected = record.get("inputs"), record.get("command")
        if not isinstance(inputs, dict) or not isinstance(expected, dict):
            continue
        actual = _plain_command(explorer.step(rebuild_inputs(inputs)))
        if actual != expected:
            differences.append({"cycle": index, "expected": expected, "actual": actual})
    return {"cycles": len(records), "differences": len(differences), "details": differences[:50]}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sesion", type=Path, required=True)
    parser.add_argument("--semilla", type=int, default=None, help="semilla del rng del Explorer")
    args = parser.parse_args(argv)
    records = read_records(args.sesion)
    if not records:
        print(f"sin ciclos grabados en {args.sesion}", file=sys.stderr)
        return 2
    report = replay(records, Explorer(rng=random.Random(args.semilla)))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["differences"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
