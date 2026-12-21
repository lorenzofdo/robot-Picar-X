"""Reproduce telemetría sintética en un directorio explícito, sin mover el robot."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path


def read_events(path: Path) -> list[dict]:
    events: list[dict] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            item = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(item, dict) and isinstance(item.get("recorded_at"), str):
            events.append(item)
    return events


def _check_output(output: Path, overwrite: bool) -> None:
    if output.name == "robot_estado.json":
        raise ValueError("no se escribe en robot_estado.json (estado vivo del robot)")
    if output.exists() and not overwrite:
        raise ValueError(f"{output} ya existe; usa --sobrescribir para reemplazarlo")


def replay(events: list[dict], output: Path, speed: float, sleep=time.sleep, *, overwrite: bool = False) -> int:
    if speed <= 0:
        raise ValueError("la velocidad debe ser positiva")
    _check_output(output, overwrite)
    output.parent.mkdir(parents=True, exist_ok=True)
    previous: float | None = None
    for event in events:
        stamp = event["recorded_at"]
        try:
            current = __import__("datetime").datetime.fromisoformat(stamp.replace("Z", "+00:00")).timestamp()
        except ValueError:
            continue
        if previous is not None:
            sleep(max(0.0, current - previous) / speed)
        output.write_text(json.dumps(event, ensure_ascii=False) + "\n", encoding="utf-8")
        previous = current
    return len(events)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--telemetria", type=Path, required=True)
    parser.add_argument("--salida", type=Path, required=True)
    parser.add_argument("--velocidad", type=float, default=1.0)
    parser.add_argument("--sobrescribir", action="store_true")
    args = parser.parse_args()
    try:
        count = replay(read_events(args.telemetria), args.salida, args.velocidad, overwrite=args.sobrescribir)
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps({"replayed": count, "state_file": str(args.salida)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
