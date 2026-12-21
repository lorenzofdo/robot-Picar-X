"""Propone un comando de búsqueda si la ronda pasa el preflight lógico."""
from __future__ import annotations

import argparse
import json
from datetime import datetime
from pathlib import Path

from robotica.round_scheduler import RoundSchedule, should_start


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--preflight-ok", action="store_true")
    parser.add_argument("--bateria-ok", action="store_true")
    parser.add_argument("--operador-presente", action="store_true")
    args = parser.parse_args()
    data = json.loads(args.config.read_text(encoding="utf-8"))
    schedule = RoundSchedule(data["hora"], data["minuto"], tuple(data["dias_semana"]))
    decision = should_start(schedule, datetime.now(), preflight_ok=args.preflight_ok,
                            battery_ok=args.bateria_ok, operator_present=args.operador_presente)
    print(json.dumps({"should_start": decision.should_start, "reason": decision.reason,
                      "command": "sh scripts/busqueda.sh" if decision.should_start else None, "nota": "solo propuesta: notificar a un humano; no se ejecuta"}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
