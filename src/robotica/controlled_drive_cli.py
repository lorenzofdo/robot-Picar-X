"""CLI de demostración: avance limitado y orden de parada desde otra terminal."""

from __future__ import annotations

import argparse
from datetime import timedelta
import json
from pathlib import Path
import re
import tempfile
import time
from typing import Sequence

from robotica.controlled_drive import ControlledDriveLimits, execute_controlled_drive
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend


def _session(value: str) -> str:
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,32}", value):
        raise argparse.ArgumentTypeError("session debe usar solo letras, números, _ o -")
    return value


def _marker(session: str) -> Path:
    return Path(tempfile.gettempdir()) / f"uax-controlled-drive-{session}.stop"


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="controlled_drive.sh")
    subcommands = parser.add_subparsers(dest="action", required=True)
    run = subcommands.add_parser("run", help="avance máximo de cinco segundos, interrumpible con stop")
    run.add_argument("--session", required=True, type=_session)
    run.add_argument("--velocidad-fraccion", type=float, choices=(0.10, 0.15), default=0.15)
    run.add_argument("--cableado-verificado", action="store_true")
    run.add_argument("--zona-despejada-confirmada", action="store_true")
    run.add_argument("--interruptor-hat-accesible", action="store_true")
    run.add_argument("--avance-fisico-supervisado", action="store_true")
    run.add_argument("--entiendo-limites-d6", action="store_true")
    stop = subcommands.add_parser("stop", help="solicita detener la sesión activa")
    stop.add_argument("--session", required=True, type=_session)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    marker = _marker(args.session)
    if args.action == "stop":
        marker.touch()
        print(json.dumps({"tool": "controlled_drive", "session": args.session, "outcome": "STOP_REQUESTED"}))
        return 0
    confirmations = (
        args.cableado_verificado, args.zona_despejada_confirmada, args.interruptor_hat_accesible,
        args.avance_fisico_supervisado, args.entiendo_limites_d6,
    )
    if not all(confirmations):
        print(json.dumps({"outcome": "ERROR", "reason": "SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED"}))
        return 2
    from robotica.hat_lock import EXIT_HAT_BUSY, acquire_for_motion_cli

    hat_lock = acquire_for_motion_cli("avance_control")
    if hat_lock is None:
        return EXIT_HAT_BUSY
    marker.unlink(missing_ok=True)
    try:
        result = execute_controlled_drive(
            backend=RobotHatV4MotionBackend(),
            limits=ControlledDriveLimits(args.velocidad_fraccion, timedelta(seconds=5), 0.1),
            monotonic=time.monotonic, wait=time.sleep, stop_requested=marker.exists,
        )
    finally:
        marker.unlink(missing_ok=True)
        hat_lock.release()
    print(json.dumps({
        "tool": "controlled_drive", "session": args.session, "speed_fraction": args.velocidad_fraccion,
        "watchdog_max_s": 5, "outcome": result.outcome.value, "reason": result.reason,
        "notice": "No es movimiento indefinido: stop desde otra terminal o watchdog de cinco segundos; no acredita corte físico.",
    }, ensure_ascii=False))
    return 0 if result.outcome.value == "OPERATOR_STOP" else 1


if __name__ == "__main__":
    raise SystemExit(main())

