"""Lanzador explícito del ensayo supervisado de 20 cm por referencia ultrasónica."""

from __future__ import annotations

import argparse
from datetime import datetime, timedelta, timezone
import json
import math
import sys
import time
from typing import Sequence

from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, ultrasonic_key
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend
from robotica.sensor_ids import ULTRASONIC_FRONT
from robotica.supervised_advance import SupervisedAdvanceLimits, execute_supervised_advance


def _pins(value: str) -> tuple[str, str]:
    trigger, separator, echo = value.partition(":")
    if not separator:
        raise argparse.ArgumentTypeError("usar TRIGGER:ECHO, por ejemplo D2:D3")
    try:
        ultrasonic_key(trigger, echo)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None
    return trigger, echo


def _positive(value: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("debe ser un número") from exc
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("debe ser finito y mayor que 0")
    return number


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="supervised_advance.sh",
        description="Avance supervisado de 10 a 20 cm estimados contra una referencia ultrasónica plana.",
    )
    parser.add_argument("--ultrasonido", required=True, type=_pins, metavar="TRIGGER:ECHO")
    parser.add_argument("--umbral-obstaculo-cm", required=True, type=_positive)
    parser.add_argument("--progreso-objetivo-cm", type=_positive, default=10.0,
                        help="reducción estimada de rango, entre 10 y 20 cm; por defecto 10")
    parser.add_argument("--cableado-verificado", action="store_true")
    parser.add_argument("--referencia-plana-confirmada", action="store_true")
    parser.add_argument("--zona-despejada-confirmada", action="store_true")
    parser.add_argument("--interruptor-hat-accesible", action="store_true")
    parser.add_argument("--avance-fisico-supervisado", action="store_true")
    parser.add_argument("--entiendo-limites-d6", action="store_true")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    confirmations = (
        args.cableado_verificado, args.referencia_plana_confirmada, args.zona_despejada_confirmada,
        args.interruptor_hat_accesible, args.avance_fisico_supervisado, args.entiendo_limites_d6,
    )
    if not all(confirmations):
        print(json.dumps({"outcome": "ERROR", "reason": "SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED"}))
        return 2
    if not 10.0 <= args.progreso_objetivo_cm <= 20.0:
        print(json.dumps({"outcome": "ERROR", "reason": "TARGET_PROGRESS_OUT_OF_RANGE"}))
        return 2
    from robotica.hat_lock import EXIT_HAT_BUSY, acquire_for_motion_cli

    hat_lock = acquire_for_motion_cli("avance_supervisado")  # antes de abrir robot_hat
    if hat_lock is None:
        return EXIT_HAT_BUSY
    try:
        clock = lambda: datetime.now(timezone.utc)
        reader = ReadOnlyHardwareSensorReader(
            RobotHatV4ReadOnlyBackend(),
            [SensorBinding(ULTRASONIC_FRONT, ultrasonic_key(*args.ultrasonido), "cm", True)],
            clock=clock,
        )
        limits = SupervisedAdvanceLimits(
            speed_fraction=0.30, target_progress_cm=args.progreso_objetivo_cm, minimum_obstacle_cm=args.umbral_obstaculo_cm,
            initial_clearance_margin_cm=5.0, max_duration=timedelta(seconds=4), poll_interval_s=0.1,
        )
        result = execute_supervised_advance(
            reader=reader, backend=RobotHatV4MotionBackend(), limits=limits,
            now=clock, monotonic=time.monotonic, wait=time.sleep,
        )
    finally:
        hat_lock.release()
    print(json.dumps({
        "tool": "supervised_advance", "target_progress_cm": args.progreso_objetivo_cm,
        "outcome": result.outcome.value, "reason": result.reason,
        "initial_distance_cm": result.initial_distance_cm,
        "final_distance_cm": result.final_distance_cm,
        "estimated_progress_cm": result.estimated_progress_cm,
        "notice": "Estimación contra referencia plana; no es odometría ni prueba de corte físico.",
    }, ensure_ascii=False))
    return 0 if result.outcome.value == "TARGET_REACHED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
