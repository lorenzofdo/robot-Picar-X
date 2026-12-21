"""Lanzador explícito para comprobar o solicitar un único pulso protegido.

El modo predeterminado no crea motores. ``--pulso-fisico`` exige además una
declaración explícita de supervisión y de los límites pendientes de D5; esas
opciones no convierten la prueba en segura ni sustituyen un corte físico.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
from datetime import datetime, timedelta, timezone
import json
import math
import sys
import time
from typing import TextIO

from robotica.contracts import SensorObservation, SensorReader
from robotica.guarded_motion import GuardedMotionLimits, GuardedMotionOutcome, execute_guarded_forward_pulse
from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, ultrasonic_key
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend
from robotica.sensor_ids import ULTRASONIC_FRONT


MAX_SPEED_FRACTION = 0.30
MAX_DURATION = timedelta(milliseconds=300)


class _RecordingReader:
    def __init__(self, reader: SensorReader) -> None:
        self._reader = reader
        self.observation: SensorObservation | None = None

    def read(self, sensor_id: str) -> SensorObservation:
        self.observation = self._reader.read(sensor_id)
        return self.observation


class _CheckOnlyBackend:
    """Backend nulo: permite evaluar la guardia sin construir motores."""

    def __init__(self) -> None:
        self.forward_requested = False
        self.stop_requested = False

    def drive_forward(self, speed_fraction: float) -> None:
        self.forward_requested = True

    def stop(self) -> None:
        self.stop_requested = True


def _pins(value: str) -> tuple[str, str]:
    trigger, separator, echo = value.partition(":")
    if not separator:
        raise argparse.ArgumentTypeError("usar TRIGGER:ECHO, por ejemplo D2:D3")
    try:
        ultrasonic_key(trigger, echo)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None
    return trigger, echo


def _positive_cm(value: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("el umbral debe ser numérico") from exc
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("el umbral debe ser finito y mayor que 0")
    return number


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="guarded_forward.sh",
        description="Comprueba la guardia de ultrasonido; el pulso físico es explícito y limitado.",
    )
    parser.add_argument("--ultrasonido", required=True, type=_pins, metavar="TRIGGER:ECHO")
    parser.add_argument("--cableado-verificado", action="store_true")
    parser.add_argument("--umbral-obstaculo-cm", required=True, type=_positive_cm)
    parser.add_argument("--pulso-fisico", action="store_true")
    parser.add_argument("--entiendo-limites-d5", action="store_true")
    parser.add_argument("--enlace-local-confirmado", action="store_true")
    return parser


def _build_reader(pins: tuple[str, str], clock: Callable[[], datetime]) -> SensorReader:
    binding = SensorBinding(ULTRASONIC_FRONT, ultrasonic_key(*pins), "cm", True)
    return ReadOnlyHardwareSensorReader(RobotHatV4ReadOnlyBackend(), [binding], clock=clock)


def _observation_dict(observation: SensorObservation | None) -> dict[str, object] | None:
    if observation is None:
        return None
    return {
        "quality": observation.quality.value,
        "value": observation.value,
        "unit": observation.unit,
        "reason": observation.reason,
        "observed_at": observation.observed_at.isoformat(),
        "sequence": observation.sequence,
    }


def main(
    argv: Sequence[str] | None = None,
    *,
    reader_factory: Callable[[tuple[str, str], Callable[[], datetime]], SensorReader] = _build_reader,
    motion_backend_factory: Callable[[], object] = RobotHatV4MotionBackend,
    clock: Callable[[], datetime] | None = None,
    wait: Callable[[float], None] = time.sleep,
    stdout: TextIO | None = None,
) -> int:
    """Devuelve 0 permitido/terminado, 1 bloqueado y 2 error o configuración."""
    out = stdout if stdout is not None else sys.stdout
    args = _parser().parse_args(argv)
    if not args.cableado_verificado:
        print(json.dumps({"outcome": "ERROR", "reason": "CABLEADO_UNVERIFIED"}), file=out)
        return 2
    if args.pulso_fisico and (not args.entiendo_limites_d5 or not args.enlace_local_confirmado):
        print(json.dumps({"outcome": "ERROR", "reason": "PHYSICAL_CONFIRMATION_REQUIRED"}), file=out)
        return 2

    hat_lock = None
    if args.pulso_fisico and motion_backend_factory is RobotHatV4MotionBackend:  # pulso real, sin backend inyectado
        from robotica.hat_lock import EXIT_HAT_BUSY, acquire_for_motion_cli

        hat_lock = acquire_for_motion_cli("avance_guardado", out)
        if hat_lock is None:
            return EXIT_HAT_BUSY
    try:
        return _guarded_run(args, out, reader_factory, motion_backend_factory, clock, wait)
    finally:
        if hat_lock is not None:
            hat_lock.release()


def _guarded_run(args, out, reader_factory, motion_backend_factory, clock, wait) -> int:
    current_clock = clock or (lambda: datetime.now(timezone.utc))
    reader = _RecordingReader(reader_factory(args.ultrasonido, current_clock))
    physical = bool(args.pulso_fisico)
    backend = motion_backend_factory() if physical else _CheckOnlyBackend()
    result = execute_guarded_forward_pulse(
        reader=reader,
        backend=backend,
        limits=GuardedMotionLimits(MAX_SPEED_FRACTION, MAX_DURATION),
        speed_fraction=MAX_SPEED_FRACTION,
        duration=MAX_DURATION,
        now=current_clock(),
        max_observation_age=timedelta(seconds=1),
        previous_ultrasonic_sequence=None,
        emergency_stop=False,
        network_connected=bool(args.enlace_local_confirmado),
        minimum_obstacle_cm=args.umbral_obstaculo_cm,
        max_obstacle_age_s=1,
        wait=wait,
    )
    outcome = "ALLOW" if not physical and result.outcome is GuardedMotionOutcome.COMPLETED else result.outcome.value
    print(json.dumps({
        "tool": "guarded_forward",
        "physical_pulse_requested": physical,
        "speed_fraction": MAX_SPEED_FRACTION,
        "duration_ms": int(MAX_DURATION.total_seconds() * 1000),
        "minimum_obstacle_cm": args.umbral_obstaculo_cm,
        "observation": _observation_dict(reader.observation),
        "outcome": outcome,
        "reason": result.reason,
        "d5_notice": "No acredita corte físico, rearme, watchdog ni inmovilidad.",
    }, ensure_ascii=False), file=out)
    if result.outcome is GuardedMotionOutcome.COMPLETED:
        return 0
    return 1 if result.outcome is GuardedMotionOutcome.BLOCKED else 2


if __name__ == "__main__":
    raise SystemExit(main())
