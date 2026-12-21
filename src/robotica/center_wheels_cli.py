"""CLI manual: centra el servo de dirección y deja la tracción a 0.

``scripts/centrar_ruedas.sh`` es el lanzador. En hardware real exige las
confirmaciones de banco; con ``--simulado`` no toca ``robot_hat``.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from collections.abc import Callable, Sequence
from typing import Any, TextIO

from robotica.center_wheels import CenterWheelsResult, center_wheels
from robotica.steering_backend import MAX_OFFSET_DEG, RobotHatV4SteeringBackend
from robotica.stop_arbiter import StopArbiter, StopSource

_PWM_CHANNEL = re.compile(r"P(1[01]|[0-9])")
DriveFactory = Callable[[], Any]
SteeringFactory = Callable[[str, float, bool], Any]
ArbiterFactory = Callable[[], StopArbiter]


class _SimDrive:
    """Tracción simulada: solo registra ``stop`` / avance (nunca carga el SDK)."""

    def __init__(self) -> None:
        self.speed = 0.0
        self.stops = 0

    def drive_forward(self, speed_fraction: float) -> None:
        self.speed = float(speed_fraction)

    def stop(self) -> None:
        self.speed = 0.0
        self.stops += 1


def _channel(value: str) -> str:
    if not _PWM_CHANNEL.fullmatch(value):
        raise argparse.ArgumentTypeError("el canal debe ser P0..P11")
    return value


def _offset(value: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("offset debe ser un número") from exc
    if abs(number) > MAX_OFFSET_DEG:  # también rechaza NaN
        raise argparse.ArgumentTypeError(f"offset debe estar entre ±{MAX_OFFSET_DEG:g}")
    return number


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="centrar_ruedas.sh",
        description="Centra el servo de dirección a 0° lógico y deja la tracción a 0.",
    )
    p.add_argument("--simulado", action="store_true",
                   help="ensaya la lógica sin robot_hat ni GPIO")
    p.add_argument("--servo-direccion", type=_channel, default="P1",
                   help="canal PWM del servo de dirección (por defecto P1; P0 y P2 son la cámara)")
    p.add_argument("--offset-direccion", type=_offset, default=0.0,
                   help=f"corrección de centrado en grados (±{MAX_OFFSET_DEG:g})")
    p.add_argument("--invertir-direccion", dest="invertir_direccion", action="store_true",
                   default=True, help="invierte el signo (por defecto: sí, como en la misión)")
    p.add_argument("--no-invertir-direccion", dest="invertir_direccion", action="store_false",
                   help="no invertir el signo de la dirección")
    p.add_argument("--ruedas-elevadas", action="store_true",
                   help="confirmo que las ruedas NO tocan el suelo")
    p.add_argument("--interruptor-hat-accesible", action="store_true",
                   help="confirmo que alcanzo el interruptor de la HAT")
    return p


def _real_drive() -> Any:
    from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend

    return RobotHatV4MotionBackend()


def _real_steering(channel: str, offset_deg: float, invert: bool) -> Any:
    return RobotHatV4SteeringBackend(channel=channel, offset_deg=offset_deg, invert=invert)


def _sim_steering(channel: str, offset_deg: float, invert: bool) -> Any:
    return RobotHatV4SteeringBackend(
        channel=channel, offset_deg=offset_deg, invert=invert, sdk_loader=lambda: _FakeSdk())


def _exit_code(result: CenterWheelsResult) -> int:
    if result.outcome == "CENTERED":
        return 0
    if result.outcome == "STOP_LATCHED":
        return 1
    return 1 if result.outcome == "HARDWARE_ERROR" else 2


def main(
    argv: Sequence[str] | None = None,
    *,
    drive_factory: DriveFactory | None = None,
    steering_factory: SteeringFactory | None = None,
    arbiter_factory: ArbiterFactory | None = None,
    stdout: TextIO | None = None,
) -> int:
    out = stdout if stdout is not None else sys.stdout
    args = build_parser().parse_args(argv)
    if not args.simulado and not (args.ruedas_elevadas and args.interruptor_hat_accesible):
        print(json.dumps({
            "tool": "centrar_ruedas",
            "outcome": "CONFIG_ERROR",
            "reason": "CONFIRMACIONES_REQUERIDAS",
            "hint": "hace falta --ruedas-elevadas y --interruptor-hat-accesible (o --simulado)",
        }, ensure_ascii=False), file=out)
        return 2

    hat_lock = None
    if not args.simulado and drive_factory is None:  # hardware real (sin tracción inyectada)
        from robotica.hat_lock import EXIT_HAT_BUSY, acquire_for_motion_cli

        hat_lock = acquire_for_motion_cli("centrar_ruedas", out)
        if hat_lock is None:
            return EXIT_HAT_BUSY
    try:
        return _center_run(args, out, drive_factory, steering_factory, arbiter_factory)
    finally:
        if hat_lock is not None:
            hat_lock.release()


def _center_run(args, out, drive_factory, steering_factory, arbiter_factory) -> int:
    arbiter = (arbiter_factory or StopArbiter)()
    if args.simulado:
        drive = (drive_factory or _SimDrive)()
        make_steering = steering_factory or _sim_steering
    else:
        drive = (drive_factory or _real_drive)()
        make_steering = steering_factory or _real_steering
    steering = make_steering(args.servo_direccion, args.offset_direccion, args.invertir_direccion)

    # Señal Ctrl+C: enclava parada lógica; el finally de center_wheels sigue parando.
    try:
        result = center_wheels(
            drive=drive, steering=steering, arbiter=arbiter,
            channel=args.servo_direccion, offset_deg=args.offset_direccion,
            invert=args.invertir_direccion, simulated=bool(args.simulado),
        )
    except KeyboardInterrupt:
        arbiter.request(StopSource.OPERATOR_SIGNAL, "SIGINT")
        try:
            drive.stop()
        except Exception:  # noqa: BLE001
            pass
        print(json.dumps({
            "tool": "centrar_ruedas", "outcome": "HARDWARE_ERROR", "reason": "SIGINT",
            "traction_stopped": True, "simulated": bool(args.simulado),
        }, ensure_ascii=False), file=out)
        return 130

    payload = {"tool": "centrar_ruedas", **result.to_dict()}
    print(json.dumps(payload, ensure_ascii=False), file=out)
    return _exit_code(result)


class _FakeSdk:
    """SDK mínimo para --simulado sin robot_hat instalado."""

    def Servo(self, channel: str) -> "_FakeServo":  # noqa: N802
        return _FakeServo(channel)


class _FakeServo:
    def __init__(self, channel: str) -> None:
        self.channel = channel
        self.angles: list[float] = []

    def angle(self, value: float) -> None:
        self.angles.append(float(value))


if __name__ == "__main__":
    sys.exit(main())
