"""Demostración H2 desde una sola terminal: lectura, avance con Ctrl+C y recorrido.

1. Lee el ultrasonido varias veces y muestra cada valor.
2. Tras pulsar Enter, avanza como máximo ``--avance-max-s`` (15 s por defecto)
   hasta que el operador pulsa Ctrl+C, hay un obstáculo o vence el tiempo.
3. Tras una cuenta atrás de 3 s (sin pulsar nada), recorre ``--recorrido-s``
   segundos y para. Ctrl+C durante la cuenta atrás cancela el recorrido.

Ctrl+C durante el movimiento no aborta el programa: marca la parada, el bucle
la detecta tras la espera de 0,1 s o la lectura en curso y ordena velocidad
cero. Es una parada lógica: si el programa se bloquea, no hay vigilante
independiente y la parada física es el interruptor de la HAT.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
from datetime import datetime, timedelta, timezone
import json
import math
import signal
import sys
import time
from typing import Any, TextIO

from robotica.contracts import ObservationQuality, SensorReader
from robotica.guarded_motion import ForwardMotionBackend
from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, ultrasonic_key
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend
from robotica.sensor_ids import ULTRASONIC_FRONT
from robotica.terminal_drive import (
    MAX_SPEED_FRACTION, RAMP_MAX_DURATION, RAMP_SPEED_FRACTIONS, DistanceSample, TerminalDriveLimits,
    TerminalDriveOutcome, TerminalDriveResult, execute_terminal_drive,
)

RAMP_MAX_S = RAMP_MAX_DURATION.total_seconds()

NOTICE = (
    "Ctrl+C y el fin de tiempo ordenan velocidad cero desde Python: es una parada lógica. "
    "La parada física es el interruptor de la HAT, que una persona debe tener al alcance."
)
STOP_FAILED = "\nERROR: no se pudo ordenar velocidad cero. USAR EL INTERRUPTOR DE LA HAT."
SPEED_CHOICES = (0.20, 0.25, 0.30)
ROUTE_COUNTDOWN_S = 3


class StopFlag:
    """Bandera que activan Ctrl+C y las señales de cierre durante el movimiento."""

    def __init__(self) -> None:
        self.requested = False
        self.terminate = False

    def clear(self) -> None:
        self.requested = False

    def __call__(self) -> bool:
        return self.requested


def _pins(value: str) -> tuple[str, str]:
    trigger, separator, echo = value.partition(":")
    if not separator:
        raise argparse.ArgumentTypeError("usar TRIGGER:ECHO, por ejemplo D2:D3")
    try:
        ultrasonic_key(trigger, echo)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None
    return trigger, echo


def _bounded(minimum: float, maximum: float) -> Callable[[str], float]:
    def parse(value: str) -> float:
        try:
            number = float(value)
        except ValueError as exc:
            raise argparse.ArgumentTypeError("debe ser un número") from exc
        if not math.isfinite(number) or not minimum <= number <= maximum:
            raise argparse.ArgumentTypeError(f"debe estar entre {minimum:g} y {maximum:g}")
        return number
    return parse


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="terminal_drive.sh",
        description="Lectura de ultrasonido, avance parado con Ctrl+C y recorrido temporizado.",
    )
    parser.add_argument("--ultrasonido", required=True, type=_pins, metavar="TRIGGER:ECHO")
    parser.add_argument("--umbral-obstaculo-cm", required=True, type=_bounded(10, 200))
    parser.add_argument("--recorrido-s", required=True, type=_bounded(0.5, 15),
                        help="duración del recorrido final (0,5 a 15 s)")
    parser.add_argument("--avance-max-s", type=_bounded(1, 15), default=15.0,
                        help="tiempo máximo del avance parado con Ctrl+C (1 a 15 s; 15 por defecto)")
    parser.add_argument("--velocidad-fraccion", type=float, choices=SPEED_CHOICES, default=MAX_SPEED_FRACTION,
                        help="0,30 es la menor velocidad que venció la carga en suelo el 17-11-2026")
    parser.add_argument("--potencia-rampa", type=float, choices=RAMP_SPEED_FRACTIONS, default=None,
                        help="prueba de potencia para la rampa (0,40/0,45/0,50): sustituye a "
                             "--velocidad-fraccion y exige --avance-max-s y --recorrido-s de 3 s o menos")
    parser.add_argument("--lecturas", type=int, choices=range(1, 21), default=5, metavar="1-20")
    parser.add_argument("--cableado-verificado", action="store_true")
    parser.add_argument("--zona-despejada-confirmada", action="store_true")
    parser.add_argument("--interruptor-hat-accesible", action="store_true")
    parser.add_argument("--avance-fisico-supervisado", action="store_true")
    return parser


def _default_reader(pins: tuple[str, str]) -> SensorReader:
    binding = SensorBinding(ULTRASONIC_FRONT, ultrasonic_key(*pins), "cm", True)
    return ReadOnlyHardwareSensorReader(
        RobotHatV4ReadOnlyBackend(), [binding], clock=lambda: datetime.now(timezone.utc),
    )


def main(
    argv: Sequence[str] | None = None,
    *,
    reader_factory: Callable[[tuple[str, str]], SensorReader] = _default_reader,
    backend_factory: Callable[[], ForwardMotionBackend] = RobotHatV4MotionBackend,
    input_func: Callable[[str], str] = input,
    stdout: TextIO | None = None,
    monotonic: Callable[[], float] = time.monotonic,
    wait: Callable[[float], None] = time.sleep,
    stop_flag: StopFlag | None = None,
) -> int:
    out = stdout if stdout is not None else sys.stdout
    args = _parser().parse_args(argv)
    confirmations = (
        args.cableado_verificado, args.zona_despejada_confirmada,
        args.interruptor_hat_accesible, args.avance_fisico_supervisado,
    )
    if not all(confirmations):
        _say(out, json.dumps({"outcome": "ERROR", "reason": "SUPERVISED_PHYSICAL_CONFIRMATION_REQUIRED"}))
        return 2
    if args.potencia_rampa is not None and max(args.avance_max_s, args.recorrido_s) > RAMP_MAX_S:
        _say(out, json.dumps({"outcome": "ERROR", "reason": "RAMP_POWER_MAX_3_S"}))
        return 2
    hat_lock = None
    if backend_factory is RobotHatV4MotionBackend:  # hardware real (sin backend inyectado)
        from robotica.hat_lock import EXIT_HAT_BUSY, acquire_for_motion_cli

        hat_lock = acquire_for_motion_cli("terminal_drive", out)
        if hat_lock is None:
            return EXIT_HAT_BUSY
    try:
        return _drive_session(args, reader_factory, backend_factory, input_func, out, monotonic, wait,
                              stop_flag or StopFlag())
    finally:
        if hat_lock is not None:
            hat_lock.release()


def _drive_session(args, reader_factory, backend_factory, input_func, out, monotonic, wait, flag) -> int:
    backend = backend_factory()
    demo = _Demo(args, reader_factory(args.ultrasonido), backend, flag, out, monotonic, wait)
    try:
        return demo.run(input_func)
    except (KeyboardInterrupt, EOFError):
        if not _safe_stop(backend):
            _say(out, STOP_FAILED)
            return 3
        _say(out, "\nCancelado por el operador; se ordenó velocidad cero.")
        return 130
    except BaseException:
        if not _safe_stop(backend):
            _say(out, STOP_FAILED)
        raise


class _Demo:
    def __init__(self, args, reader, backend, flag, out, monotonic, wait) -> None:
        self.args = args
        self.reader = reader
        self.backend = backend
        self.flag = flag
        self.out = out
        self.monotonic = monotonic
        self.wait = wait

    def run(self, input_func: Callable[[str], str]) -> int:
        _say(self.out, "=== Demostración H2: lectura, avance con Ctrl+C y recorrido ===")
        _say(self.out, NOTICE)
        self._read_phase()
        input_func(f"\n[2/3] Enter para AVANZAR (máx. {self.args.avance_max_s:g} s). Para parar: Ctrl+C. ")
        free = self._drive_phase("AVANCE", self.args.avance_max_s)
        if self._must_abort(free):
            return self._finish(free, None)
        self._countdown()
        route = self._drive_phase("RECORRIDO", self.args.recorrido_s)
        return self._finish(free, route)

    def _countdown(self) -> None:
        _say(self.out, f"\n[3/3] RECORRIDO de {self.args.recorrido_s:g} s. Empieza solo; Ctrl+C ahora lo cancela.")
        for remaining in range(ROUTE_COUNTDOWN_S, 0, -1):
            _say(self.out, f"  {remaining}...")
            self.wait(1.0)

    def _read_phase(self) -> None:
        _say(self.out, f"\n[1/3] LECTURA del ultrasonido ({self.args.lecturas} muestras)")
        for index in range(1, self.args.lecturas + 1):
            observation = self.reader.read(ULTRASONIC_FRONT)
            if observation.quality is ObservationQuality.VALID and observation.value is not None:
                text = f"{float(observation.value):6.1f} cm"
            else:
                text = f"sin dato válido ({observation.quality.value}: {observation.reason})"
            _say(self.out, f"  lectura {index}: {text}")
            if index < self.args.lecturas:
                self.wait(0.3)

    def _drive_phase(self, name: str, seconds: float) -> TerminalDriveResult:
        ramp = self.args.potencia_rampa is not None
        speed = self.args.potencia_rampa if ramp else self.args.velocidad_fraccion
        limits = TerminalDriveLimits(
            speed_fraction=speed, max_duration=timedelta(seconds=seconds),
            obstacle_cm=self.args.umbral_obstaculo_cm, ramp_test=ramp,
        )
        if ramp:
            _say(self.out, f"PRUEBA DE POTENCIA DE RAMPA ({speed:.0%}): ruedas elevadas o robot al pie de la rampa, "
                           "mano en el interruptor de la HAT")
        _say(self.out, f"{name}: velocidad {speed:.0%}, "
                       f"máximo {seconds:g} s, parada si hay obstáculo a ≤ {limits.obstacle_cm:g} cm")
        self.flag.clear()
        with _stop_signals(self.flag):
            result = execute_terminal_drive(
                reader=self.reader, backend=self.backend, limits=limits, monotonic=self.monotonic,
                wait=self.wait, stop_requested=self.flag, report=self._report,
            )
        if result.outcome is TerminalDriveOutcome.STOP_ERROR:
            _say(self.out, f"{name}: {STOP_FAILED.strip()}")
        else:
            _say(self.out, f"{name} PARADO: {_describe(result)} · velocidad cero ordenada tras {result.driven_s:.1f} s")
        return result

    def _report(self, sample: DistanceSample) -> None:
        if sample.distance_cm is not None:
            _say(self.out, f"  t={sample.elapsed_s:5.1f} s  distancia {sample.distance_cm:6.1f} cm")
        else:
            _say(self.out, f"  t={sample.elapsed_s:5.1f} s  sin dato válido ({sample.reason})")

    def _must_abort(self, result: TerminalDriveResult) -> bool:
        return self.flag.terminate or result.outcome in {
            TerminalDriveOutcome.ACTUATION_ERROR, TerminalDriveOutcome.STOP_ERROR,
        }

    def _finish(self, free: TerminalDriveResult, route: TerminalDriveResult | None) -> int:
        summary: dict[str, Any] = {
            "tool": "terminal_drive",
            "speed_fraction": self.args.potencia_rampa or self.args.velocidad_fraccion,
            "ramp_power_test": self.args.potencia_rampa is not None,
            "free_drive": _as_dict(free), "route": _as_dict(route) if route else None, "notice": NOTICE,
        }
        _say(self.out, "\n" + json.dumps(summary, ensure_ascii=False))
        expected = (
            free.outcome is TerminalDriveOutcome.OPERATOR_STOP
            and route is not None and route.outcome is TerminalDriveOutcome.TIME_LIMIT
        )
        return 0 if expected else 1


_DESCRIPTIONS = {
    TerminalDriveOutcome.OPERATOR_STOP: "Ctrl+C del operador",
    TerminalDriveOutcome.TIME_LIMIT: "tiempo cumplido",
    TerminalDriveOutcome.OBSTACLE: "obstáculo dentro del umbral",
    TerminalDriveOutcome.SENSOR_INVALID: "ultrasonido sin dato válido repetido",
    TerminalDriveOutcome.BLOCKED_AT_START: "no arrancó (obstáculo o sensor inválido al inicio)",
    TerminalDriveOutcome.ACTUATION_ERROR: "error de actuación",
    TerminalDriveOutcome.STOP_ERROR: "ERROR al ordenar velocidad cero: usar el interruptor de la HAT",
}


def _describe(result: TerminalDriveResult) -> str:
    return f"{_DESCRIPTIONS[result.outcome]} ({result.reason})"


def _as_dict(result: TerminalDriveResult) -> dict[str, Any]:
    return {
        "outcome": result.outcome.value, "reason": result.reason,
        "driven_s": round(result.driven_s, 2), "last_distance_cm": result.last_distance_cm,
    }


class _stop_signals:
    """Durante el movimiento, Ctrl+C, SIGTERM y SIGHUP solo activan la bandera."""

    def __init__(self, flag: StopFlag) -> None:
        self._flag = flag
        self._previous: list[tuple[int, Any]] = []

    def __enter__(self) -> None:
        try:
            for name in ("SIGINT", "SIGTERM", "SIGHUP"):
                number = getattr(signal, name, None)
                if number is not None:
                    self._previous.append((number, signal.signal(number, self._handle)))
        except BaseException:
            self.__exit__()
            raise

    def __exit__(self, *exc: object) -> None:
        for number, handler in reversed(self._previous):
            signal.signal(number, handler if handler is not None else signal.SIG_DFL)
        self._previous.clear()

    def _handle(self, number: int, _frame: object) -> None:
        self._flag.requested = True
        if number != signal.SIGINT:
            self._flag.terminate = True


def _safe_stop(backend: ForwardMotionBackend) -> bool:
    try:
        backend.stop()
    except Exception:
        return False
    return True


def _say(out: TextIO, text: str) -> None:
    print(text, file=out, flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
