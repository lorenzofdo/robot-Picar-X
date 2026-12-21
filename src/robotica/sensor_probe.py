"""Sonda de solo lectura del ultrasonido y los canales ADC A0-A2 de la Robot HAT V4.

Reúne en un solo comando las lecturas que antes exigían escribir Python a mano.
Se apoya en ``ReadOnlyHardwareSensorReader`` y ``RobotHatV4ReadOnlyBackend``:
nunca crea ``Picarx()``, PWM, servos ni motores, y el SDK ``robot_hat`` solo se
importa al pedir la primera lectura de un canal declarado como verificado.

Ningún canal tiene asignación por defecto: la persona que ejecuta la sonda
declara cada uno y activa ``--cableado-verificado`` bajo su responsabilidad.
Esa opción no es una verificación automática del cableado. Sin esa declaración
no se accede a la HAT. Cada lectura sale como ``VALID``, ``INVALID`` o
``UNKNOWN`` con su motivo. Las lecturas no autorizan movimiento ni acreditan
calibración.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import sys
import time
from typing import TextIO

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.hardware_sensors import (
    RawSensorReading,
    ReadOnlyHardwareSensorReader,
    ReadOnlySensorBackend,
    SensorBinding,
)
from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, adc_key, ultrasonic_key
from robotica.sensor_ids import GRAYSCALE_CENTER, GRAYSCALE_LEFT, GRAYSCALE_RIGHT, ULTRASONIC_FRONT


PROBE_ORDER = (ULTRASONIC_FRONT, GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT)
ULTRASONIC_UNIT = "cm"
ADC_UNIT = "adc_raw"
MAX_SAMPLES = 100
MIN_INTERVAL_S = 0.05
MAX_INTERVAL_S = 10.0
NOTICE = (
    "Solo lectura: no autoriza movimiento ni acredita calibración o cableado. "
    "--cableado-verificado es una declaración de quien ejecuta; "
    "no es una verificación automática."
)


@dataclass(frozen=True)
class ProbeReading:
    """Una observación de la sonda con el canal declarado y el detalle de error."""

    sample: int
    channel: str | None
    observation: SensorObservation
    detail: str | None = None

    def to_dict(self) -> dict[str, object]:
        observation = self.observation
        return {
            "sample": self.sample,
            "sensor_id": observation.sensor_id,
            "channel": self.channel,
            "quality": observation.quality.value,
            "value": observation.value,
            "unit": observation.unit,
            "reason": observation.reason,
            "detail": self.detail,
            "observed_at": observation.observed_at.isoformat(),
            "sequence": observation.sequence,
        }


class _ErrorRecordingBackend:
    """Anota el tipo de error del backend sin cambiar cómo lo trata el lector.

    El lector convierte cualquier excepción en ``UNKNOWN/BACKEND_READ_ERROR``;
    este envoltorio solo conserva el nombre de la excepción para distinguir un
    SDK ausente de un fallo de lectura.
    """

    def __init__(self, backend: ReadOnlySensorBackend) -> None:
        self._backend = backend
        self.errors: dict[str, str] = {}

    def read(self, binding: SensorBinding) -> RawSensorReading | None:
        self.errors.pop(binding.sensor_id, None)
        try:
            return self._backend.read(binding)
        except ImportError as exc:
            self.errors[binding.sensor_id] = f"SDK_IMPORT_ERROR:{type(exc).__name__}"
            raise
        except Exception as exc:
            self.errors[binding.sensor_id] = type(exc).__name__
            raise


def build_bindings(
    *,
    ultrasonic: tuple[str, str] | None,
    grayscale: dict[str, str],
    verified: bool,
) -> list[SensorBinding]:
    """Crea los bindings solo para los canales declarados explícitamente."""
    bindings: list[SensorBinding] = []
    if ultrasonic is not None:
        key = ultrasonic_key(*ultrasonic)
        bindings.append(SensorBinding(ULTRASONIC_FRONT, key, ULTRASONIC_UNIT, verified))
    used_channels: set[str] = set()
    for sensor_id in (GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT):
        channel = grayscale.get(sensor_id)
        if channel is None:
            continue
        if channel in used_channels:
            raise ValueError(f"el canal {channel} está asignado a más de un sensor")
        used_channels.add(channel)
        bindings.append(SensorBinding(sensor_id, adc_key(channel), ADC_UNIT, verified))
    return bindings


def run_probe(
    bindings: Sequence[SensorBinding],
    *,
    backend: ReadOnlySensorBackend,
    clock: Callable[[], datetime],
    sleep: Callable[[float], None],
    samples: int,
    interval_s: float,
) -> list[ProbeReading]:
    """Lee los cuatro sensores previstos ``samples`` veces, siempre en el mismo orden."""
    recorder = _ErrorRecordingBackend(backend)
    reader = ReadOnlyHardwareSensorReader(recorder, bindings, clock=clock)
    channels = {binding.sensor_id: binding.backend_key for binding in bindings}
    readings: list[ProbeReading] = []
    for sample in range(1, samples + 1):
        for sensor_id in PROBE_ORDER:
            observation = reader.read(sensor_id)
            detail = recorder.errors.get(sensor_id) if observation.reason == "BACKEND_READ_ERROR" else None
            readings.append(ProbeReading(sample, channels.get(sensor_id), observation, detail))
        if sample < samples:
            sleep(interval_s)
    return readings


def all_requested_valid(readings: Sequence[ProbeReading], requested: set[str]) -> bool:
    """Indica si cada lectura de los sensores pedidos fue ``VALID``."""
    if not requested:
        return False
    return all(
        reading.observation.quality is ObservationQuality.VALID
        for reading in readings
        if reading.observation.sensor_id in requested
    )


def _format_text(reading: ProbeReading, samples: int) -> str:
    observation = reading.observation
    parts = [
        f"muestra {reading.sample}/{samples}",
        f"{observation.sensor_id:<16}",
        f"{observation.quality.value:<7}",
    ]
    if observation.value is not None:
        parts.append(f"{observation.value:g} {observation.unit}")
    parts.append(f"canal={reading.channel or '-'}")
    if observation.reason:
        parts.append(f"motivo={observation.reason}")
    if reading.detail:
        parts.append(f"detalle={reading.detail}")
    if observation.quality is ObservationQuality.VALID:
        parts.append(f"secuencia={observation.sequence}")
    parts.append(f"hora={observation.observed_at.isoformat()}")
    return "  ".join(parts)


def _ultrasonic_pins(text: str) -> tuple[str, str]:
    trigger, separator, echo = text.partition(":")
    if not separator:
        raise argparse.ArgumentTypeError("usar TRIGGER:ECHO, por ejemplo D2:D3")
    try:
        ultrasonic_key(trigger, echo)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None
    return trigger, echo


def _adc_channel(text: str) -> str:
    try:
        adc_key(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None
    return text


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="read_sensors.sh",
        description=(
            "Lee ultrasonido y canales ADC de la Robot HAT V4 en solo lectura. "
            "No crea Picarx(), PWM, servos ni motores."
        ),
    )
    parser.add_argument("--ultrasonido", type=_ultrasonic_pins, metavar="TRIGGER:ECHO",
                        help="Pines digitales del ultrasonido frontal, por ejemplo D2:D3")
    parser.add_argument("--gris-izquierdo", type=_adc_channel, metavar="AN",
                        help="Canal ADC del sensor de grises izquierdo (A0-A7)")
    parser.add_argument("--gris-central", type=_adc_channel, metavar="AN",
                        help="Canal ADC del sensor de grises central (A0-A7)")
    parser.add_argument("--gris-derecho", type=_adc_channel, metavar="AN",
                        help="Canal ADC del sensor de grises derecho (A0-A7)")
    parser.add_argument("--cableado-verificado", action="store_true",
                        help=("Declaración de quien ejecuta: afirma haber comprobado cada canal; "
                              "no verifica el cableado automáticamente"))
    parser.add_argument("--muestras", type=int, default=1,
                        help=f"Número de rondas de lectura (1-{MAX_SAMPLES})")
    parser.add_argument("--intervalo", type=float, default=0.5,
                        help=f"Segundos entre rondas ({MIN_INTERVAL_S:g}-{MAX_INTERVAL_S:g})")
    parser.add_argument("--json", action="store_true", help="Escribe un único documento JSON")
    return parser


def main(
    argv: Sequence[str] | None = None,
    *,
    module_loader: Callable[[], object] | None = None,
    clock: Callable[[], datetime] | None = None,
    sleep: Callable[[float], None] = time.sleep,
    stdout: TextIO | None = None,
) -> int:
    """Ejecuta la sonda; devuelve 0 solo si todas las lecturas pedidas son ``VALID``."""
    out = stdout if stdout is not None else sys.stdout
    parser = _parser()
    args = parser.parse_args(argv)
    if not 1 <= args.muestras <= MAX_SAMPLES:
        parser.error(f"--muestras debe estar entre 1 y {MAX_SAMPLES}")
    if not (math.isfinite(args.intervalo) and MIN_INTERVAL_S <= args.intervalo <= MAX_INTERVAL_S):
        parser.error(f"--intervalo debe estar entre {MIN_INTERVAL_S:g} y {MAX_INTERVAL_S:g} segundos")
    grayscale = {
        sensor_id: channel
        for sensor_id, channel in (
            (GRAYSCALE_LEFT, args.gris_izquierdo),
            (GRAYSCALE_CENTER, args.gris_central),
            (GRAYSCALE_RIGHT, args.gris_derecho),
        )
        if channel is not None
    }
    try:
        bindings = build_bindings(
            ultrasonic=args.ultrasonido, grayscale=grayscale, verified=args.cableado_verificado
        )
    except ValueError as exc:
        parser.error(str(exc))

    clock = clock or (lambda: datetime.now(timezone.utc))
    backend_options: dict[str, object] = {"clock": clock}
    if module_loader is not None:
        backend_options["module_loader"] = module_loader
    backend = RobotHatV4ReadOnlyBackend(**backend_options)
    requested = {binding.sensor_id for binding in bindings}

    if not args.json:
        print("Sonda de sensores de solo lectura: no crea Picarx(), PWM, servos ni motores.", file=out)
        if not bindings:
            print("No se declaró ningún canal: todas las lecturas saldrán UNKNOWN.", file=out)
        elif not args.cableado_verificado:
            print("Sin --cableado-verificado no se importa el SDK ni se accede a la HAT.", file=out)
    try:
        readings = run_probe(
            bindings,
            backend=backend,
            clock=clock,
            sleep=sleep,
            samples=args.muestras,
            interval_s=args.intervalo,
        )
    except KeyboardInterrupt:
        print("Sonda interrumpida: lecturas incompletas.", file=sys.stderr)
        return 130

    ok = all_requested_valid(readings, requested)
    if args.json:
        document = {
            "tool": "sensor_probe",
            "read_only": True,
            "physical_configuration_verified": args.cableado_verificado,
            "samples": args.muestras,
            "interval_s": args.intervalo,
            "all_requested_valid": ok,
            "notice": NOTICE,
            "readings": [reading.to_dict() for reading in readings],
        }
        print(json.dumps(document, ensure_ascii=False, indent=2), file=out)
    else:
        for reading in readings:
            print(_format_text(reading, args.muestras), file=out)
        print(NOTICE, file=out)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
