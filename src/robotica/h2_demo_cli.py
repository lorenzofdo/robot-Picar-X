"""Flujo H2 supervisado: sonda de sensores y pulso protegido opcional.

Este módulo no implementa un controlador nuevo. Encadena los dos lanzadores
ya revisados: primero ``sensor_probe`` en solo lectura y después
``guarded_motion_cli``, que vuelve a leer el ultrasonido justo antes de un
posible pulso. Por defecto el segundo paso también es solo una comprobación.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
import io
import json
import sys
from typing import TextIO

from robotica import guarded_motion_cli, sensor_probe


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="h2_demo.sh",
        description="Lee sensores y, solo con confirmación explícita, solicita un pulso protegido.",
    )
    parser.add_argument("--ultrasonido", required=True, metavar="TRIGGER:ECHO")
    parser.add_argument("--gris-izquierdo", metavar="AN")
    parser.add_argument("--gris-central", metavar="AN")
    parser.add_argument("--gris-derecho", metavar="AN")
    parser.add_argument("--cableado-verificado", action="store_true")
    parser.add_argument("--muestras", type=int, default=3)
    parser.add_argument("--intervalo", type=float, default=0.2)
    parser.add_argument("--umbral-obstaculo-cm", required=True)
    parser.add_argument("--pulso-fisico", action="store_true")
    parser.add_argument("--entiendo-limites-d5", action="store_true")
    parser.add_argument("--enlace-local-confirmado", action="store_true")
    return parser


def _json_document(text: str, *, reason: str) -> dict[str, object] | None:
    try:
        document = json.loads(text)
    except json.JSONDecodeError:
        return None
    return document if isinstance(document, dict) else None


def _emit(out: TextIO, document: dict[str, object]) -> None:
    print(json.dumps(document, ensure_ascii=False), file=out)


def _probe_args(args: argparse.Namespace) -> list[str]:
    result = ["--ultrasonido", args.ultrasonido]
    for option in ("gris_izquierdo", "gris_central", "gris_derecho"):
        value = getattr(args, option)
        if value is not None:
            result.extend([f"--{option.replace('_', '-')}", value])
    return [*result, "--cableado-verificado", "--muestras", str(args.muestras), "--intervalo", str(args.intervalo), "--json"]


def _motion_args(args: argparse.Namespace) -> list[str]:
    result = [
        "--ultrasonido", args.ultrasonido,
        "--cableado-verificado",
        "--umbral-obstaculo-cm", args.umbral_obstaculo_cm,
        "--enlace-local-confirmado",
    ]
    if args.pulso_fisico:
        result.extend(["--pulso-fisico", "--entiendo-limites-d5"])
    return result


def _run_probe(argv: Sequence[str], stdout: TextIO) -> int:
    return sensor_probe.main(argv, stdout=stdout)


def _run_motion(argv: Sequence[str], stdout: TextIO) -> int:
    return guarded_motion_cli.main(argv, stdout=stdout)


def main(
    argv: Sequence[str] | None = None,
    *,
    probe_runner: Callable[[Sequence[str], TextIO], int] = _run_probe,
    motion_runner: Callable[[Sequence[str], TextIO], int] = _run_motion,
    stdout: TextIO | None = None,
) -> int:
    """Ejecuta la cadena; nunca pasa a movimiento si la sonda no es válida."""
    out = stdout if stdout is not None else sys.stdout
    args = _parser().parse_args(argv)
    if not args.cableado_verificado:
        _emit(out, {"outcome": "ERROR", "reason": "CABLEADO_UNVERIFIED"})
        return 2
    if args.pulso_fisico and (not args.entiendo_limites_d5 or not args.enlace_local_confirmado):
        _emit(out, {"outcome": "ERROR", "reason": "PHYSICAL_CONFIRMATION_REQUIRED"})
        return 2

    probe_output = io.StringIO()
    probe_code = probe_runner(_probe_args(args), probe_output)
    probe_document = _json_document(probe_output.getvalue(), reason="PROBE_OUTPUT_INVALID")
    if probe_document is None or not isinstance(probe_document.get("all_requested_valid"), bool):
        _emit(out, {"outcome": "ERROR", "reason": "PROBE_OUTPUT_INVALID"})
        return 2
    if probe_code != 0 or not probe_document["all_requested_valid"]:
        _emit(out, {
            "tool": "h2_demo",
            "physical_pulse_requested": bool(args.pulso_fisico),
            "outcome": "SENSOR_BLOCKED",
            "sensor_probe": probe_document,
            "motion": None,
        })
        return 1 if probe_code in (0, 1) else 2

    motion_output = io.StringIO()
    motion_code = motion_runner(_motion_args(args), motion_output)
    motion_document = _json_document(motion_output.getvalue(), reason="MOTION_OUTPUT_INVALID")
    if motion_document is None or not isinstance(motion_document.get("outcome"), str):
        _emit(out, {"outcome": "ERROR", "reason": "MOTION_OUTPUT_INVALID", "sensor_probe": probe_document})
        return 2
    _emit(out, {
        "tool": "h2_demo",
        "physical_pulse_requested": bool(args.pulso_fisico),
        "outcome": motion_document["outcome"],
        "sensor_probe": probe_document,
        "motion": motion_document,
    })
    return motion_code


if __name__ == "__main__":
    raise SystemExit(main())
