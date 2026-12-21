"""Verificación guiada en banco del servo de dirección (canal, signo y centrado).

Pensada para quien no tiene experiencia: guía paso a paso con las ruedas
elevadas, pregunta qué se movió y hacia dónde, y al final dice si es seguro usar
``--servo-verificado`` en la misión. Nunca usa ``Picarx()``.

Resultado: se AÑADE una entrada por ejecución a una lista JSON (por defecto
``datos/verificacion_servo.json``). Si el fichero existe pero no es una lista
JSON válida no se sobrescribe: se avisa y se imprime la entrada por pantalla.
Siempre se termina centrando el servo (0°), incluso con Ctrl+C o errores.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import sys
from typing import Any

from robotica.autonomy import MAX_STEER_DEG
from robotica.steering_backend import (
    MAX_OFFSET_DEG,
    RobotHatV4SteeringBackend,
    SteeringBackend,
)

DEFAULT_OUTPUT = "datos/verificacion_servo.json"
SEQUENCE_DEG = (0.0, 10.0, 0.0, -10.0, 0.0, 25.0, 0.0, -25.0, 0.0)
_PWM_CHANNEL = re.compile(r"P(1[01]|[0-9])")
_MAX_PERSON_LEN = 80
HAT_SWITCH_MSG = "USAR EL INTERRUPTOR DE LA HAT"

BackendFactory = Callable[[str, float, bool], SteeringBackend]
InputFn = Callable[[str], str]
PrintFn = Callable[[str], None]


class _Abort(Exception):
    """El usuario pidió salir con 'q'."""


def _default_factory(channel: str, offset_deg: float, invert: bool) -> SteeringBackend:
    return RobotHatV4SteeringBackend(channel=channel, offset_deg=offset_deg, invert=invert)


def _channel(value: str) -> str:
    if not _PWM_CHANNEL.fullmatch(value):
        raise argparse.ArgumentTypeError("el canal debe ser P0..P11")
    return value


def _offset(value: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("offset debe ser un número") from exc
    if not (abs(number) <= MAX_OFFSET_DEG):  # también rechaza NaN
        raise argparse.ArgumentTypeError(f"offset debe estar entre ±{MAX_OFFSET_DEG:g}")
    return number


def _person(value: str) -> str:
    clean = "".join(ch for ch in value if ch.isprintable()).strip()
    if len(clean) > _MAX_PERSON_LEN:
        raise argparse.ArgumentTypeError(f"persona: máximo {_MAX_PERSON_LEN} caracteres")
    return clean


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="check_steering.sh",
        description="Verifica en banco el servo de dirección (canal, signo y centrado).",
    )
    p.add_argument("--canal", type=_channel, default="P1", help="canal PWM P0..P11 (por defecto P1, la dirección de este robot; P0 y P2 mueven la cámara)")
    p.add_argument("--ruedas-elevadas", action="store_true", help="confirmo que las ruedas NO tocan el suelo")
    p.add_argument("--interruptor-hat-accesible", action="store_true",
                   help="confirmo que alcanzo el interruptor de la HAT")
    p.add_argument("--offset", type=_offset, default=0.0, help="corrección de centrado en grados (±15)")
    p.add_argument("--invertir", action="store_true", help="invierte el signo de la dirección")
    p.add_argument("--ajustar-centro", action="store_true",
                   help="tras la secuencia, ajustar el offset con teclas +/-")
    p.add_argument("--salida", default=DEFAULT_OUTPUT, help=f"JSON de resultados (por defecto {DEFAULT_OUTPUT})")
    p.add_argument("--persona", type=_person, default="", help="quién hace la verificación")
    return p


# --------------------------------------------------------------- preguntas

def _ask(prompt: str, options: dict[str, str], input_fn: InputFn, print_fn: PrintFn) -> str:
    while True:
        try:
            raw = input_fn(prompt + " ")
        except EOFError as exc:
            raise _Abort() from exc
        key = raw.strip().lower()
        if key == "q":
            raise _Abort()
        if key in options:
            return options[key]
        print_fn("Respuesta no válida. Opciones: " + ", ".join(options) + " (q = salir).")


def _pause(input_fn: InputFn, print_fn: PrintFn) -> None:
    try:
        raw = input_fn("Pulsa Enter para continuar (q = salir): ")
    except EOFError as exc:
        raise _Abort() from exc
    if raw.strip().lower() == "q":
        raise _Abort()


def _ask_center(input_fn: InputFn, print_fn: PrintFn) -> str:
    return _ask(
        "¿Ruedas rectas? [s]í / [n]o, desviadas a la [d]erecha / [i]zquierda:",
        {"s": "si", "d": "desviadas_derecha", "i": "desviadas_izquierda", "n": "desviadas"},
        input_fn, print_fn,
    )


def _ask_angle(input_fn: InputFn, print_fn: PrintFn) -> tuple[str, str | None]:
    moved = _ask(
        "¿Qué se movió? [d]irección / [c]ámara (pan/tilt) / [n]ada:",
        {"d": "direccion", "c": "camara", "n": "nada"},
        input_fn, print_fn,
    )
    if moved != "direccion":
        return moved, None
    side = _ask(
        "¿Hacia dónde giraron las ruedas? [d]erecha / [i]zquierda:",
        {"d": "derecha", "i": "izquierda"}, input_fn, print_fn,
    )
    return moved, side


def _run_step(
    index: int, total: int, angle: float, backend: SteeringBackend,
    input_fn: InputFn, print_fn: PrintFn,
) -> dict[str, Any]:
    if angle == 0:
        print_fn(f"\nPaso {index}/{total}: CENTRO (0°). Mira si las ruedas quedan rectas.")
    else:
        side = "derecha" if angle > 0 else "izquierda"
        print_fn(f"\nPaso {index}/{total}: {angle:+g}°. Debería girar la dirección hacia la "
                 f"{side}; mira ruedas y cámara.")
    _pause(input_fn, print_fn)
    backend.set_steering(angle)
    entry: dict[str, Any] = {"angulo_deg": angle}
    if angle == 0:
        entry["centro"] = _ask_center(input_fn, print_fn)
    else:
        entry["se_movio"], entry["ruedas"] = _ask_angle(input_fn, print_fn)
    return entry


# ---------------------------------------------------------------- ajuste

def _adjust_center(
    args: argparse.Namespace, backend_holder: list[SteeringBackend | None], factory: BackendFactory,
    input_fn: InputFn, print_fn: PrintFn,
) -> tuple[float, str | None]:
    """Ajusta el offset con +/-; devuelve (offset, respuesta de centro o None si no se guardó)."""
    offset = args.offset
    print_fn("\nAjuste de centrado: '+' / '-' = 1°, 'g' = guardar, 'x' = salir sin cambios (q = abortar).")
    while True:
        print_fn(f"Offset actual: {offset:+g}° (límite ±{MAX_OFFSET_DEG:g}°)")
        key = _ask("[+/-/g/x]:", {"+": "+", "-": "-", "g": "g", "x": "x"}, input_fn, print_fn)
        if key == "x":
            return args.offset, None
        if key == "g":
            return offset, _ask_center(input_fn, print_fn)
        new_offset = offset + (1.0 if key == "+" else -1.0)
        if abs(new_offset) > MAX_OFFSET_DEG:
            print_fn(f"No se puede superar ±{MAX_OFFSET_DEG:g}°.")
            continue
        offset = new_offset
        backend_holder[0] = factory(args.canal, offset, args.invertir)
        backend_holder[0].set_steering(0.0)


# ------------------------------------------------------------- conclusión

def build_conclusion(steps: list[dict[str, Any]], invert_used: bool, offset: float,
                     channel: str) -> dict[str, Any]:
    angle_steps = [s for s in steps if s["angulo_deg"] != 0]
    center_steps = [s for s in steps if s["angulo_deg"] == 0]
    problems: list[str] = []

    moved = [s.get("se_movio") for s in angle_steps]
    canal_correcto = bool(angle_steps) and all(m == "direccion" for m in moved)
    if any(m == "camara" for m in moved):
        problems.append("se movió la cámara: el canal NO es la dirección")
    if any(m == "nada" for m in moved):
        problems.append("en algún paso no se movió nada")
    if len(angle_steps) < 4:
        problems.append("secuencia incompleta")
        canal_correcto = False

    signo = "INCONSISTENTE"
    invertir_sugerido: bool | None = None
    if canal_correcto:
        pos = {s["ruedas"] for s in angle_steps if s["angulo_deg"] > 0}
        neg = {s["ruedas"] for s in angle_steps if s["angulo_deg"] < 0}
        if len(pos) == 1 and len(neg) == 1 and pos != neg:
            positive_right = pos == {"derecha"}
            # Lo probado ya incluía invert_used: si + va a la derecha, ese ajuste es el bueno.
            invertir_sugerido = invert_used if positive_right else (not invert_used)
            signo = "positivo=derecha" if positive_right else "positivo=izquierda (hay que invertir)"
        else:
            problems.append("el sentido de giro es incoherente entre pasos (INCONSISTENTE)")

    adjusted = [s for s in center_steps if s.get("tras_ajuste")]
    relevant = adjusted[-1:] or center_steps  # tras ajustar manda la última comprobación
    centro_recto = len(relevant) > 0 and all(s.get("centro") == "si" for s in relevant)
    if not centro_recto:
        problems.append("las ruedas no quedan rectas en el centro: ajusta con --ajustar-centro")
    if invertir_sugerido is not None and invertir_sugerido != invert_used:
        problems.append("el signo está al revés con el ajuste probado: repite con "
                        + ("--invertir" if invertir_sugerido else "sin --invertir"))

    ok = canal_correcto and signo != "INCONSISTENTE" and centro_recto and not problems
    command = None
    if ok:
        command = (f"--servo-direccion {channel}" + (" --invertir-direccion" if invert_used else "")
                   + f" --offset-direccion {offset:g} --servo-verificado")
    return {
        "canal_correcto": canal_correcto,
        "signo": signo,
        "invertir_sugerido": invertir_sugerido,
        "centro_recto": centro_recto,
        "ok": ok,
        "comando_sugerido": command,
        "problemas": problems,
    }


def _print_conclusion(c: dict[str, Any], print_fn: PrintFn) -> None:
    print_fn("\n=== CONCLUSIÓN ===")
    print_fn(f"canal_correcto: {'sí' if c['canal_correcto'] else 'no'}")
    print_fn(f"signo: {c['signo']}")
    print_fn(f"centro_recto: {'sí' if c['centro_recto'] else 'no'}")
    if c["ok"]:
        print_fn("RESULTADO: OK. Comando sugerido para la misión:")
        print_fn("  " + c["comando_sugerido"])
    else:
        print_fn("RESULTADO: NO usar --servo-verificado todavía. Motivos:")
        for reason in c["problemas"] or ["verificación no completada"]:
            print_fn(f"  - {reason}")


# ------------------------------------------------------------------ JSON

def save_entry(path: Path, entry: dict[str, Any]) -> None:
    entries: list[Any] = []
    if path.exists():
        loaded = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(loaded, list):
            raise ValueError("el fichero existente no es una lista JSON")
        entries = loaded
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps([*entries, entry], ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _safe_save(path: Path, entry: dict[str, Any], print_fn: PrintFn) -> None:
    try:
        save_entry(path, entry)
        print_fn(f"\nResultado guardado en {path}")
    except (OSError, ValueError) as exc:  # JSONDecodeError es ValueError
        print_fn(f"\nNo se pudo guardar en {path}: {exc}. Entrada:")
        print_fn(json.dumps(entry, ensure_ascii=False, indent=2))


# ------------------------------------------------------------------ main

def _center_safely(backend: SteeringBackend | None, print_fn: PrintFn) -> None:
    if backend is None:
        return
    try:
        backend.center()
    except Exception as exc:  # noqa: BLE001 - hay que avisar de cualquier fallo
        print_fn(f"ERROR al centrar el servo: {exc}")
        print_fn(HAT_SWITCH_MSG)


def main(
    argv: list[str] | None = None,
    *,
    backend_factory: BackendFactory | None = None,
    input_fn: InputFn = input,
    print_fn: PrintFn = print,
    now_fn: Callable[[], datetime] | None = None,
) -> int:
    args = build_parser().parse_args(argv)
    if not (args.ruedas_elevadas and args.interruptor_hat_accesible):
        print_fn("Faltan confirmaciones obligatorias: añade --ruedas-elevadas (ruedas sin tocar el "
                 "suelo) y --interruptor-hat-accesible (interruptor de la HAT al alcance). No arranco.")
        return 2
    factory = backend_factory or _default_factory
    now = (now_fn or (lambda: datetime.now(timezone.utc)))()
    holder: list[SteeringBackend | None] = [None]
    steps: list[dict[str, Any]] = []
    offset = args.offset
    status = "completa"
    code = 0
    try:
        holder[0] = factory(args.canal, args.offset, args.invertir)
        total = len(SEQUENCE_DEG)
        print_fn(f"Verificación del servo en {args.canal}. Pasos con Enter; 'q' = abortar y centrar.")
        print_fn(f"Límite de ángulo: ±{MAX_STEER_DEG:g}°. Ten la mano cerca del interruptor de la HAT.")
        for i, angle in enumerate(SEQUENCE_DEG, start=1):
            steps.append(_run_step(i, total, angle, holder[0], input_fn, print_fn))
        if args.ajustar_centro:
            offset, answer = _adjust_center(args, holder, factory, input_fn, print_fn)
            if answer is not None:
                steps.append({"angulo_deg": 0.0, "centro": answer, "tras_ajuste": True})
    except _Abort:
        status = "abortada"
        code = 1
        print_fn("\nAbortado por el usuario.")
    except KeyboardInterrupt:
        status = "interrumpida"
        code = 130
        print_fn("\nInterrumpido (Ctrl+C).")
    except Exception as exc:  # noqa: BLE001 - SDK/hardware: informar y centrar
        status = "error"
        code = 1
        print_fn(f"\nERROR: {exc}")
    finally:
        _center_safely(holder[0], print_fn)

    conclusion = build_conclusion(steps, args.invertir, offset, args.canal)
    if status != "completa":
        conclusion = {**conclusion, "ok": False, "comando_sugerido": None,
                      "problemas": [f"verificación {status}", *conclusion["problemas"]]}
    _print_conclusion(conclusion, print_fn)
    entry = {
        "fecha_utc": now.astimezone(timezone.utc).isoformat(),
        "persona": args.persona,
        "canal": args.canal,
        "offset": offset,
        "invertir": args.invertir,
        "estado": status,
        "pasos": steps,
        "conclusion": conclusion,
    }
    _safe_save(Path(args.salida), entry, print_fn)
    return code


if __name__ == "__main__":
    sys.exit(main())
