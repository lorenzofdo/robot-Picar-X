"""Verificación guiada en banco de un canal del servo de la cámara (eje, signo y rango).

Se prueba UN canal cada vez (``--canal P0|P2``; P1 es la dirección y se rechaza).
Con las ruedas en el aire y los motores sin armar, el canal se mueve en la
secuencia 0, +5, 0, -5, 0, +10, 0, -10, 0 (tope ±15°) con pasos de 2° cada 50 ms y
1 s de pausa, y tras cada posición se pregunta qué hizo la cámara. Si responden
«ruedas» se aborta y se vuelve a 0. Con ``--rango-amplio`` y la fase básica completa se
continúa con ±20 y ±30 (tope duro 35°); si en un sentido responden «nada» o «t» (tope,
forzado o ruido) ese sentido se queda en el último ángulo que sí se movió bien. Concluye eje (pan/tilt), signo y rango útil.

Resultado: se AÑADE una entrada por ejecución a una lista JSON (por defecto
``registros/verificacion_servo_camara.json``, relativo a la raíz del proyecto).
Si el fichero existe pero no es una lista JSON válida no se sobrescribe: se avisa
y se imprime la entrada. Siempre se termina volviendo a 0°.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
from datetime import datetime, timezone
from functools import partial
import json
from pathlib import Path
import sys
import time
from typing import Any

from robotica.camera_servo import CameraServoBackend, RobotHatCameraServo
from robotica.steering_check import save_entry

DEFAULT_OUTPUT = "registros/verificacion_servo_camara.json"
SEQUENCE_DEG = (0, 5, 0, -5, 0, 10, 0, -10, 0)
WIDE_MAGNITUDES_DEG = (20, 30)
MAX_BENCH_DEG = 15.0
MAX_WIDE_DEG = 35.0
STEP_DEG = 2.0
STEP_PERIOD_S = 0.05
PAUSE_S = 1.0
STEERING_CHANNEL = "P1"
CAMERA_CHANNELS = ("P0", "P2")
HAT_SWITCH_MSG = "USAR EL INTERRUPTOR DE LA HAT"
_MAX_PERSON_LEN = 80

# respuesta -> (eje, signo lógico: pan +1 = derecha, tilt +1 = arriba)
_DIRECTIONS = {
    "arriba": ("tilt", 1), "abajo": ("tilt", -1),
    "derecha": ("pan", 1), "izquierda": ("pan", -1),
}
_ANSWERS = {
    "a": "arriba", "b": "abajo", "i": "izquierda", "d": "derecha", "n": "nada", "r": "ruedas", "t": "tope",
    **{word: word for word in (*_DIRECTIONS, "nada", "ruedas", "tope")},
}
_SIGN_TEXT = {
    ("pan", 1): "positivo=derecha", ("pan", -1): "positivo=izquierda",
    ("tilt", 1): "positivo=arriba", ("tilt", -1): "positivo=abajo",
}

ServoFactory = Callable[[str], CameraServoBackend]
InputFn = Callable[[str], str]
PrintFn = Callable[[str], None]


class _Abort(Exception):
    """El operador pidió salir con 'q' (o se acabó la entrada)."""


class _WheelsMoved(Exception):
    """El operador vio moverse las ruedas: el canal es la dirección."""


def _default_factory(channel: str, wide: bool = False) -> CameraServoBackend:
    limit = MAX_WIDE_DEG if wide else MAX_BENCH_DEG
    other = next(c for c in CAMERA_CHANNELS if c != channel)  # el otro eje no se toca
    return RobotHatCameraServo(
        channel, other, steering_channel=STEERING_CHANNEL,
        pan_limits=(-limit, limit), max_deg_per_s=STEP_DEG / STEP_PERIOD_S,
        step_deg=STEP_DEG)


def _channel(value: str) -> str:
    if value == STEERING_CHANNEL:
        raise argparse.ArgumentTypeError(f"{STEERING_CHANNEL} es la dirección: no se prueba aquí")
    if value not in CAMERA_CHANNELS:
        raise argparse.ArgumentTypeError("el canal debe ser P0 o P2")
    return value


def _person(value: str) -> str:
    clean = "".join(ch for ch in value if ch.isprintable()).strip()
    if len(clean) > _MAX_PERSON_LEN:
        raise argparse.ArgumentTypeError(f"persona: máximo {_MAX_PERSON_LEN} caracteres")
    return clean


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="check_camera_servo.sh",
        description="Verifica en banco un canal del servo de la cámara (eje, signo y rango).",
    )
    p.add_argument("--canal", type=_channel, required=True, help="canal a probar: P0 o P2 (un canal cada vez)")
    p.add_argument("--salida", default=DEFAULT_OUTPUT, help=f"JSON de resultados (por defecto {DEFAULT_OUTPUT})")
    p.add_argument("--persona", type=_person, default="", help="quién hace la verificación")
    p.add_argument("--rango-amplio", action="store_true",
                   help="tras la fase básica, prueba también ±20 y ±30 (tope duro 35°)")
    return p


# --------------------------------------------------------------- preguntas

def _read(prompt: str, input_fn: InputFn) -> str:
    try:
        raw = input_fn(prompt + " ")
    except EOFError as exc:
        raise _Abort() from exc
    key = raw.strip().lower()
    if key == "q":
        raise _Abort()
    return key


def _confirm_bench(input_fn: InputFn, print_fn: PrintFn) -> bool:
    print_fn("ATENCIÓN: las ruedas deben estar EN EL AIRE (sin tocar el suelo) y los MOTORES SIN ARMAR "
             "(interruptor de la HAT al alcance).")
    try:
        return _read("¿Ruedas en el aire y motores sin armar? [s/n]:", input_fn) in ("s", "si", "sí")
    except _Abort:
        return False


def _ask_observation(input_fn: InputFn, print_fn: PrintFn) -> str:
    prompt = ("¿Qué hizo la cámara? [a]rriba / a[b]ajo / [i]zquierda / [d]erecha / [n]ada / "
              "[t]ope (nada/forzado/ruido) / [r]uedas (se movieron las ruedas) (q = salir):")
    while True:
        answer = _ANSWERS.get(_read(prompt, input_fn))
        if answer is not None:
            return answer
        print_fn("Respuesta no válida.")


def _run_sequence(servo: CameraServoBackend, steps: list[dict[str, Any]], input_fn: InputFn,
                  print_fn: PrintFn, sleep_fn: Callable[[float], None]) -> None:
    total = len(SEQUENCE_DEG)
    for index, angle in enumerate(SEQUENCE_DEG, start=1):
        print_fn(f"\nPaso {index}/{total}: {angle:+g}°")
        servo.set_pan(float(angle))
        sleep_fn(PAUSE_S)
        answer = _ask_observation(input_fn, print_fn)
        steps.append({"angulo_deg": float(angle), "respuesta": answer})
        if answer == "ruedas":
            raise _WheelsMoved()


def _run_wide(servo: CameraServoBackend, steps: list[dict[str, Any]], input_fn: InputFn,
              print_fn: PrintFn, sleep_fn: Callable[[float], None]) -> None:
    """Fase opcional ±20/±30: un sentido se corta en cuanto responden «nada» o «tope»."""
    last_basic = {1 if s["angulo_deg"] > 0 else -1: s["respuesta"] in _DIRECTIONS
                  for s in steps if abs(s["angulo_deg"]) == max(abs(a) for a in SEQUENCE_DEG)}
    open_sense = {1: last_basic.get(1, False), -1: last_basic.get(-1, False)}
    print_fn(f"\nFase de rango amplio (±{WIDE_MAGNITUDES_DEG[0]}, ±{WIDE_MAGNITUDES_DEG[-1]}°; tope duro {MAX_WIDE_DEG:g}°).")
    for magnitude in WIDE_MAGNITUDES_DEG:
        for sense in (1, -1):
            if not open_sense[sense]:
                continue
            angle = float(sense * magnitude)
            print_fn(f"\nRango amplio: {angle:+g}°")
            servo.set_pan(angle)
            sleep_fn(PAUSE_S)
            answer = _ask_observation(input_fn, print_fn)
            steps.append({"angulo_deg": angle, "respuesta": answer, "fase": "amplia"})
            if answer == "ruedas":
                raise _WheelsMoved()
            if answer not in _DIRECTIONS:
                open_sense[sense] = False
            servo.set_pan(0.0)
            sleep_fn(PAUSE_S)


# ------------------------------------------------------------- conclusión

def _observations(steps: list[dict[str, Any]]) -> list[tuple[float, str, int]]:
    """(ángulo, eje, signo del mando positivo) por cada paso con movimiento visible."""
    found = []
    for step in steps:
        angle, answer = step["angulo_deg"], step.get("respuesta")
        if angle != 0 and answer in _DIRECTIONS:
            axis, direction = _DIRECTIONS[answer]
            found.append((angle, axis, direction * (1 if angle > 0 else -1)))
    return found


def _useful_range(seen: list[tuple[float, str, int]]) -> dict[str, float | None]:
    angles = [a for a, _, _ in seen]
    return {
        "positivo_deg": max((a for a in angles if a > 0), default=0.0),
        "negativo_deg": min((a for a in angles if a < 0), default=0.0),
        "minimo_visible_deg": min((abs(a) for a in angles), default=None),
    }


def build_conclusion(steps: list[dict[str, Any]], channel: str) -> dict[str, Any]:
    seen = _observations(steps)
    problems: list[str] = []
    warnings: list[str] = []
    axis: str | None = None
    sign = "NINGUNO"
    invert: bool | None = None
    axes = {o[1] for o in seen}
    signs = {o[2] for o in seen}
    if not seen:
        problems.append("no se movió nada con ±5° ni ±10°: canal sin carga, sin respuesta o sin alimentar")
    elif len(axes) > 1 or len(signs) > 1:
        sign = "INCONSISTENTE"
        problems.append("las respuestas mezclan ejes o sentidos: repetir la prueba")
    else:
        axis, positive = next(iter(axes)), next(iter(signs))
        sign, invert = _SIGN_TEXT[(axis, positive)], positive == -1
        if len({a > 0 for a, _, _ in seen}) == 1:
            warnings.append("solo se movió en un solo sentido: el otro puede estar en un tope mecánico")
    ok = axis is not None
    command = None
    if ok:
        command = f"--{axis}-pin {channel}" + (" (con el sentido invertido)" if invert else "")
    return {
        "canal": channel, "eje": axis, "signo": sign, "invertir_sugerido": invert,
        "rango_util": _useful_range(seen), "ok": ok, "comando_sugerido": command,
        "problemas": problems, "avisos": warnings,
    }


def _print_conclusion(c: dict[str, Any], print_fn: PrintFn) -> None:
    print_fn("\n=== CONCLUSIÓN ===")
    print_fn(f"canal: {c['canal']}  eje: {c['eje'] or 'desconocido'}  signo: {c['signo']}")
    print_fn(f"rango útil: {c['rango_util']}")
    if c["ok"]:
        print_fn(f"RESULTADO: OK. Para la misión: {c['comando_sugerido']}")
    else:
        print_fn("RESULTADO: este canal NO queda verificado. Motivos:")
        for reason in c["problemas"] or ["verificación no completada"]:
            print_fn(f"  - {reason}")
    for warning in c["avisos"]:
        print_fn(f"AVISO: {warning}")


# ------------------------------------------------------------------ main

def _safe_save(path: Path, entry: dict[str, Any], print_fn: PrintFn) -> None:
    try:
        save_entry(path, entry)
        print_fn(f"\nResultado guardado en {path}")
    except (OSError, ValueError) as exc:  # JSONDecodeError es ValueError
        print_fn(f"\nNo se pudo guardar en {path}: {exc}. Entrada:")
        print_fn(json.dumps(entry, ensure_ascii=False, indent=2))


def _return_to_zero(servo: CameraServoBackend | None, print_fn: PrintFn) -> None:
    if servo is None:
        return
    try:
        servo.set_pan(0.0)
    except Exception as exc:  # noqa: BLE001 - hay que avisar de cualquier fallo
        print_fn(f"ERROR al volver a 0: {exc}")
        print_fn(HAT_SWITCH_MSG)


def _execute(args: argparse.Namespace, factory: ServoFactory, steps: list[dict[str, Any]],
             input_fn: InputFn, print_fn: PrintFn, sleep_fn: Callable[[float], None]) -> tuple[str, int]:
    servo: CameraServoBackend | None = None
    status, code = "completa", 0
    try:
        servo = factory(args.canal)
        print_fn(f"Verificación del canal {args.canal} (tope ±{(MAX_WIDE_DEG if args.rango_amplio else MAX_BENCH_DEG):g}°). 'q' = abortar y volver a 0.")
        _run_sequence(servo, steps, input_fn, print_fn, sleep_fn)
        if args.rango_amplio:
            _run_wide(servo, steps, input_fn, print_fn, sleep_fn)
    except _WheelsMoved:
        status, code = "abortada_ruedas", 1
        print_fn("\nSe movieron las RUEDAS: este canal es la dirección. Abortando y volviendo a 0.")
    except _Abort:
        status, code = "abortada", 1
        print_fn("\nAbortado por el usuario.")
    except KeyboardInterrupt:
        status, code = "interrumpida", 130
        print_fn("\nInterrumpido (Ctrl+C).")
    except Exception as exc:  # noqa: BLE001 - SDK/hardware: informar y volver a 0
        status, code = "error", 1
        print_fn(f"\nERROR: {exc}")
    finally:
        _return_to_zero(servo, print_fn)
    return status, code


def main(
    argv: list[str] | None = None,
    *,
    servo_factory: ServoFactory | None = None,
    input_fn: InputFn = input,
    print_fn: PrintFn = print,
    sleep_fn: Callable[[float], None] = time.sleep,
    now_fn: Callable[[], datetime] | None = None,
) -> int:
    args = build_parser().parse_args(argv)
    if not _confirm_bench(input_fn, print_fn):
        print_fn("Sin confirmación de ruedas en el aire y motores sin armar. No arranco.")
        return 2
    steps: list[dict[str, Any]] = []
    status, code = _execute(args, servo_factory or partial(_default_factory, wide=args.rango_amplio), steps, input_fn, print_fn, sleep_fn)
    conclusion = build_conclusion(steps, args.canal)
    if status != "completa":
        extra = ["se movieron las ruedas: este canal es la dirección, no la cámara"] if status == "abortada_ruedas" else []
        conclusion = {**conclusion, "ok": False, "comando_sugerido": None,
                      "problemas": [f"verificación {status}", *extra, *conclusion["problemas"]]}
    _print_conclusion(conclusion, print_fn)
    now = (now_fn or (lambda: datetime.now(timezone.utc)))()
    entry = {
        "fecha_utc": now.astimezone(timezone.utc).isoformat(), "persona": args.persona,
        "canal": args.canal, "eje": conclusion["eje"], "signo": conclusion["signo"],
        "rango_util": conclusion["rango_util"], "estado": status, "pasos": steps,
        "conclusion": conclusion,
    }
    _safe_save(Path(args.salida), entry, print_fn)
    return code


if __name__ == "__main__":
    sys.exit(main())
