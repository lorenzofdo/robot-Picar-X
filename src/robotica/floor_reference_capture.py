"""Captura la referencia de suelo limpio en la bahía (robot DETENIDO; solo se mueve la cámara).

Orienta la cámara igual que la misión (``--camara-suelo``: mismos canales, signo, límites,
pan y tilt), hace ``--n`` fotos de la bahía LIMPIA a la resolución de la misión y crea
``referencia.json`` con ``floor_reference``. Entre foto y foto se pide mover el robot 1-2 cm
o girarlo un poco, como cambia de una parada real a otra. Nunca crea motores ni Picarx():
el servo de dirección solo se mantiene centrado por el propio ``RobotHatCameraServo``.
"""

from __future__ import annotations

import argparse
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

from robotica.camera_verification import DEFAULT_VERIFICATION_PATH
from robotica.floor_reference import (DEFAULT_MARGIN, MIN_IMAGES, FloorReferenceError, build_reference,
                                      describe, image_paths, save_reference)

MISSION_PHOTO_RESOLUTION = (1296, 972)  # igual que mission_cli.MISSION_PHOTO_RESOLUTION
DEFAULT_TILT_DEG = -30.0  # igual que mission_floor_cli.DEFAULT_TILT_DEG
DEFAULT_PAN_DEG = 0.0
MAX_PHOTOS = 60


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="referencia_suelo.sh", description=__doc__.split("\n\n")[0])
    p.add_argument("--n", type=int, default=20, help=f"fotos de la bahía limpia ({MIN_IMAGES}-{MAX_PHOTOS}; por defecto 20)")
    p.add_argument("--salida", type=Path, default=Path("datos/referencia_suelo"),
                   help="carpeta de la referencia (fotos/ y referencia.json); por defecto datos/referencia_suelo")
    p.add_argument("--margen", type=float, default=DEFAULT_MARGIN,
                   help=f"margen sobre la peor foto limpia (por defecto {DEFAULT_MARGIN:g})")
    p.add_argument("--pan-pin", default=None, metavar="P0|P2", help="canal del servo de giro de la cámara (P0)")
    p.add_argument("--tilt-pin", default=None, metavar="P0|P2", help="canal del servo de inclinación (P2)")
    p.add_argument("--camara-verificada", action="store_true", help="servos de la cámara medidos en banco")
    p.add_argument("--verificacion-camara", default=DEFAULT_VERIFICATION_PATH, metavar="RUTA")
    p.add_argument("--pan-suelo", type=float, default=DEFAULT_PAN_DEG, help="el MISMO que en la misión (por defecto 0)")
    p.add_argument("--tilt-suelo", type=float, default=DEFAULT_TILT_DEG, help="el MISMO que en la misión (por defecto -30)")
    p.add_argument("--servo-direccion", default="P1")
    p.add_argument("--sin-orientar", action="store_true",
                   help="no mueve la cámara (si en la misión tampoco se usa --camara-suelo)")
    p.add_argument("--solo-crear", type=Path, default=None, metavar="CARPETA_FOTOS",
                   help="no captura: crea la referencia con fotos ya hechas (p. ej. desde el portátil)")
    p.add_argument("--probar", action="store_true",
                   help="no crea nada: hace UNA foto (cámara orientada igual) y la puntúa contra la referencia de --salida")
    return p


def _aim(args: argparse.Namespace, log: Callable[[str], None]) -> None:
    from robotica.mission_camera_aim import aim_camera  # noqa: PLC0415

    ns = argparse.Namespace(camara_suelo=True, simulado=False, pan_suelo=args.pan_suelo, tilt_suelo=args.tilt_suelo,
                            pan_pin=args.pan_pin, tilt_pin=args.tilt_pin, servo_direccion=args.servo_direccion,
                            verificacion_camara=args.verificacion_camara)
    aim_camera(ns, log)


def run(args: argparse.Namespace, *, ask: Callable[[str], str] = input,
        capture: Callable[[Path, int, int], None] | None = None,
        aim: Callable[[argparse.Namespace, Callable[[str], None]], None] = _aim,
        out: Callable[[str], None] = print) -> int:
    if args.probar:
        return _probe(args, capture=capture, aim=aim, out=out)
    if args.solo_crear is not None:
        photos = image_paths(args.solo_crear)
    else:
        if not MIN_IMAGES <= args.n <= MAX_PHOTOS:
            out(f"Error: --n debe estar entre {MIN_IMAGES} y {MAX_PHOTOS}.")
            return 2
        if not args.sin_orientar:
            if not (args.pan_pin and args.tilt_pin and args.camara_verificada):
                out("Error: para orientar la cámara como en la misión hacen falta --pan-pin, --tilt-pin y "
                    "--camara-verificada (o --sin-orientar si la misión no usa --camara-suelo).")
                return 2
            aim(args, out)
        if capture is None:
            from robotica.dataset_capture import capture_jpeg as capture  # noqa: PLC0415
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        folder = args.salida / "fotos" / stamp
        folder.mkdir(parents=True, exist_ok=True)
        out("Robot DETENIDO sobre la marca de la bahía, bahía LIMPIA (sin residuos, sin manos, sin personas).")
        photos = []
        for i in range(1, args.n + 1):
            if i > 1:
                ask(f"Foto {i}/{args.n}: mueve el robot 1-2 cm o gíralo un poco (como en otra parada) y pulsa Enter... ")
            target = folder / f"suelo_{i:03d}.jpg"
            try:
                capture(target, *MISSION_PHOTO_RESOLUTION)
            except Exception as error:  # una foto fallida no invalida las demás
                out(f"AVISO: foto {i} fallida ({type(error).__name__}); se sigue.")
                continue
            photos.append(target)
            out(f"  foto {i}/{args.n}: {target}")
    try:
        reference = build_reference(photos, margin=args.margen)
    except (FloorReferenceError, ValueError) as error:
        out(f"Error: {error}")
        return 2
    target = save_reference(reference, args.salida)
    out(describe(reference))
    out(f"Referencia guardada en {target}")
    out(f"Úsala en la misión con: -- --referencia-suelo {args.salida}")
    return 0


def _probe(args: argparse.Namespace, *, capture, aim, out: Callable[[str], None]) -> int:
    import tempfile  # noqa: PLC0415

    from robotica.floor_reference import load_reference, score_image  # noqa: PLC0415

    try:
        reference = load_reference(args.salida)
    except FloorReferenceError as error:
        out(f"Error: {error}")
        return 2
    if not args.sin_orientar:
        if not (args.pan_pin and args.tilt_pin and args.camara_verificada):
            out("Error: para orientar la cámara hacen falta --pan-pin, --tilt-pin y --camara-verificada "
                "(o --sin-orientar).")
            return 2
        aim(args, out)
    if capture is None:
        from robotica.dataset_capture import capture_jpeg as capture  # noqa: PLC0415
    with tempfile.TemporaryDirectory(prefix="uax-suelo-prueba-") as tmp:
        photo = Path(tmp) / "prueba.jpg"
        try:
            capture(photo, *MISSION_PHOTO_RESOLUTION)
            result = score_image(reference, photo)
        except Exception as error:  # noqa: BLE001 - se informa y se sale con error
            out(f"Error: no se pudo hacer o puntuar la foto ({type(error).__name__}).")
            return 2
    verdict = "LIMPIO (como la referencia) → OK" if result.clean else "DISTINTO DEL SUELO → INCIDENCIA"
    out(f"Prueba: {result.score:.2f} / umbral {result.threshold:.2f} → {verdict} (parches fuera: {result.patches_over})")
    return 0


def main(argv: list[str] | None = None) -> int:
    return run(_parser().parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
