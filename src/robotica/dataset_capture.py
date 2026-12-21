"""Captura de fotos para el dataset de la IA local (clases de residuos).

Usa ``rpicam-still`` como ``camera_capture`` y valida cada JPEG con
``camera_validation``. No toca la HAT ni mueve el robot: el robot debe estar
detenido y alguien coloca la planta/luz entre foto y foto (``--pausa``).

AVISO: no fotografíes personas ni caras en el encuadre. Los datasets no se
suben a Git (carpeta ``dataset/`` ignorada).
"""

from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import tempfile
import time
from datetime import datetime
from pathlib import Path
from typing import Callable

from robotica.camera_validation import validate_camera_image
from robotica.waste_classes import WASTE_CLASSES

ALLOWED_CLASSES = WASTE_CLASSES
GROUP_PATTERN = re.compile(r"[a-z0-9-]{1,32}")
DEFAULT_RESOLUTION = (1296, 972)
MAX_PHOTOS = 500
MAX_PAUSE_S = 300.0
CAPTURE_TIMEOUT_S = 15
PEOPLE_WARNING = "AVISO: no debe haber personas ni caras en el encuadre; no se suben fotos de personas."

Capturer = Callable[[Path, int, int], None]


class CaptureError(RuntimeError):
    """La captura no produjo un JPEG válido."""


def capture_jpeg(destination: Path, width: int, height: int, *, runner=subprocess.run,
                 validator=validate_camera_image) -> None:
    """Captura con rpicam-still a un temporal, valida y crea ``destination`` (sin sobrescribir)."""
    created = False
    try:
        with tempfile.TemporaryDirectory(prefix="robot-dataset-") as tmp:
            image = Path(tmp) / "captura.jpg"
            result = runner(
                ["rpicam-still", "--nopreview", "--timeout", "1000", "--width", str(width),
                 "--height", str(height), "--output", str(image)],
                stdin=subprocess.DEVNULL, capture_output=True, timeout=CAPTURE_TIMEOUT_S, check=False,
            )
            if result.returncode != 0:
                raise CaptureError(f"rpicam-still terminó con código {result.returncode}")
            check = validator(image)
            if not check.ok:
                raise CaptureError(f"la captura no superó la validación JPEG ({check.reason})")
            with image.open("rb") as source, destination.open("xb") as target:
                created = True
                shutil.copyfileobj(source, target)
    except (OSError, subprocess.TimeoutExpired) as error:
        if created:
            destination.unlink(missing_ok=True)
        raise CaptureError(f"no se pudo completar la captura ({type(error).__name__})") from error


def validate_class(name: str) -> str:
    label = str(name).strip().lower()
    if label not in ALLOWED_CLASSES:
        raise ValueError(f"clase no permitida: {name!r}; usa una de {', '.join(ALLOWED_CLASSES)}")
    return label


def validate_group(name: str) -> str:
    """ID de objeto o escena ([a-z0-9-]{1,32}); sirve para separar train/test por grupo."""
    group = str(name).strip().lower()
    if not GROUP_PATTERN.fullmatch(group):
        raise ValueError("el grupo (ID de objeto o escena) debe cumplir [a-z0-9-]{1,32}")
    return group


def photo_name(label: str, group: str, moment: datetime, counter: int) -> str:
    return f"{label}_{group}_{moment.strftime('%Y%m%dT%H%M%S')}_{counter:03d}.jpg"


def capture_dataset(
    label: str,
    count: int,
    *,
    group: str,
    dataset_dir: Path,
    pause_s: float = 3.0,
    resolution: tuple[int, int] = DEFAULT_RESOLUTION,
    capturer: Capturer = capture_jpeg,
    sleep: Callable[[float], None] = time.sleep,
    now: Callable[[], datetime] = datetime.now,
    report: Callable[[str], None] = print,
) -> list[Path]:
    """Captura ``count`` fotos en ``dataset_dir/<label>/``; devuelve las rutas creadas."""
    label = validate_class(label)
    group = validate_group(group)
    if isinstance(count, bool) or not isinstance(count, int) or not 1 <= count <= MAX_PHOTOS:
        raise ValueError(f"el número de fotos debe estar entre 1 y {MAX_PHOTOS}")
    if not 0 <= pause_s <= MAX_PAUSE_S:
        raise ValueError(f"la pausa debe estar entre 0 y {MAX_PAUSE_S:g} s")
    width, height = resolution
    if width <= 0 or height <= 0:
        raise ValueError("la resolución debe ser positiva")
    folder = Path(dataset_dir) / label
    folder.mkdir(parents=True, exist_ok=True)
    created: list[Path] = []
    for index in range(1, count + 1):
        if index > 1 and pause_s > 0:
            sleep(pause_s)
        target = folder / photo_name(label, group, now(), index)
        capturer(target, width, height)
        created.append(target)
        report(f"[{index}/{count}] {target}")
    return created


def parse_resolution(text: str) -> tuple[int, int]:
    try:
        width, height = (int(part) for part in text.lower().split("x"))
    except ValueError as error:
        raise argparse.ArgumentTypeError("usa el formato ANCHOxALTO, p. ej. 1296x972") from error
    if width <= 0 or height <= 0:
        raise argparse.ArgumentTypeError("la resolución debe ser positiva")
    return width, height


def main(argv=None, *, capturer: Capturer = capture_jpeg, sleep: Callable[[float], None] = time.sleep) -> int:
    parser = argparse.ArgumentParser(description="Captura fotos para el dataset (robot detenido).")
    parser.add_argument("--clase", required=True, help="una de: " + ", ".join(ALLOWED_CLASSES))
    parser.add_argument("--grupo", required=True,
                        help="ID del objeto o escena ([a-z0-9-]{1,32}); fotos del mismo grupo no se reparten entre train y test")
    parser.add_argument("--n", type=int, default=10, help=f"número de fotos (1-{MAX_PHOTOS})")
    parser.add_argument("--pausa", type=float, default=3.0, help="segundos entre fotos para mover planta/luz")
    parser.add_argument("--resolucion", type=parse_resolution, default=DEFAULT_RESOLUTION,
                        help="ANCHOxALTO (p. ej. 1296x972 o 640x480)")
    parser.add_argument("--dataset", type=Path, default=Path(__file__).resolve().parents[2] / "dataset",
                        help="carpeta raíz del dataset (por defecto dataset/ del proyecto)")
    args = parser.parse_args(argv)
    print(PEOPLE_WARNING)
    print("El robot debe estar DETENIDO; este script no mueve nada.")
    try:
        paths = capture_dataset(args.clase, args.n, group=args.grupo, dataset_dir=args.dataset, pause_s=args.pausa,
                                resolution=args.resolucion, capturer=capturer, sleep=sleep)
    except ValueError as error:
        print(f"ERROR: {error}")
        return 2
    except CaptureError as error:
        print(f"DESCONOCIDO: {error}")
        return 1
    except KeyboardInterrupt:
        print("Captura interrumpida; las fotos ya guardadas se conservan.")
        return 130
    print(f"{len(paths)} fotos guardadas en {args.dataset / validate_class(args.clase)}. Revísalas a mano.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
