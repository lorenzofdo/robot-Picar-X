"""Captura manual aislada: no se ejecuta al importar ni controla la HAT.

Requiere la revisión y condiciones físicas del procedimiento de cámara D4.
No valida seguridad, identidad de plantas ni calidad visual de la captura.
"""

import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

from robotica.camera_validation import validate_camera_image


def main(argv=None):
    parser = argparse.ArgumentParser(description="Captura manual de una imagen JPEG de prueba.")
    parser.add_argument("destino", help="Ruta nueva del JPEG; no se sobrescriben archivos")
    args = parser.parse_args(argv)
    destination = Path(args.destino)
    if destination.suffix.lower() not in (".jpg", ".jpeg"):
        print("ERROR: el destino debe terminar en .jpg o .jpeg.")
        return 1
    if destination.exists() or destination.is_symlink():
        print("ERROR: el destino ya existe; no se sobrescribirá.")
        return 1
    if not destination.parent.is_dir():
        print("ERROR: la carpeta de destino no existe.")
        return 1
    created_destination = False
    try:
        with tempfile.TemporaryDirectory(prefix="robot-camara-") as tmp:
            image = Path(tmp) / "captura.jpg"
            result = subprocess.run(
                ["rpicam-still", "--nopreview", "--timeout", "1000", "--output", str(image)],
                stdin=subprocess.DEVNULL, capture_output=True, timeout=15, check=False,
            )
            if result.returncode != 0:
                print(f"DESCONOCIDO: la captura terminó con código {result.returncode}.")
                return 1
            if not image.is_file() or image.stat().st_size == 0:
                print("DESCONOCIDO: la cámara no produjo una imagen con contenido.")
                return 1
            validation = validate_camera_image(image)
            if not validation.ok:
                print(f"DESCONOCIDO: la captura no superó la validación JPEG ({validation.reason}).")
                return 1
            with image.open("rb") as source, destination.open("xb") as target:
                created_destination = True
                shutil.copyfileobj(source, target)
    except (OSError, subprocess.TimeoutExpired) as exc:
        if created_destination:
            try:
                destination.unlink()
            except FileNotFoundError:
                pass
            except OSError:
                print("No se pudo eliminar el archivo parcial creado durante esta captura.")
        print(f"DESCONOCIDO: no se pudo completar la captura ({type(exc).__name__}).")
        print("La captura no se guardó; revisa el espacio disponible antes de volver a intentarlo.")
        return 1
    print(f"Captura guardada en {destination}. Revisa la imagen manualmente.")
    print("La captura no acredita la seguridad física ni autoriza movimiento.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
