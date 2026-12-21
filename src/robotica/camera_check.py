"""Inventario explícito de cámaras; no captura imágenes ni controla actuadores.

La enumeración consulta la pila de cámara del sistema y no demuestra que se
puedan obtener imágenes ni que el robot sea seguro. No se ejecuta al importar.
Referencia: https://www.raspberrypi.com/documentation/accessories/camera-software.html
"""

import re
import subprocess


def main():
    """Muestra cámaras enumeradas o informa de un resultado desconocido."""
    print("Inventario de cámara: consulta sin captura de imágenes.")
    try:
        result = subprocess.run(
            ["rpicam-hello", "--list-cameras"],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=10,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired, UnicodeError) as exc:
        print(f"DESCONOCIDO: no se pudo consultar la cámara ({type(exc).__name__}).")
        return 1

    if result.returncode != 0:
        print(f"DESCONOCIDO: rpicam-hello terminó con código {result.returncode}.")
        if result.stderr.strip():
            # Limitar la salida y quitar caracteres de control de terminal.
            line = result.stderr.strip().splitlines()[0]
            detail = "".join(c if c.isprintable() else "?" for c in line)[:240]
            print(f"Detalle comunicado por rpicam-hello: {detail}")
        return 1

    lines = result.stdout.splitlines()
    cameras = [line.strip() for line in lines if re.match(r"^\s*\d+\s*:\s*\S", line)]
    no_cameras = "no cameras available" in result.stdout.lower()
    if not cameras or no_cameras:
        print("DESCONOCIDO: no se obtuvo una lista válida con cámaras detectadas.")
        return 1

    print("Cámaras enumeradas:")
    for camera in cameras:
        print(camera)
    print("La enumeración no confirma captura, funcionamiento de imagen ni seguridad física.")
    print("No autoriza el movimiento del robot.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
