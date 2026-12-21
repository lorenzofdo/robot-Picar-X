"""Muestra información del entorno Python. No controla el robot ni lee hardware."""

import os
import sys


def main() -> None:
    print("Comprobación del entorno Python del PiCar-X (no controla el robot)")
    print("app.py ejecutado.")
    print(f"Versión de Python: {sys.version.split()[0]}")
    print(f"Directorio de ejecución: {os.getcwd()}")

    # Un entorno virtual aísla dependencias; no aporta seguridad física.
    if sys.prefix != sys.base_prefix:
        print("Entorno virtual: activo")
    else:
        print("Entorno virtual: inactivo")


if __name__ == "__main__":
    main()
