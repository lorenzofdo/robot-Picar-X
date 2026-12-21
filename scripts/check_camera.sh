#!/bin/sh
# Inventario de cámara únicamente. Consultar PRUEBAS_REALES.md antes de encender.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Aísla este proceso Python, no los servicios u otros procesos del sistema.
exec python3 -I -S -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv[1])
runpy.run_module("robotica.camera_check", run_name="__main__", alter_sys=True)
' "$project_dir/src"
