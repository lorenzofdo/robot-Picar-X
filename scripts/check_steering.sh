#!/bin/sh
# Verificación guiada en banco del servo de dirección (canal, signo y centrado).
# Requiere --ruedas-elevadas y --interruptor-hat-accesible. Al terminar (también
# con Ctrl+C) centra el servo; si falla, usad el interruptor de la HAT.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Las rutas relativas (p. ej. datos/verificacion_servo.json) cuelgan de la raíz del proyecto.
cd "$project_dir"
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.steering_check", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
