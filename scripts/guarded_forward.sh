#!/bin/sh
# Comprobación/pulso protegido de Robot HAT V4. Consultar PRUEBAS_REALES.md.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Sin -S: robot_hat está instalado en paquetes del sistema de la Pi.
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.guarded_motion_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
