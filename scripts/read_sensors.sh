#!/bin/sh
# Sonda de solo lectura: ultrasonido y ADC de la Robot HAT. Sin Picarx(), PWM, servos ni motores.
# Consultar PRUEBAS_REALES.md antes de energizar la HAT.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Sin -S: robot_hat se instala en los paquetes del sistema y debe poder importarse.
# -I sigue ignorando PYTHONPATH, las variables PYTHON* y los paquetes del usuario.
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.sensor_probe", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
