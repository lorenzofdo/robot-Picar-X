#!/bin/sh
# Centra el servo de dirección a 0° lógico y deja la tracción a 0.
# Uso: sh scripts/centrar_ruedas.sh --simulado
#      sh scripts/centrar_ruedas.sh --ruedas-elevadas --interruptor-hat-accesible \
#          [--servo-direccion P1] [--offset-direccion N] [--no-invertir-direccion]
# No mueve la cámara ni arranca la misión. Ante parada enclavada o fallo de
# hardware deja los motores a 0 y sale con código distinto de 0.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Sin -S: en la Pi, robot_hat vive en los paquetes del sistema.
cd "$project_dir"
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.center_wheels_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
