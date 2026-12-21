#!/bin/sh
# Calibración de solo lectura de los sensores de grises (suelo, línea, marca). Sin Picarx(), PWM, servos ni motores.
# Robot DETENIDO. Ejemplo:
#   scripts/calibrate_grayscale.sh --izquierdo A0 --central A1 --derecho A2 --con-marca --cableado-verificado
# Cinta estrecha (no caben los tres sensores encima): añadir --linea-barrido [--barrido-s 4] y, en el
# paso de la LÍNEA, deslizar el robot a mano de lado, cruzando la cinta entera, durante esos segundos.
# Genera calibracion_grises.json en la raíz del proyecto (no subir a Git); --salida RUTA lo sobrescribe.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Sin -S: robot_hat se instala en los paquetes del sistema y debe poder importarse.
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.grayscale_calibration", run_name="__main__", alter_sys=True)
' "$project_dir/src" --salida "$project_dir/calibracion_grises.json" "$@"
