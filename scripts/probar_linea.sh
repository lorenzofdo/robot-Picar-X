#!/bin/sh
# Sonda de pista SIN MOTORES: muestra lo que ordenaría el seguimiento de línea mientras
# mueves el robot A MANO. Solo lectura de la Robot HAT: sin Picarx(), PWM, servos ni motores.
#
# Montaje de la pista:
#   - Cinta aislante negra de ~2 cm sobre suelo claro; pista de 2-2,5 m.
#   - Curva suave de radio >= 40 cm.
#   - Bahía = banda transversal de otro color (folio blanco o cinta de otro color)
#     de 5-10 cm al final; el bloque va antes de la bahía.
# Procedimiento (la PRIMERA vez, con las ruedas en el aire; se niega a arrancar si hay una misión en marcha):
#   1. Calibrar: scripts/calibrate_grayscale.sh --con-marca --cableado-verificado
#   2. scripts/probar_linea.sh --calibracion calibracion_grises.json --cableado-verificado
#      [--grises A0,A1,A2] [--hz 10] [--duracion-s 120] [--registro datos/linea/sonda_<fecha>.jsonl]
#      moviendo el robot con la mano por la línea, la curva y la bahía.
#   3. Revisar el resumen al pulsar Ctrl+C (o con tools/analizar_linea.py sobre el JSONL).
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
runpy.run_module("robotica.line_probe", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
