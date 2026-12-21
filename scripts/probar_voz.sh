#!/bin/sh
# Prueba de voz SIN MOTORES: dice frases por el altavoz de la Robot HAT.
#   scripts/probar_voz.sh --frase EN_MARCHA
#   scripts/probar_voz.sh --todas [--modo auto|robot_hat|espeak|log|off] [--categoria plastico]
# POR VERIFICAR EN EL ROBOT: canal del altavoz (aplay -l) y volumen (amixer).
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
runpy.run_module("robotica.voice_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
