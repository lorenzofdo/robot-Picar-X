#!/bin/sh
# Cronometra la pérdida de enlace (≤2 s) a partir de los registros de la misión.
# Solo lee archivos: no usa la cámara, la HAT ni los motores.
# Uso: sh scripts/cronometrar_enlace.sh CARPETA_DE_REGISTROS
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
exec python3 -I -S -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv[1])
sys.argv = ["link_loss_timing"] + sys.argv[2:]
runpy.run_module("robotica.link_loss_timing", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"