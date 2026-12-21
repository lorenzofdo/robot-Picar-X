#!/bin/sh
# Captura fotos para el dataset de la IA (robot DETENIDO, sin personas en el encuadre).
# Uso: scripts/capture_dataset.sh --clase sin_residuo|plastico|... --grupo ID-objeto --n 20 --pausa 3 [--resolucion 1296x972]
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Solo necesita la biblioteca estándar: basta python3 del sistema.
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.dataset_capture", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
