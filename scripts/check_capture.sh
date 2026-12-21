#!/bin/sh
# Captura manual: comprobar PRUEBAS_REALES.md y condiciones D4 antes de usar.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Aísla este proceso Python, no los demás procesos del sistema.
exec python3 -I -S -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.camera_capture", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
