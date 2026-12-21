#!/bin/sh
# App web de incidencias para el personal de limpieza (puerto 8091). Proceso aparte de la
# misión: nunca envía órdenes de motor. Crea usuarios con:
#   python -m robotica.app_users nuevo --usuario R1
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
python_bin=${UAX_PYTHON:-python3}
if ! command -v "$python_bin" >/dev/null 2>&1; then
    printf '%s\n' "Error: no se encontró $python_bin." >&2
    exit 127
fi
cd "$project_dir"
exec "$python_bin" -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.incident_app_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
