#!/bin/sh
# Demostración H2 supervisada: lectura de ultrasonido, avance parado con Ctrl+C
# y recorrido temporizado. Ctrl+C ordena velocidad cero desde Python; la parada
# física sigue siendo el interruptor de la HAT, al alcance de quien supervisa.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.terminal_drive_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
