#!/bin/sh
# Genera un informe H4 a partir de JSONL ya guardado. No lee la HAT ni mueve el robot.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)

if [ "${1:-}" = "--help" ] || [ "${1:-}" = "-h" ]; then
    echo "Uso: sh scripts/informe_sesion.sh --sesion CARPETA [--salida CARPETA]"
    echo "Lee telemetría, incidencias y registro API; genera informe_sesion.md y .json."
    exit 0
fi

exec python3 -I -B -c "import runpy, sys; sys.path.insert(0, sys.argv[1]); sys.argv = ['robotica.session_report', *sys.argv[2:]]; runpy.run_module('robotica.session_report', run_name='__main__')" "$project_dir/src" "$@"
