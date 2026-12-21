#!/bin/sh
# Misión H3 supervisada: panel web local, conducción autónoma con parada ante
# obstáculo (o esquiva), parada por PARADA, pérdida de latido o Ctrl+C, e IA local
# con el robot parado. Requiere UAX_PANEL_TOKEN en el entorno. La parada que no
# depende de este proceso es el supervisor externo; la física, el interruptor de la HAT.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
python_bin=${UAX_PYTHON:-python3}
if ! command -v "$python_bin" >/dev/null 2>&1; then
    printf '%s\n' "Error: no se encontró $python_bin." >&2
    exit 127
fi
# -I ignora PYTHONPATH y ~/.local pero respeta un venv: con la IA local,
# UAX_PYTHON=~/uax-venv/bin/python (venv creado con --system-site-packages).
exec "$python_bin" -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.mission_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
