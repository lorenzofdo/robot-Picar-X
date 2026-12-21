#!/bin/sh
# Evalúa la IA local con fotos reales etiquetadas de la cámara del robot (sin Internet).
# Uso: scripts/evaluate_real_photos.sh [--fotos validacion_real] [--modelo models] [--salida datos/evaluacion_real]
#
# `python3 -I` ignora los paquetes del usuario (~/.local) pero NO los de un venv:
# si UAX_PYTHON apunta al python de un venv creado con --system-site-packages
# (p. ej. ~/uax-venv/bin/python, con ai-edge-litert, numpy y Pillow), -I lo respeta.
# Sin UAX_PYTHON se usa python3 del sistema.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
python_bin=${UAX_PYTHON:-python3}
if ! command -v "$python_bin" >/dev/null 2>&1; then
    printf 'Error: no se encontró %s (variable UAX_PYTHON o python3).\n' "$python_bin" >&2
    exit 127
fi
exec "$python_bin" -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.real_photo_eval", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
