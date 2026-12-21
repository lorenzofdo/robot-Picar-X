#!/bin/sh
# Referencia de suelo limpio para la bahía (robot DETENIDO; solo se mueve la cámara, como en la misión).
# Uso (en la Pi, en la bahía LIMPIA, justo antes de los intentos y con la misma luz):
#   sh scripts/referencia_suelo.sh --pan-pin P0 --tilt-pin P2 --camara-verificada [--n 20] [--salida datos/referencia_suelo]
# Usa el MISMO --tilt-suelo/--pan-suelo que la misión. Después, en la misión:
#   sh scripts/ensayo_mision.sh --linea ... -- --referencia-suelo datos/referencia_suelo
# Solo crear (sin capturar) con fotos ya hechas: --solo-crear CARPETA_FOTOS
# Comprobar (1 foto, cámara orientada igual): --probar   → LIMPIO o INCIDENCIA contra la referencia
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
cd "$project_dir"
# Mismo Python que la misión: UAX_PYTHON de datos/sesion.env (venv de la IA con numpy y Pillow).
if [ -z "${UAX_PYTHON:-}" ] && [ -f datos/sesion.env ]; then
    UAX_PYTHON=$(sed -n 's/^UAX_PYTHON=//p' datos/sesion.env | tail -n 1 | tr -d '"'"'"'"')
fi
# «~/…» en sesion.env no lo expande nadie al leerlo con sed: se expande aquí (como haría el shell).
case ${UAX_PYTHON:-} in '~/'*) UAX_PYTHON="$HOME/${UAX_PYTHON#??}" ;; '~') UAX_PYTHON=$HOME ;; esac
python_bin=${UAX_PYTHON:-python3}
command -v "$python_bin" >/dev/null 2>&1 || { printf 'Error: no se encontró %s (UAX_PYTHON o python3).\n' "$python_bin" >&2; exit 127; }
if ! "$python_bin" -I -c 'import numpy, PIL' 2>/dev/null; then
    printf 'Error: %s no tiene numpy y Pillow. Usa el Python de la IA: UAX_PYTHON=~/uax-venv/bin/python sh %s ...\n' "$python_bin" "$0" >&2
    exit 2
fi
# Sin -S: necesita Pillow y numpy (los mismos que el modelo local).
exec "$python_bin" -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.floor_reference_capture", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
