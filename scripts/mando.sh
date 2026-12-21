#!/bin/sh
# Modo MANDO: conducir el PiCar-X y ver la cámara desde el móvil (misma wifi). Proceso aparte de la
# misión (no conviven). Opcional UAX_PANEL_TOKEN (si falta se genera una clave y se imprime en la
# terminal). La parada que no depende de este proceso es el supervisor externo; la física, el
# interruptor de la HAT. Prueba en el PC: sh scripts/mando.sh --simulado --host 127.0.0.1
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
SESION_ENV=${SESION_ENV:-$project_dir/datos/sesion.env}
simulado=0
modelo_dado=0
for arg in "$@"; do
    case "$arg" in
        --simulado) simulado=1 ;;
        --modelo-dir|--modelo-dir=*) modelo_dado=1 ;;
    esac
done
# Como ensayo_mision.sh: datos/sesion.env aporta UAX_PYTHON (venv con la IA local),
# UAX_API_* (API externa) y UAX_PANEL_TOKEN. Sin él, el modelo sale null y la API no se ofrece.
if [ "$simulado" -eq 0 ]; then
    if [ -f "$SESION_ENV" ]; then
        set -a
        # shellcheck disable=SC1090
        . "$SESION_ENV" || { echo "Error: no se pudo cargar $SESION_ENV (revisa su contenido)." >&2; exit 1; }
        set +a
    else
        echo "AVISO: falta $SESION_ENV (sh scripts/preparar_sesion.sh): sin IA local ni API externa." >&2
    fi
fi
# Modelo por defecto: el instalado en models/actual (como la misión), salvo --modelo-dir explícito.
if [ "$simulado" -eq 0 ] && [ "$modelo_dado" -eq 0 ] && [ -f "$project_dir/models/actual/model.tflite" ]; then
    set -- "$@" --modelo-dir "$project_dir/models/actual"
fi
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
runpy.run_module("robotica.teleop_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
