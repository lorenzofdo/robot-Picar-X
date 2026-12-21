#!/bin/sh
# Modo búsqueda autónoma: un comando explora, esquiva obstáculos, inspecciona residuos (modelo local +
# API), crea la incidencia con foto, informe y ubicación, espera el «aviso recibido» de la app y sigue.
# Parada: Ctrl+C, ESPACIO, PARADA del panel (opcional) o el supervisor externo; la física, el interruptor
# de la HAT. Antes de armar, el robot real pasa un preflight (cámara, ultrasonido, grises, batería, modelo,
# zonas): un FALLO impide arrancar (omitir solo con --sin-preflight-autorizado-por NOMBRE). Opcional:
# --avisos-url http://IP-LAN:PUERTO/ruta avisa de cada incidencia (sin fotos). Simulador en el PC: sh scripts/busqueda.sh --simulado --sim-acelerar 4
# Al terminar vuelve a la salida (posición ESTIMADA, tope 0,3); --sin-vuelta lo desactiva (fin: TIEMPO_AGOTADO).
# Si no consigue salir de un atasco termina con FIN:AYUDA_NECESARIA y lo dice por voz.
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
runpy.run_module("robotica.search_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
