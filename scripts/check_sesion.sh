#!/bin/sh
set -eu
root=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
out=${1:-"$root/datos/check_sesion.json"}
PYTHONPATH="$root/src" exec python3 "$root/tools/check_sesion.py" --raiz "$root" --salida "$out" --modelo-dir "${MODELO_DIR:-models/actual}"
