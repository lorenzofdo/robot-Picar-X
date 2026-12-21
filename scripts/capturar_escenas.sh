#!/bin/sh
# Captura guiada de escenas con referencia humana (robot DETENIDO, sin personas en el encuadre).
# Uso: scripts/capturar_escenas.sh --conjunto entrenamiento|validacion --salida DIR --autor ALIAS
#      scripts/capturar_escenas.sh --conjunto validacion --salida DIR --resumen
# No ejecuta el modelo. Solo biblioteca estándar.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
exec python3 -I -B "$project_dir/tools/capturar_escenas.py" "$@"
