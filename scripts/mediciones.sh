#!/bin/sh
# Registro manual de mediciones de los ensayos (sin hardware).
# Uso: scripts/mediciones.sh nuevo|anotar|resumen|markdown [opciones]
# No cambia de directorio: --archivo y el CSV por defecto se resuelven contra el directorio actual.
set -eu
dir_del_repo=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
exec "${PYTHON:-python3}" "$dir_del_repo/tools/mediciones.py" "$@"
