#!/bin/sh
# Envía una foto y la distancia medida a la API externa y registra el informe (solo texto, no mueve el robot).
# Uso: UAX_API_PROVIDER=openai UAX_API_MODEL=... UAX_API_KEY=... \
#      scripts/external_report.sh --foto foto.jpg --distancia-cm 25 [--decision INCIDENCIA] [--timeout-s 10]
# Sin UAX_PYTHON se usa python3 del sistema.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
python_bin=${UAX_PYTHON:-python3}
if ! command -v "$python_bin" >/dev/null 2>&1; then
    printf 'Error: no se encontró %s (variable UAX_PYTHON o python3).\n' "$python_bin" >&2
    exit 127
fi
PYTHONPATH="$project_dir/src" exec "$python_bin" -B -m robotica.external_client "$@"
