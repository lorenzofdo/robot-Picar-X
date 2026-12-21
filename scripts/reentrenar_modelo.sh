#!/bin/sh
# Reentrena el modelo local v2 (D1). SE EJECUTA EN EL PORTÁTIL: en la Pi no hay TensorFlow.
#
#   sh scripts/reentrenar_modelo.sh --base DATASET_BASE --propias CARPETA_ENTRENAMIENTO --salida CARPETA_NUEVA
#
# Envuelve tools/preparar_dataset_v2.py: fusiona base + fotos propias en una carpeta NUEVA,
# escribe manifest.json (recuentos, SHA-256 por foto y del conjunto), comprueba que la
# validación no está en el dataset y lanza train_mobilenet.py --semilla 42 --int8.
# Otras opciones: --validacion DIR, --epocas N, --epocas-afinado N, --sin-entrenar.
# Python: ${UAX_PYTHON:-python3} (o python si no hay python3).
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
arch=${UAX_ARQUITECTURA:-$(uname -m)}
case "$arch" in
    arm*|aarch64)
        printf '%s\n' 'Error: esto es una Raspberry Pi (ARM) y no tiene TensorFlow. El reentrenamiento se hace en el PORTÁTIL; en la Pi solo se capturan fotos (scripts/capturar_escenas.sh) y se instala el modelo (scripts/instalar_modelo.sh).' >&2
        exit 2
        ;;
esac
py=${UAX_PYTHON:-}
if [ -z "$py" ]; then
    if command -v python3 >/dev/null 2>&1; then py=python3; elif command -v python >/dev/null 2>&1; then py=python; fi
fi
[ -n "$py" ] || { printf '%s\n' 'Error: no se encontró python3 ni python en el PATH.' >&2; exit 127; }
exec "$py" -B "$project_dir/tools/preparar_dataset_v2.py" "$@"
