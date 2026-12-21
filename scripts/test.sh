#!/bin/sh
# Pruebas de lógica, sin conexión ni acceso a los actuadores.
# No ejecuta el diagnóstico scripts/preflight.sh; se lanza por separado.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)

# Pasada 1: mismo arranque aislado que preflight.sh: -I ignora PYTHONPATH, las
# demás variables PYTHON* y los paquetes del usuario; -S no carga el módulo site
# (ni sitecustomize, usercustomize o archivos .pth). Las pruebas solo usan la
# biblioteca estándar. -B no escribe bytecode. Esto aísla este proceso; no
# controla lo que el sistema ya ejecute por su cuenta.
#
# Pasada 2 (solo si Pillow se puede importar sin -S): los módulos cuyas pruebas
# se OMITEN en la pasada 1 porque necesitan Pillow/numpy de los paquetes del
# sistema (detector de fotos oscuras IMAGEN_OSCURA y aumento de datos). Sigue con
# -I (sin PYTHONPATH ni paquetes del usuario) pero sin -S.
# MODULOS_CON_PILLOW: inyectable (pruebas). TEST_SOLO_PILLOW=1 ejecuta solo la pasada 2.
MODULOS_CON_PILLOW=${MODULOS_CON_PILLOW:-"test_image_brightness test_paste_augment test_floor_reference"}

codigo=0
if [ "${TEST_SOLO_PILLOW:-0}" != 1 ]; then
    python3 -I -S -B -c '
import sys
import unittest
src, tests = sys.argv[1], sys.argv[2]
sys.path.insert(0, src)
unittest.main(module=None, argv=["scripts/test.sh", "discover", "-s", tests, "-t", tests, "-v"])
' "$project_dir/src" "$project_dir/tests" || codigo=$?
fi

# Solo los módulos que existen en este árbol de pruebas.
modulos_pillow=
for m in $MODULOS_CON_PILLOW; do
    [ -f "$project_dir/tests/$m.py" ] && modulos_pillow="$modulos_pillow $m"
done

if [ -z "$modulos_pillow" ]; then
    :
elif python3 -I -B -c 'import PIL.Image' 2>/dev/null; then
    echo "Pasada 2 (con Pillow, sin -S):$modulos_pillow" >&2
    # shellcheck disable=SC2086
    python3 -I -B -c '
import sys
import unittest
src, tests = sys.argv[1], sys.argv[2]
sys.path[:0] = [src, tests]
unittest.main(module=None, argv=["scripts/test.sh", "-v", *sys.argv[3:]])
' "$project_dir/src" "$project_dir/tests" $modulos_pillow || { r=$?; [ "$codigo" -ne 0 ] || codigo=$r; }
else
    echo "AVISO: Pillow no se puede importar: se omite la pasada 2 ($modulos_pillow )." >&2
fi
exit "$codigo"
