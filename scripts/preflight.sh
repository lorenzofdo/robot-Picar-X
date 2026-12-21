#!/bin/sh
# Diagnóstico de solo lectura de la Raspberry; no controla la Robot HAT.
# Antes de encender la Pi para usarlo, revisar las decisiones previas de
# PRUEBAS_REALES.md: que este programa solo lea no hace segura la alimentación.
set -eu

project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)

if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi

# Arranque aislado de Python: -I ignora PYTHONPATH y las demás variables PYTHON*
# y los paquetes del usuario; -S no carga el módulo site, de modo que tampoco se
# ejecutan sitecustomize, usercustomize ni archivos .pth de los paquetes
# instalados. El diagnóstico solo usa la biblioteca estándar. -B no escribe
# bytecode. Esto aísla este proceso; no controla lo que el sistema ya ejecute
# por su cuenta (servicios, tareas programadas, etc.).
exec python3 -I -S -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv[1])
runpy.run_module("robotica.diagnostics", run_name="__main__", alter_sys=True)
' "$project_dir/src"
