#!/bin/sh
# Verificación guiada en banco del servo de la cámara (canal, eje, signo y rango).
# Un canal cada vez (--canal P0|P2). Pide confirmar ruedas en el aire y motores sin armar. Al terminar (también
# con Ctrl+C) vuelve a 0; si falla, usad el interruptor de la HAT.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'Error: no se encontró python3 en el PATH.' >&2
    exit 127
fi
# Las rutas relativas (p. ej. registros/verificacion_servo_camara.json) cuelgan de la raíz del proyecto.
cd "$project_dir"
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.camera_servo_check", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
