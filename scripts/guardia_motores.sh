#!/bin/sh
# Proceso separado: requiere PID, latido y un backend de la lista fija (robot-hat-v4).
# No instala servicios ni inicia movimiento.
set -eu
# BLOQUEADA tras la revision de seguridad: solo arranca con --experimental-banco.
blocked=1
for arg in "$@"; do
  [ "$arg" = "--experimental-banco" ] && blocked=0
done
if [ "$blocked" -eq 1 ]; then
  echo "BLOQUEADA: pendiente de rediseño y banco G1-G8 (ver docs/INTEGRACION_CODEX_4.md)" >&2
  exit 2
fi
# BLOQUEADA tras la revision de seguridad: solo arranca con --experimental-banco.
blocked=1
for arg in "$@"; do
  [ "$arg" = "--experimental-banco" ] && blocked=0
done
if [ "$blocked" -eq 1 ]; then
  echo "BLOQUEADA: pendiente de rediseño y banco G1-G8 (ver docs/INTEGRACION_CODEX_4.md)" >&2
  exit 2
fi
root=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
exec python3 -I -B -c '
import runpy, sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.guardia_motores", run_name="__main__", alter_sys=True)
' "$root/src" "$@"
