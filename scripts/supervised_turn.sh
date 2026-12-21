#!/bin/sh
# Ensayo H3/D6: pulso diferencial mínimo para calibrar giro, nunca automático.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.supervised_turn_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
