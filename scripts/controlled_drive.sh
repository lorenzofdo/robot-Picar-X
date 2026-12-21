#!/bin/sh
# Ensayo supervisado: avance limitado, detención solicitada desde una segunda terminal.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
exec python3 -I -B -c '
import runpy
import sys
sys.path.insert(0, sys.argv.pop(1))
runpy.run_module("robotica.controlled_drive_cli", run_name="__main__", alter_sys=True)
' "$project_dir/src" "$@"
