#!/bin/sh
# Simula limpieza; añadir --aplicar solo tras revisar la lista impresa.
set -eu
root=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
days=${1:-14}
apply=${2:-}
PYTHONPATH="$root/src" python3 -c '
import sys
from datetime import datetime, timezone
from pathlib import Path
from robotica.storage_guard import apply_cleanup, plan_cleanup
p=plan_cleanup(Path(sys.argv[1]), keep_days=int(sys.argv[2]), now=datetime.now(timezone.utc))
for f in p.files: print(f)
print(f"SIMULACION: {len(p.files)} ficheros, {p.bytes_reclaimed} bytes")
if sys.argv[3] == "--aplicar": print(f"APLICADOS: {apply_cleanup(p, Path(sys.argv[1]))}")
' "$root" "$days" "$apply"
