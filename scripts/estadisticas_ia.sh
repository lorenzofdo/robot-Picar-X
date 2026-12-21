#!/bin/sh
set -eu
ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
exec python3 -I -S -B "$ROOT/src/robotica/feedback_stats.py" "$@"
