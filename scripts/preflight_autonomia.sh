#!/bin/sh
# Solo lectura: no inicia motores, servos, cámara ni Robot HAT.
set -eu
exec python3 -m robotica.preflight_autonomia "$@"
