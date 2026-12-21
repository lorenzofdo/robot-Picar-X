#!/bin/sh
# Ensayo de la misión SIN ROBOT en un portátil (Windows con Git Bash, Linux o macOS).
# Lanza mission_cli --simulado: el panel y la lógica son los reales, el robot, la caja, el
# ultrasonido y la cámara son simulados (no se importa robot_hat ni se toca GPIO).
#
# Uso: sh scripts/simular_mision.sh [--linea] [args extra para mission_cli...]
#   (sin opción)  modo esperar: caja a 100 cm, estación tras 3 s ante la caja, 3 rondas, IA alterna
#   --linea       modo línea: pista simulada (recta, curva de 60 cm de radio, banda de bahía)
#   patrulla      sh scripts/simular_mision.sh --linea --patrulla 3 --patrulla-volver --rondas 1
#                 (3 bahías seguidas y vuelta a la salida; --patrulla-esperar-ack, --patrulla-min-marca-s,
#                 --patrulla-max-s; --duracion-s pasa a ser el límite de cada tramo)
#   odometría     sh scripts/simular_mision.sh --linea --patrulla 3 --odometria   (distancia/posición ESTIMADAS
#                 en cada bahía y tarjeta «Odometría» en el panel; la velocidad sale de --sim-cm-s)
#   K-turn        sh scripts/simular_mision.sh --linea -- --linea-marcha-atras
#                 (asentamiento + marcha atrás Ackermann + avance; --linea-settle-s / --linea-marcha-atras-s)
# Los args extra van al final y mandan sobre los valores de ensayo; ejemplos:
#   --sim-retirar-caja-s 5   --sim-acelerar 3   --sim-ia incidencia   --rondas 1
#   --sim-fotos DIR (subcarpetas limpio/ y residuo/ con JPEG)   --modelo-dir models/actual
# Con varias rondas hace falta teclado activo: R (robot colocado) y A (incidencia revisada)
# en ESTA terminal. En Git Bash (mintty) se usa winpty si existe (SIM_SIN_WINPTY=1 lo evita).
# Variables: UAX_PANEL_TOKEN (si falta o es corto se genera), UAX_PYTHON, PUERTO_PANEL (8080).
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)

linea=0
if [ "${1:-}" = "--linea" ]; then
    linea=1
    shift
fi

# python o python3 que funcionen de verdad (en Windows python3 puede ser un atajo vacío de la Store).
py=""
for candidate in "${UAX_PYTHON:-}" python3 python; do
    [ -n "$candidate" ] || continue
    if command -v "$candidate" >/dev/null 2>&1 \
        && "$candidate" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 11) else 1)' >/dev/null 2>&1; then
        py=$candidate
        break
    fi
done
if [ -z "$py" ]; then
    printf '%s\n' "Error: no se encontró python 3.11 o superior (probado: python3, python)." >&2
    exit 127
fi

token=${UAX_PANEL_TOKEN:-}
if [ "${#token}" -lt 16 ]; then
    token=$("$py" -c 'import secrets; print(secrets.token_urlsafe(24))' | tr -d '\r')
    printf '%s\n' "Token del panel generado para esta ejecución (UAX_PANEL_TOKEN no estaba definido o era corto)."
fi
export UAX_PANEL_TOKEN=$token
port=${PUERTO_PANEL:-8080}

# IP local: socket UDP sin enviar nada; si falla, ipconfig o hostname -I.
ip=$("$py" -c '
import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.connect(("192.0.2.1", 9))
    print(s.getsockname()[0])
except OSError:
    pass
finally:
    s.close()
' 2>/dev/null | tr -d '\r' || true)
if [ -z "$ip" ] && command -v ipconfig >/dev/null 2>&1; then
    ip=$(ipconfig 2>/dev/null | tr -d '\r' | sed -n 's/.*IPv4[^:]*: *\([0-9.]*\).*/\1/p' | head -n 1 || true)
fi
if [ -z "$ip" ] && command -v hostname >/dev/null 2>&1; then
    ip=$(hostname -I 2>/dev/null | awk '{print $1}' || true)
fi
[ -n "$ip" ] || ip=localhost

echo "SIMULACIÓN: no hay robot. El móvil debe estar en la misma wifi que este portátil."
echo "Panel (no compartir fuera del equipo): http://$ip:$port/?clave=$token"
echo "Si el móvil no conecta: permitir Python en el firewall de Windows (red privada) o usar http://localhost:$port/ en este equipo."

rondas=3
if [ ! -t 0 ]; then
    rondas=1
    echo "Aviso: la entrada no es un terminal; se usa 1 ronda (R y A necesitan teclado). Con --rondas N en los args extra se fuerza."
fi
if [ "$linea" -eq 1 ]; then
    defaults="--modo linea --duracion-s 30 --rondas $rondas --sim-ia alterna --sim-acelerar 2 --sim-caja-cm 0 --servo-verificado"
else
    defaults="--modo esperar --duracion-s 20 --estacion-por-obstaculo 3 --rondas $rondas --sim-ia alterna"
fi

export UAX_PYTHON=$py
runner=""
case $(uname -s 2>/dev/null || echo desconocido) in
    MINGW*|MSYS*)
        if [ -z "${SIM_SIN_WINPTY:-}" ] && [ -t 0 ] && command -v winpty >/dev/null 2>&1; then
            runner=winpty
        fi ;;
esac
# shellcheck disable=SC2086  # los valores de ensayo no llevan espacios
exec $runner sh "$project_dir/scripts/mission.sh" --simulado --panel-puerto "$port" $defaults "$@"
