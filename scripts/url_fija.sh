#!/bin/sh
# URL fija del panel: http://NOMBRE.local:PUERTO/?clave=TOKEN (mDNS con avahi) + QR.
# Uso: sh scripts/url_fija.sh --confirmo [--hostname NOMBRE] [--puerto N]
#   --hostname NOMBRE  fija el nombre de la Pi con hostnamectl (minúsculas, cifras y guion; p. ej. uax-robot)
#   --puerto N         puerto del panel (por defecto PUERTO_PANEL de datos/sesion.env o 8080)
# Comprueba avahi-daemon (si no está activo, indica el comando; NO lo activa) y muestra la URL con
# la clave SOLO si la salida es una terminal (nunca a un log o pipe); con qrencode añade el QR.
# NO cambia la configuración de red (ni IP, ni wifi, ni DHCP). El token de datos/sesion.env es
# persistente: la URL no cambia entre arranques mientras no se cambie el nombre ni el token.
# Inyectables (pruebas): SUDO (sudo; vacío si ya es root), HOSTNAMECTL, SYSTEMCTL, HOSTNAME_CMD,
#   QRENCODE_CMD, SESION_ENV, URL_FIJA_FORZAR_TERMINAL=1 (solo pruebas).
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
SESION_ENV=${SESION_ENV:-$project_dir/datos/sesion.env}
HOSTNAMECTL=${HOSTNAMECTL:-hostnamectl}
SYSTEMCTL=${SYSTEMCTL:-systemctl}
HOSTNAME_CMD=${HOSTNAME_CMD:-hostname}
QRENCODE_CMD=${QRENCODE_CMD:-qrencode}
if [ -z "${SUDO+x}" ]; then
    if [ "$(id -u)" -eq 0 ]; then SUDO=""; else SUDO="sudo"; fi
fi

confirmado=0; nuevo=""; puerto=""
while [ $# -gt 0 ]; do
    case $1 in
        --confirmo) confirmado=1 ;;
        --hostname) [ $# -ge 2 ] || { echo "Falta el NOMBRE tras --hostname." >&2; exit 2; }; nuevo=$2; shift ;;
        --puerto) [ $# -ge 2 ] || { echo "Falta el número tras --puerto." >&2; exit 2; }; puerto=$2; shift ;;
        -h|--ayuda|--help) sed -n '2,12p' "$0"; exit 0 ;;
        *) echo "Argumento desconocido: $1" >&2; exit 2 ;;
    esac
    shift
done
[ "$confirmado" -eq 1 ] || { echo "Falta --confirmo (puede fijar el nombre de la Pi si usa --hostname)." >&2; exit 2; }

valor_env() { sed -n "s/^$1=//p" "$SESION_ENV" 2>/dev/null | tail -n 1 | tr -d "\"' \r"; }

if [ -n "$nuevo" ]; then
    case $nuevo in
        ''|-*|*-|*[!a-z0-9-]*) echo "Error: nombre no válido (minúsculas, cifras y guion; sin guion al principio ni al final)." >&2; exit 2 ;;
    esac
    [ "${#nuevo}" -le 31 ] || { echo "Error: nombre demasiado largo (máx. 31)." >&2; exit 2; }
fi
[ -n "$puerto" ] || puerto=$(valor_env PUERTO_PANEL)
[ -n "$puerto" ] || puerto=8080
case $puerto in ''|*[!0-9]*|??????*) echo "Error: puerto no válido." >&2; exit 2 ;; esac
{ [ "$puerto" -ge 1 ] && [ "$puerto" -le 65535 ]; } || { echo "Error: puerto fuera de rango." >&2; exit 2; }

if [ -n "$nuevo" ]; then
    # shellcheck disable=SC2086
    $SUDO "$HOSTNAMECTL" set-hostname "$nuevo" || { echo "Error: no se pudo fijar el nombre con hostnamectl." >&2; exit 1; }
    echo "Nombre de la Pi fijado a: $nuevo"
    nombre=$nuevo
else
    nombre=$("$HOSTNAME_CMD" 2>/dev/null | tr -d '[:space:]') || nombre=""
    [ -n "$nombre" ] || { echo "Error: no se pudo leer el nombre de la Pi." >&2; exit 1; }
fi

if "$SYSTEMCTL" is-active --quiet avahi-daemon 2>/dev/null; then
    echo "avahi-daemon activo: el nombre $nombre.local se anuncia en la red local."
else
    echo "AVISO: avahi-daemon NO está activo: $nombre.local no se resolverá." >&2
    echo "  Instálalo/actívalo tú: sudo apt install avahi-daemon && sudo systemctl enable --now avahi-daemon" >&2
fi

base="http://$nombre.local:$puerto/"
if [ -t 1 ] || [ "${URL_FIJA_FORZAR_TERMINAL:-0}" = 1 ]; then
    token=$(valor_env UAX_PANEL_TOKEN)
    if [ -z "$token" ]; then
        echo "Error: UAX_PANEL_TOKEN vacío en $SESION_ENV (sh scripts/preparar_sesion.sh)." >&2; exit 1
    fi
    url="$base?clave=$token"
    echo "Panel (no compartir fuera del equipo): $url"
    if command -v "$QRENCODE_CMD" >/dev/null 2>&1; then
        "$QRENCODE_CMD" -t ANSIUTF8 "$url" || true
    else
        echo "(sin qrencode: sudo apt install qrencode para ver el QR)"
    fi
    unset token url
else
    echo "Salida no interactiva: la URL con la clave no se muestra (para no dejar el token en un registro)."
    echo "Dirección sin clave: $base  (ejecuta el script en una terminal para ver la URL completa)."
fi
echo "Si el móvil no resuelve .local, usa la IP con la misma clave: http://IP:$puerto/?clave=... (ver la guía)."
