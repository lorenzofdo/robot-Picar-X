#!/bin/sh
# Lanzador de arranque sin terminal (servicio uax-h4): lanza la misión en MODO LÍNEA y la deja
# ESPERANDO INICIO desde el panel (nada se mueve solo). Mismo comando que
# `scripts/ensayo_mision.sh --linea` real, sin la confirmación por teclado.
# Lee de datos/sesion.env SOLO estas variables, con sed y sin ejecutar el fichero:
#   SERVO_ARGS (debe incluir --servo-verificado), BOTON_ARGS, UAX_PYTHON, PUERTO_PANEL, CAMARA_ARGS,
#   BAHIA_MODO (marca|cruce), BAHIA_CONFIRMACION_S,
#   UAX_PANEL_TOKEN y UAX_API_PROVIDER/MODEL/KEY/URL. Los secretos solo se exportan a la misión;
#   nunca se imprimen. Con --api-externa si hay proveedor, modelo y clave.
# Las banderas de seguridad física (zona despejada, interruptor HAT accesible, avance supervisado) las
# pasa este lanzador, pero la confirmación humana real es la casilla obligatoria de la tarjeta REARMAR
# del panel (el supervisor queda enclavado BOOT al encender y no libera sin ella ni sin nombre).
# Registra todo en datos/ensayos/ensayo_h4auto_<fecha>.log (0600). Usa exec: el PID del
# servicio es la misión (Type=notify, watchdog) y su código de salida llega a systemd.
# Uso: sh scripts/arranque_h4.sh --confirmo     (--simular imprime el comando sin ejecutarlo ni crear logs)
# Inyectables (pruebas): SESION_ENV, MISSION_SH, CALIBRACION_JSON, REFERENCIA_DIR, MODELO_DIR,
#   ENSAYOS_DIR, DURACION_LINEA_S (3600), MISION_CONTINUA (1; 0 = misión corta sin --mision-continua), PUERTO_PANEL (si no está en sesion.env: 8080), DF_CMD (df).
# Con < 100 MiB libres no lanza la misión (DISK_FULL); con < 300 MiB avisa.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
MISSION_SH=${MISSION_SH:-$project_dir/scripts/mission.sh}
SESION_ENV=${SESION_ENV:-$project_dir/datos/sesion.env}
CALIBRACION_JSON=${CALIBRACION_JSON:-calibracion_grises.json}
REFERENCIA_DIR=${REFERENCIA_DIR:-datos/referencia_suelo}
MODELO_DIR=${MODELO_DIR:-models/actual}
ENSAYOS_DIR=${ENSAYOS_DIR:-datos/ensayos}
DURACION_LINEA_S=${DURACION_LINEA_S:-3600}
MISION_CONTINUA=${MISION_CONTINUA:-1}

confirmado=0; simular=0
for arg in "$@"; do
    case $arg in
        --confirmo) confirmado=1 ;;
        --simular) simular=1; confirmado=1 ;;
        -h|--ayuda|--help) sed -n '2,15p' "$0"; exit 0 ;;
        *) echo "Argumento desconocido: $arg" >&2; exit 2 ;;
    esac
done
[ "$confirmado" -eq 1 ] || { echo "Falta --confirmo (lanza la misión en modo línea esperando INICIO)." >&2; exit 2; }

cd "$project_dir"
# Espacio libre (df) donde se escriben fotos y evidencias: < 300 MiB avisa; < 100 MiB no lanza (DISK_FULL).
DISCO_AVISO_MIB=300
DISCO_MINIMO_MIB=100
comprobar_disco() {
    libre_kib=$(${DF_CMD:-df} -Pk "$1" 2>/dev/null | LC_ALL=C awk 'NR==2 {print $4}') || libre_kib=""
    case $libre_kib in
        ''|*[!0-9]*) echo "AVISO: no se pudo comprobar el espacio libre en $1 (df)." >&2; return 0 ;;
    esac
    libre_mib=$((libre_kib / 1024))
    if [ "$libre_mib" -lt "$DISCO_MINIMO_MIB" ]; then
        echo "Error DISK_FULL: solo quedan $libre_mib MiB libres en $1 (mínimo $DISCO_MINIMO_MIB MiB). Empaqueta las evidencias, borra capturas/ o datos/ antiguos y repite." >&2
        return 1
    fi
    if [ "$libre_mib" -lt "$DISCO_AVISO_MIB" ]; then
        echo "AVISO: quedan solo $libre_mib MiB libres en $1 (menos de $DISCO_AVISO_MIB MiB): fotos y evidencias pueden no caber." >&2
    fi
    return 0
}
[ -f "$SESION_ENV" ] || { echo "Error: falta $SESION_ENV (sh scripts/preparar_sesion.sh)." >&2; exit 1; }

# valor_env VAR: última línea activa VAR=..., sin comillas externas ni CR. No ejecuta nada.
valor_env() {
    sed -n "s/^$1=//p" "$SESION_ENV" 2>/dev/null | tail -n 1 | tr -d '\r' \
        | sed -e 's/^"\(.*\)"$/\1/' -e "s/^'\(.*\)'\$/\1/"
}

SERVO_ARGS=$(valor_env SERVO_ARGS)
BOTON_ARGS=$(valor_env BOTON_ARGS)
CAMARA_ARGS=$(valor_env CAMARA_ARGS)
BAHIA_MODO=$(valor_env BAHIA_MODO)
BAHIA_CONFIRMACION_S=$(valor_env BAHIA_CONFIRMACION_S)
UAX_PYTHON=$(valor_env UAX_PYTHON)
# «~/…» en sesion.env no lo expande nadie al leerlo con sed: se expande aquí (como haría el shell).
case ${UAX_PYTHON:-} in '~/'*) UAX_PYTHON="$HOME/${UAX_PYTHON#??}" ;; '~') UAX_PYTHON=$HOME ;; esac
puerto=$(valor_env PUERTO_PANEL)
PUERTO_PANEL=${puerto:-${PUERTO_PANEL:-8080}}
case $PUERTO_PANEL in
    ''|*[!0-9]*|??????*) echo "Error: PUERTO_PANEL no es un entero de 1 a 65535." >&2; exit 2 ;;
esac
[ "$PUERTO_PANEL" -ge 1 ] && [ "$PUERTO_PANEL" -le 65535 ] || { echo "Error: PUERTO_PANEL fuera de rango." >&2; exit 2; }

# Secretos: solo se exportan (la misión los lee del entorno). El token del servicio manda si ya existe.
token=${UAX_PANEL_TOKEN:-$(valor_env UAX_PANEL_TOKEN)}
[ -n "$token" ] || { echo "Error: UAX_PANEL_TOKEN vacío en $SESION_ENV (sh scripts/preparar_sesion.sh)." >&2; exit 1; }
UAX_PANEL_TOKEN=$token; export UAX_PANEL_TOKEN
if [ -n "$UAX_PYTHON" ]; then export UAX_PYTHON; else echo "AVISO: UAX_PYTHON vacío: la IA local no funcionará." >&2; fi
api_arg=""
api_provider=$(valor_env UAX_API_PROVIDER); api_model=$(valor_env UAX_API_MODEL); api_key=$(valor_env UAX_API_KEY)
if [ -n "$api_provider" ] && [ -n "$api_model" ] && [ -n "$api_key" ]; then
    UAX_API_PROVIDER=$api_provider; UAX_API_MODEL=$api_model; UAX_API_KEY=$api_key
    export UAX_API_PROVIDER UAX_API_MODEL UAX_API_KEY
    api_url=$(valor_env UAX_API_URL)
    if [ -n "$api_url" ]; then UAX_API_URL=$api_url; export UAX_API_URL; fi
    api_arg="--api-externa"
fi
unset token api_key

[ -f "$CALIBRACION_JSON" ] || { echo "Error: falta $CALIBRACION_JSON (sh scripts/calibrate_grayscale.sh ...)." >&2; exit 1; }
[ -n "$SERVO_ARGS" ] || { echo "Error: SERVO_ARGS vacío en $SESION_ENV: el modo línea necesita la dirección verificada." >&2; exit 1; }
verificado=0
for arg in $SERVO_ARGS; do [ "$arg" = --servo-verificado ] && verificado=1; done
[ "$verificado" -eq 1 ] || { echo "Error: falta --servo-verificado en SERVO_ARGS." >&2; exit 1; }
[ -n "$BOTON_ARGS" ] || echo "AVISO: BOTÓN USR DESACTIVADO (BOTON_ARGS vacío): sin parada por botón." >&2
bahia_args=""
case $BAHIA_MODO in
    '') ;;
    marca|cruce) bahia_args="--bahia-modo $BAHIA_MODO" ;;
    *) echo "Error: BAHIA_MODO debe ser marca o cruce." >&2; exit 2 ;;
esac
case $BAHIA_CONFIRMACION_S in
    '') ;;
    *[!0-9.]*|.|*.*.*) echo "Error: BAHIA_CONFIRMACION_S debe ser un número (p. ej. 0.1)." >&2; exit 2 ;;
    *) bahia_args="$bahia_args --bahia-confirmacion-s $BAHIA_CONFIRMACION_S" ;;
esac
referencia_arg=""
[ -f "$REFERENCIA_DIR/referencia.json" ] && referencia_arg="--referencia-suelo $REFERENCIA_DIR"
case $DURACION_LINEA_S in ''|*[!0-9]*) echo "Error: DURACION_LINEA_S inválida." >&2; exit 2 ;; esac
[ "$DURACION_LINEA_S" -le 3600 ] || { echo "Error: DURACION_LINEA_S máx. 3600 en modo línea." >&2; exit 2; }

continua_arg=""
[ "$MISION_CONTINUA" != 0 ] && continua_arg="--mision-continua"

# Los argumentos de sesion.env se separan en palabras a propósito, sin expandir comodines.
set -f
# shellcheck disable=SC2086
set -- --ultrasonido D2:D3 --modo linea $continua_arg --calibracion-grises "$CALIBRACION_JSON" --grises A0,A1,A2 \
    --duracion-s "$DURACION_LINEA_S" --exigir-estacion --linea-velocidad "${VELOCIDAD_LINEA:-0.4}" \
    --modelo-dir "$MODELO_DIR" \
    --cableado-verificado --zona-despejada-confirmada --interruptor-hat-accesible --avance-fisico-supervisado \
    $SERVO_ARGS $BOTON_ARGS $CAMARA_ARGS $bahia_args $referencia_arg $api_arg --panel-puerto "$PUERTO_PANEL"
set +f

# Antes de redirigir al log: el error DISK_FULL queda también en el journal del servicio.
comprobar_disco "$project_dir" || exit 1
if [ "$simular" -eq 1 ]; then
    printf 'sh %s' "$MISSION_SH"; printf ' %s' "$@"; printf '\n'
    exit 0
fi
umask 077
mkdir -p "$ENSAYOS_DIR"
log="$ENSAYOS_DIR/ensayo_h4auto_$(date +%Y%m%d-%H%M%S).log"
exec >> "$log" 2>&1
echo "arranque_h4: misión en modo línea, esperando INICIO ($(date '+%Y-%m-%dT%H:%M:%S%z'))"
exec sh "$MISSION_SH" "$@"
