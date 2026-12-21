#!/bin/sh
# Lanza un ensayo de la misión, guarda todo el texto en datos/ensayos/ y lo anota en datos/ensayos.csv.
# Uso: sh scripts/ensayo_mision.sh (--ensayo N | --intento N | --previo N) [--banco|--suelo|--linea] [--rondas K]
#                                  [--api] [--simulado] [--persona NOMBRE] [--notas TEXTO] [--intervenciones N]
#                                  [-- args extra para mission.sh]
# --intervenciones N añade `intervenciones=N` a las notas (lo lee tools/comparar_ensayos.py).
# Aborta si el año del sistema es anterior a 2026 (la Pi no tiene RTC): pon la hora con sudo date -s.
# --linea lanza el modo línea del reto (H4). El nombre del ensayo distingue los intentos del reto de los
# ensayos previos: --intento 1 -> intento1, --previo 2 -> previo2 (log datos/ensayos/ensayo_intento1_*.log
# y columna «ensayo» del CSV); --ensayo N usa N tal cual.
# Con --simulado la misión se lanza con --simulado (ensayo de la guía en el portátil, sin robot).
# Lee datos/sesion.env (UAX_PANEL_TOKEN, UAX_PYTHON, SERVO_ARGS, BOTON_ARGS, BAHIA_MODO, BAHIA_CONFIRMACION_S, UAX_API_*).
# Ctrl+C detiene la misión; el log no se pierde (tee -i) y el ensayo se anota igualmente.
# Antes de lanzar exige escribir `s` en la terminal tras una lista de comprobación de seguridad.
# Variables inyectables (pruebas): DATE_CMD, MISSION_SH, RESUMEN_PY, PYTHON_BIN, SESION_ENV, HOSTNAME_CMD,
# DURACION_LINEA_S (3600; tope 3600 en modo línea), MODELO_DIR (models/actual), PUERTO_PANEL (8080),
# ENTRADA_CONFIRMACION (fichero del que se lee la confirmación; por defecto /dev/tty), SYSTEMCTL_CMD (systemctl),
# DF_CMD (df). No lanza si el servicio uax-h4 está activo ni si quedan < 100 MiB libres (DISK_FULL).
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
MISSION_SH=${MISSION_SH:-$project_dir/scripts/mission.sh}
RESUMEN_PY=${RESUMEN_PY:-$project_dir/tools/resumen_ensayos.py}
PYTHON_BIN=${PYTHON_BIN:-python3}
DATE_CMD=${DATE_CMD:-date}
ANIO_MINIMO=2026
SESION_ENV=${SESION_ENV:-$project_dir/datos/sesion.env}
HOSTNAME_CMD=${HOSTNAME_CMD:-hostname}
PUERTO_PANEL=${PUERTO_PANEL:-8080}
ENTRADA_CONFIRMACION=${ENTRADA_CONFIRMACION:-/dev/tty}
# Modo línea: 60 s = MAX_DURATION_LINE_S (incluye esperas ante el bloque y ralentización en curva).
DURACION_LINEA_S=${DURACION_LINEA_S:-3600}
MODELO_DIR=${MODELO_DIR:-models/actual}

uso() {
    cat <<'EOF'
Uso: sh scripts/ensayo_mision.sh (--ensayo N | --intento N | --previo N) [--banco|--suelo|--linea] [--rondas K]
                                 [--api] [--simulado] [--persona NOMBRE] [--notas TEXTO] [--intervenciones N]
                                 [-- args extra para mission.sh]
  --intervenciones N  número de intervenciones humanas en el intento: añade «intervenciones=N» a las notas
  --banco   ruedas elevadas, caja a ~75 cm, 8 s, sin estación (por defecto)
  --suelo   salida a 100 cm de la caja con pared detrás, 20 s, estación de 3 s ante la caja
  --linea   modo línea del reto (H4): sigue la línea con los grises, hasta 3600 s (DURACION_LINEA_S), exige llegar a la bahía.
            Misión continua por defecto (--mision-continua: solo termina con TERMINAR o Ctrl+C; el panel puede
            CONTINUAR, REINICIAR y cambiar MODO y VELOCIDAD); MISION_CONTINUA=0 la desactiva (con --rondas K>1 tampoco)
            Necesita calibracion_grises.json y SERVO_ARGS en datos/sesion.env
            Bahía: BAHIA_MODO=marca|cruce y BAHIA_CONFIRMACION_S=0.1 en datos/sesion.env (o -- --bahia-modo cruce)
  --intento N  intento del reto: el ensayo se llama intentoN (log ensayo_intentoN_*.log)
  --previo N   ensayo previo al reto: se llama previoN (log ensayo_previoN_*.log)
  --ensayo N   nombre libre (letras, cifras, - y _), sin prefijo
  --api     añade --api-externa (necesita UAX_API_* en datos/sesion.env). Con --linea va SIEMPRE activa
            (también si se escribe --api tras --); --sin-api la quita. Antes de lanzar se comprueba que responde.
  Si la misión se cae (error interno, no TERMINAR ni Ctrl+C) se relanza sola: pulsa INICIO/REARMAR en el panel.
  --simulado  ensaya la guía en el portátil SIN robot: lanza la misión con --simulado (mundo
            simulado; no pasa --ultrasonido, SERVO_ARGS, BOTON_ARGS ni las confirmaciones
            físicas de hardware). Mantiene la lista de comprobación y la confirmación «s»;
            las notas del ensayo se marcan con [SIMULADO]
  --sin-supervisor-confirmado  imprescindible para pasar --sin-supervisor-autorizado-por en los args extra
  -- --panel-puerto N  puerto para la misión, el enlace y el QR; prevalece sobre PUERTO_PANEL
EOF
}

ensayo=""; intervenciones=""; con_interv=0; tipo=banco; rondas=""; api=""; simulado=0; sin_supervisor=0; persona=${USER:-}; notas=""
while [ $# -gt 0 ]; do
    case $1 in
        --ensayo|--intento|--previo|--rondas|--persona|--notas|--intervenciones)
            [ $# -ge 2 ] || { echo "Falta el valor tras $1." >&2; exit 2; }
            case $1 in
                --ensayo) ensayo=$2 ;;
                --intento) case $2 in intento*) ensayo=$2 ;; *) ensayo="intento$2" ;; esac ;;
                --previo) case $2 in previo*) ensayo=$2 ;; *) ensayo="previo$2" ;; esac ;;
                --rondas) rondas=$2 ;;
                --persona) persona=$2 ;; --notas) notas=$2 ;; --intervenciones) intervenciones=$2; con_interv=1 ;;
            esac
            shift 2 ;;
        --banco) tipo=banco; shift ;;
        --suelo) tipo=suelo; shift ;;
        --linea) tipo=linea; shift ;;
        --api) api=1; shift ;;
        --sin-api) api=0; shift ;;
        --simulado) simulado=1; shift ;;
        --sin-supervisor-confirmado) sin_supervisor=1; shift ;;
        -h|--help) uso; exit 0 ;;
        --) shift; break ;;
        *) echo "Opción desconocida: $1 (use --help)." >&2; exit 2 ;;
    esac
done

case $ensayo in
    ''|intento|previo|*[!A-Za-z0-9_-]*)
        echo "Error: --ensayo N, --intento N o --previo N es obligatorio (letras, cifras, - y _)." >&2; exit 2 ;;
esac
case $rondas in
    '') ;;
    *[!0-9]*|0) echo "Error: --rondas debe ser un entero positivo." >&2; exit 2 ;;
esac
if [ "$con_interv" -eq 1 ]; then
    case $intervenciones in
        ''|*[!0-9]*) echo "Error: --intervenciones debe ser un entero >= 0." >&2; exit 2 ;;
    esac
    notas="${notas:+$notas; }intervenciones=$intervenciones"
fi
anio=$($DATE_CMD +%Y 2>/dev/null || echo 0)
case $anio in ''|*[!0-9]*) anio=0 ;; esac
if [ "$anio" -lt "$ANIO_MINIMO" ]; then
    echo "Error: el año del sistema es $anio (anterior a $ANIO_MINIMO): la Pi no tiene RTC y la hora es falsa." >&2
    echo "Pon la hora y repite: sudo date -s 'AAAA-MM-DD HH:MM:SS'  (o sh scripts/preparar_sesion.sh)" >&2
    exit 1
fi
[ -n "$persona" ] || { echo "Error: indica --persona NOMBRE." >&2; exit 2; }
# --api escrito tras -- (error de ayer): se recoge aquí en vez de pasarlo a la misión.
for arg in "$@"; do
    shift
    case $arg in
        --api) [ "$api" = 0 ] || api=1 ;;
        --sin-api) api=0 ;;
        *) set -- "$@" "$arg" ;;
    esac
done
# En modo línea (H4) la API va siempre salvo --sin-api.
if [ -z "$api" ]; then
    if [ "$tipo" = linea ] && [ "$simulado" -ne 1 ]; then api=1; else api=0; fi
fi
fallo_local=0
for extra in "$@"; do
    case "$extra" in --api-fallo-forzado|--api-fallo-forzado=*) fallo_local=1 ;; esac
    # argparse también acepta prefijos inequívocos y --opcion=valor.
    case "${extra%%=*}" in --sin-s*) ;; *) continue ;; esac
    if [ "$sin_supervisor" -ne 1 ]; then
        echo "Error: --sin-supervisor-autorizado-por está rechazado en los args extra." >&2
        echo "Si de verdad hay autorización expresa, añade también --sin-supervisor-confirmado." >&2
        exit 2
    fi
done

cd "$project_dir"
# uax-h4 (misión lanzada al arrancar) ya ocupa el robot y el puerto del panel: no se lanza otra encima.
if [ "$(${SYSTEMCTL_CMD:-systemctl} is-active uax-h4.service 2>/dev/null || true)" = active ]; then
    echo "Error: el servicio uax-h4 está ACTIVO (misión de arranque automático): ya controla el robot y el panel." >&2
    echo "Para trabajar desde la terminal páralo y deshabilítalo: sudo systemctl disable --now uax-h4" >&2
    echo "(compruébalo con: systemctl is-active uax-h4  -> debe decir inactive). No se ha lanzado nada." >&2
    exit 1
fi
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
comprobar_disco "$project_dir" || exit 1
if [ ! -f "$SESION_ENV" ]; then
    echo "Error: falta $SESION_ENV. Ejecuta antes: sh scripts/preparar_sesion.sh" >&2
    exit 1
fi
set -a
# shellcheck disable=SC1090
. "$SESION_ENV"
set +a
# Reconstruye los argumentos ajenos al puerto sin perder espacios ni expandir comodines.
# El puerto se pasa una sola vez a la misión y se usa también en la URL y el QR.
puerto_pendiente=0
puerto_explicito=0
for arg in "$@"; do
    shift
    if [ "$puerto_pendiente" -eq 1 ]; then
        PUERTO_PANEL=$arg
        puerto_pendiente=0
        continue
    fi
    case "${arg%%=*}" in
        --panel-puerto)
            if [ "$puerto_explicito" -eq 1 ]; then
                echo "Error: indica --panel-puerto una sola vez." >&2; exit 2
            fi
            puerto_explicito=1
            case "$arg" in
                *=*) PUERTO_PANEL=${arg#*=} ;;
                *) puerto_pendiente=1 ;;
            esac ;;
        --panel-p|--panel-pu|--panel-pue|--panel-puer|--panel-puert)
            echo "Error: usa el nombre completo --panel-puerto." >&2; exit 2 ;;
        *) set -- "$@" "$arg" ;;
    esac
done
if [ "$puerto_pendiente" -eq 1 ]; then
    echo "Error: falta el número tras --panel-puerto." >&2; exit 2
fi
case "$PUERTO_PANEL" in
    ''|*[!0-9]*) echo "Error: el puerto del panel debe ser un entero de 1 a 65535." >&2; exit 2 ;;
esac
PUERTO_PANEL=$(printf '%s\n' "$PUERTO_PANEL" | sed 's/^0*//')
if [ -z "$PUERTO_PANEL" ] || [ "${#PUERTO_PANEL}" -gt 5 ] || [ "$PUERTO_PANEL" -gt 65535 ]; then
    echo "Error: el puerto del panel debe ser un entero de 1 a 65535." >&2; exit 2
fi
if [ -z "${UAX_PANEL_TOKEN:-}" ]; then
    echo "Error: UAX_PANEL_TOKEN vacío en $SESION_ENV. Ejecuta: sh scripts/preparar_sesion.sh" >&2
    exit 1
fi
# La IA local solo funciona con el python del venv: se exporta para la misión y sus hijos.
if [ -n "${UAX_PYTHON:-}" ]; then
    export UAX_PYTHON
else
    echo "AVISO: UAX_PYTHON vacío en $SESION_ENV: la IA local no funcionará (pon UAX_PYTHON=~/uax-venv/bin/python)." >&2
fi
CALIBRACION_JSON=${CALIBRACION_JSON:-calibracion_grises.json}
if [ "$tipo" = linea ] && [ "$simulado" -ne 1 ]; then
    if [ ! -f "$CALIBRACION_JSON" ]; then
        echo "Error: falta $CALIBRACION_JSON. Calibra primero: sh scripts/calibrate_grayscale.sh … --sobrescribir (con --con-marca si BAHIA_MODO=marca)" >&2
        exit 1
    fi
    if [ -z "${SERVO_ARGS:-}" ]; then
        echo "Error: SERVO_ARGS vacío en $SESION_ENV: el modo línea necesita la dirección verificada en banco (--servo-direccion...)." >&2
        exit 1
    fi
    verificado=0
    for arg in $SERVO_ARGS "$@"; do
        if [ "$arg" = --servo-verificado ]; then verificado=1; fi
    done
    if [ "$verificado" -ne 1 ]; then
        echo "Error: falta --servo-verificado. Verifica la dirección en banco antes de declararlo en SERVO_ARGS." >&2
        exit 1
    fi
fi
if [ "$simulado" -ne 1 ] && [ -z "${BOTON_ARGS:-}" ]; then
    echo "AVISO: BOTÓN USR DESACTIVADO (BOTON_ARGS vacío en datos/sesion.env): sin parada por botón." >&2
fi
if [ "$api" -eq 1 ] && [ "$fallo_local" -eq 0 ]; then
    faltan=""
    for var in UAX_API_PROVIDER UAX_API_MODEL UAX_API_KEY; do
        eval "valor=\${$var:-}"
        [ -n "$valor" ] || faltan="$faltan $var"
    done
    if [ -n "$faltan" ]; then
        echo "Error: --api necesita en $SESION_ENV estas variables, que están vacías o sin definir:$faltan" >&2
        echo "Ponlas con: nano datos/sesion.env (quita el # de las líneas UAX_API_*, rellénalas, guarda con Ctrl+O y sal con Ctrl+X)." >&2
        echo "Ejemplo: UAX_API_PROVIDER=openai, UAX_API_MODEL=gemini-3.5-flash-lite, UAX_API_KEY=<tu clave>." >&2
        exit 1
    fi
    if [ "${UAX_API_PROVIDER}" = openai ] && [ -z "${UAX_API_URL:-}" ]; then
        case ${UAX_API_MODEL} in
            gemini*|models/gemini*)
                # Modelo Gemini sin URL: iría a OpenAI y fallaría. Se pone la de Gemini.
                UAX_API_URL=https://generativelanguage.googleapis.com/v1beta/openai; export UAX_API_URL
                echo "API: modelo Gemini sin UAX_API_URL; uso $UAX_API_URL" >&2 ;;
            *) echo "AVISO: UAX_API_URL vacío con UAX_API_PROVIDER=openai: se usará la URL de OpenAI." >&2 ;;
        esac
    fi
    # Comprobación real (lista los modelos; no imprime la clave). Si falla, aviso bien visible.
    if [ "$simulado" -ne 1 ] && [ "${API_PREFLIGHT:-1}" != 0 ]; then
        echo "Comprobando la API (hasta 20 s)..." >&2
        if PYTHONPATH="$project_dir/src" timeout 20 "${UAX_PYTHON:-$PYTHON_BIN}" -m robotica.external_client \
            --listar-modelos >/dev/null 2>&1; then
            echo "API: OK (responde)." >&2
        else
            echo "######################################################################" >&2
            echo "# LA API NO RESPONDE. Revisa la wifi/Internet y UAX_API_* en         #" >&2
            echo "# datos/sesion.env; prueba: sh scripts/prueba_api.sh                  #" >&2
            echo "# Si sigues, la misión arranca y reintenta la API en cada bahía.      #" >&2
            echo "######################################################################" >&2
        fi
    fi
fi

if [ "$sin_supervisor" -eq 1 ]; then
    echo "######################################################################"
    echo "# ATENCIÓN: MODO SIN SUPERVISOR (--sin-supervisor-confirmado).       #"
    echo "# Solo con autorización expresa; el robot se mueve sin vigilancia.   #"
    echo "######################################################################"
fi
if [ "$simulado" -eq 1 ]; then
    echo "LISTA DE COMPROBACIÓN DE SIMULACIÓN (no hay robot: no se mueve nada):"
    echo "  [ ] SIMULACIÓN: se ensaya la lógica y el flujo en este portátil, no el robot."
    echo "  [ ] Panel abierto en el navegador con la clave; INICIO cuando lo pida la guía."
else
    echo "LISTA DE COMPROBACIÓN DE SEGURIDAD (antes de mover el robot):"
    echo "  [ ] Zona despejada, sin personas delante del robot."
    echo "  [ ] Mano en el interruptor de la HAT (parada de emergencia a mano)."
    if [ "$tipo" = linea ]; then
        echo "  [ ] LÍNEA: pista despejada, bloque en la pista, bahía marcada, sin personas en la pista."
    elif [ "$tipo" = suelo ]; then
        echo "  [ ] SUELO: robot en la marca de salida a 100 cm de la caja, con pared detrás de la caja."
    else
        echo "  [ ] BANCO: ruedas ELEVADAS (que no toquen la mesa), caja a ~75 cm del sensor."
    fi
fi
if [ -n "$rondas" ] && [ "$rondas" -gt 1 ]; then
    echo "Tras cada ronda: coloca el robot en la salida y pulsa R en ESTA terminal; después INICIO en el móvil."
fi
printf 'Escribe s para confirmar y lanzar la misión (cualquier otra cosa aborta): '
resp=""
if ! ( : < "$ENTRADA_CONFIRMACION" ) 2>/dev/null; then
    echo >&2
    echo "Abortado: no hay terminal interactiva ($ENTRADA_CONFIRMACION no se puede leer): ejecuta por SSH en una terminal normal. No se ha lanzado nada." >&2
    exit 2
fi
{ read -r resp; } 2>/dev/null < "$ENTRADA_CONFIRMACION" || resp=""
if [ "$resp" != s ]; then
    echo >&2
    echo "Abortado: no se confirmó la lista de comprobación. No se ha lanzado nada." >&2
    exit 2
fi
ip=$($HOSTNAME_CMD -I 2>/dev/null | awk '{print $1}' || true)
if [ -n "$ip" ]; then
    echo "Panel (no compartir fuera del equipo): http://$ip:$PUERTO_PANEL/?clave=$UAX_PANEL_TOKEN"
    # QR para el móvil (solo en terminal: así el token no queda en registros).
    # El enlace se puede conservar mientras coincidan IP, puerto y token.
    if [ -t 1 ] && command -v "${QRENCODE_CMD:-qrencode}" >/dev/null 2>&1; then
        "${QRENCODE_CMD:-qrencode}" -t ANSIUTF8 "http://$ip:$PUERTO_PANEL/?clave=$UAX_PANEL_TOKEN" || true
    fi
    echo "Si se corta la wifi: el robot para. Al volver, la misma pestaña se reconecta sola; pulsad REANUDAR."
else
    echo "Panel: sin IP detectada (hostname -I vacío)."
fi

mkdir -p datos/ensayos
log="datos/ensayos/ensayo_${ensayo}_$(date +%Y%m%d-%H%M%S).log"
estado="$log.estado"
echo "Log: $log"

# Ctrl+C llega a la misión (que se detiene) pero no a este script ni a tee -i.
trap ':' INT
api_arg=""
velocidad_arg=""
[ "$api" -eq 1 ] && api_arg="--api-externa"
case $tipo in
    linea) duracion="--duracion-s $DURACION_LINEA_S --exigir-estacion"; sim_caja=0
           velocidad_arg="--linea-velocidad ${VELOCIDAD_LINEA:-0.4}" ;;
    suelo) duracion="--duracion-s 20 --estacion-por-obstaculo 3"; sim_caja=100
           velocidad_arg="--velocidad ${VELOCIDAD:-0.6}" ;;
    *) duracion="--duracion-s 8"; sim_caja=75 ;;
esac
if [ "$tipo" = linea ]; then
    modo_args="--modo linea"
    linea_hw="--calibracion-grises $CALIBRACION_JSON --grises A0,A1,A2"
    servo_ok="--servo-verificado"
    # Misión continua por defecto en modo línea; MISION_CONTINUA=0 (o varias rondas) vuelve a la misión corta.
    if [ "${MISION_CONTINUA:-1}" != 0 ] && [ "${rondas:-1}" = 1 ]; then modo_args="$modo_args --mision-continua"; fi
    # Modo RAMPA siempre en el panel (subida confirmada con «ES UNA RAMPA: SUBIR»); RAMPA_POTENCIA 0.40-0.70.
    if [ "$simulado" -ne 1 ]; then
        modo_args="$modo_args --rampa-probada-en-banco --rampa-potencia ${RAMPA_POTENCIA:-0.60}"
        # Batería baja: el panel avisa pero no impide INICIO/CONTINUAR en la prueba (BATERIA_BLOQUEA=1 lo impide).
        [ "${BATERIA_BLOQUEA:-0}" = 1 ] || modo_args="$modo_args --permitir-bateria-baja"
        # Cámara centrada al frente al arrancar (parado, sin armar); CAMARA_FRENTE=0 la deja donde esté.
        # CAMARA_P0 / CAMARA_P2: ángulo de cada servo de la cámara (0 = centro; medido en la Pi).
        [ "${CAMARA_FRENTE:-1}" = 0 ] || modo_args="$modo_args --camara-frente --camara-frente-p0 ${CAMARA_P0:-0} --camara-frente-p2 ${CAMARA_P2:--30}"
    fi
    # Fotos hechas sin wifi: la API las reintenta cada 15 s durante 30 min (veredicto al volver la wifi).
    [ "$api" -eq 1 ] && modo_args="$modo_args --api-reintentos-min ${API_REINTENTOS_MIN:-30}"
else
    modo_args="--modo esperar"; linea_hw=""; servo_ok=""
fi
[ "$simulado" -eq 1 ] && notas="[SIMULADO] $notas"
# Bahía: BAHIA_MODO (marca|cruce) y BAHIA_CONFIRMACION_S (0,05-1) de datos/sesion.env; los args tras --
# mandan sobre ellos. Vacíos: la misión usa sus valores por defecto (marca, 0,3 s).
bahia_args=""
if [ "$tipo" = linea ]; then
    case ${BAHIA_MODO:-} in
        '') ;;
        marca|cruce) bahia_args="--bahia-modo $BAHIA_MODO" ;;
        *) echo "Error: BAHIA_MODO debe ser marca o cruce (está «$BAHIA_MODO»)." >&2; exit 2 ;;
    esac
    case ${BAHIA_CONFIRMACION_S:-} in
        '') ;;
        *[!0-9.]*|.|*.*.*) echo "Error: BAHIA_CONFIRMACION_S debe ser un número (p. ej. 0.1)." >&2; exit 2 ;;
        *) bahia_args="$bahia_args --bahia-confirmacion-s $BAHIA_CONFIRMACION_S" ;;
    esac
    [ -n "$bahia_args" ] && echo "Bahía:$bahia_args (de $SESION_ENV)" >&2
fi
# Relanzamientos automáticos si la misión se cae sola (no TERMINAR, no Ctrl+C).
RELANZAR_MAX=${RELANZAR_MAX:-20}
relanzados=0
while :; do
# SERVO_ARGS, BOTON_ARGS, $bahia_args, $duracion y $velocidad_arg se separan en palabras a propósito.
# shellcheck disable=SC2086
{
    if [ "$simulado" -eq 1 ]; then
        # Sin hardware: ni ultrasonido, ni servo, ni botón, ni confirmaciones físicas.
        sh "$MISSION_SH" --simulado $modo_args $servo_ok $duracion $velocidad_arg --sim-caja-cm "$sim_caja" \
            ${rondas:+--rondas "$rondas"} $api_arg $bahia_args "$@" --panel-puerto "$PUERTO_PANEL" \
            && echo 0 > "$estado" || echo $? > "$estado"
    else
        sh "$MISSION_SH" --ultrasonido D2:D3 $modo_args $linea_hw $duracion $velocidad_arg --modelo-dir "$MODELO_DIR" \
            --cableado-verificado --zona-despejada-confirmada --interruptor-hat-accesible \
            --avance-fisico-supervisado ${SERVO_ARGS:-} ${BOTON_ARGS:-} \
            ${rondas:+--rondas "$rondas"} $api_arg $bahia_args "$@" --panel-puerto "$PUERTO_PANEL" \
            && echo 0 > "$estado" || echo $? > "$estado"
    fi
} 2>&1 | tee -i -a "$log"
# Sin fichero de estado el grupo murió por SIGINT (Ctrl+C): se trata como interrumpido.
if [ -f "$estado" ]; then
    codigo=$(cat "$estado" 2>/dev/null || echo 1)
    rm -f "$estado"
    interrumpido=0
else
    codigo=130
    interrumpido=1
fi
# 0 = TERMINAR/parada limpia; 2 = argumentos mal (relanzar no sirve); 130 = Ctrl+C.
if [ "$interrumpido" -eq 1 ] || [ "$codigo" -eq 0 ] || [ "$codigo" -eq 2 ] || [ "$codigo" -eq 130 ] \
    || [ "$tipo" != linea ] || [ "$simulado" -eq 1 ] || [ "$relanzados" -ge "$RELANZAR_MAX" ]; then
    break
fi
relanzados=$((relanzados + 1))
echo "######################################################################"
echo "# La misión se cayó (código $codigo). Relanzo en 3 s ($relanzados/$RELANZAR_MAX)."
echo "# En el panel: REARMAR si lo pide y luego INICIO. Ctrl+C para salir."
echo "# Si no sale REARMAR: sudo env UAX_RUN_GROUP=admin /usr/local/lib/uax-robot/uax-supervisor.sh --rearmar --confirmado-por $persona"
echo "######################################################################"
sleep 3 || break
done
trap - INT
if [ "$interrumpido" -eq 1 ]; then
    echo "Misión detenida con Ctrl+C: el log y la fila del ensayo se han guardado."
else
    echo "La misión terminó con código $codigo."
fi

diagnosticar_log() {
    if ! grep -q '"tool": *"mission"' "$log" 2>/dev/null; then
        echo "La misión no dejó resumen: revisa el log $log (últimas 15 líneas:)" >&2
        tail -n 15 "$log" >&2 || true
    fi
    if grep -q 'RONDAS_REQUIRE_KEYBOARD' "$log" 2>/dev/null; then
        echo "EXPLICACIÓN: con varias rondas la misión necesita leer R del teclado. Ejecuta el ensayo por SSH en una terminal normal, no con pipe ni redirección de entrada." >&2
    fi
    if grep -q 'Address already in use\|PANEL_PORT_IN_USE' "$log" 2>/dev/null; then
        echo "EXPLICACIÓN: el puerto del panel ($PUERTO_PANEL) está ocupado. Cierra la misión anterior desde su terminal y repite." >&2
    fi
    if grep -q 'LOCAL_MODEL_NOT_LOADABLE' "$log" 2>/dev/null; then
        echo "EXPLICACIÓN: no se pudo cargar el modelo local. Repite los pasos 3.2-3.4 de la guía (venv y modelo) y comprueba UAX_PYTHON en datos/sesion.env." >&2
    fi
    if grep -q 'SUPERVISOR_NOT_READY' "$log" 2>/dev/null; then
        echo "EXPLICACIÓN: el supervisor no está listo. Ejecuta sh scripts/preparar_sesion.sh y rearma si hay stop.latch." >&2
    fi
}
diagnosticar_log

if "$PYTHON_BIN" "$RESUMEN_PY" anotar --log "$log" --ensayo "$ensayo" --tipo "$tipo" \
    --persona="$persona" --notas="$notas"; then
    echo "Anotado en datos/ensayos.csv."
else
    echo "AVISO: no se pudo anotar el ensayo; el log sigue en $log." >&2
fi
if [ "$simulado" -eq 1 ]; then
    echo "Ensayo SIMULADO: no hay robot, así que no hay distancia de parada que medir."
    exit "$codigo"
fi
cat <<EOF

Ahora mide con cinta la distancia entre el robot YA PARADO y la caja y anótala:
  sh scripts/mediciones.sh anotar --ensayo distancia_parada --valor <cm> --persona "$persona"
EOF
exit "$codigo"
