#!/bin/sh
# Chequeo previo a la sesión con el robot. No mueve motores.
# Uso: sh scripts/preparar_sesion.sh [--persona NOMBRE] [--sin-red]
# --sin-red: clase sin Internet; git fetch y la API pasan de FALLO a AVISO.
# Los pasos que necesitan sudo preguntan antes [s/N].
# Variables inyectables (pruebas): SUDO, GIT_CMD, TIMEDATECTL_CMD, SYSTEMCTL_CMD, PINCTRL_CMD,
# VCGENCMD_CMD, HOSTNAME_CMD, QRENCODE_CMD, SENSORS_SH, EXTERNAL_SH, SHA256_CMD, SESION_ENV, BATTERY_PY, DF_CMD,
# SESION_ENV_EXAMPLE, RUN_DIR, DATE_CMD, STAT_CMD, SUPERVISOR_LIB_DIR, SUPERVISOR_DEPLOY_DIR, SUPERVISOR_SH, VENV_PY, MODEL_FILE, NTP_ESPERA_S, CALIBRACION_JSON, PYTHON_BIN.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)

SUDO=${SUDO:-sudo}
GIT_CMD=${GIT_CMD:-git}
TIMEDATECTL_CMD=${TIMEDATECTL_CMD:-timedatectl}
SYSTEMCTL_CMD=${SYSTEMCTL_CMD:-systemctl}
PINCTRL_CMD=${PINCTRL_CMD:-pinctrl}
VCGENCMD_CMD=${VCGENCMD_CMD:-vcgencmd}
HOSTNAME_CMD=${HOSTNAME_CMD:-hostname}
QRENCODE_CMD=${QRENCODE_CMD:-qrencode}
SHA256_CMD=${SHA256_CMD:-sha256sum}
SENSORS_SH=${SENSORS_SH:-$project_dir/scripts/read_sensors.sh}
EXTERNAL_SH=${EXTERNAL_SH:-$project_dir/scripts/external_report.sh}
SESION_ENV=${SESION_ENV:-$project_dir/datos/sesion.env}
SESION_ENV_EXAMPLE=${SESION_ENV_EXAMPLE:-$project_dir/sesion.env.example}
RUN_DIR=${RUN_DIR:-/run/uax-robot}
SUPERVISOR_SH=${SUPERVISOR_SH:-/usr/local/lib/uax-robot/uax-supervisor.sh}
VENV_PY=${VENV_PY:-$HOME/uax-venv/bin/python}
MODEL_FILE=${MODEL_FILE:-$project_dir/models/actual/model.tflite}
MODEL_SHA=1540eb0eaacf03c9d12eafe3f336b4556c78487c80a26cdd37528454964369d9
PUERTO_PANEL=${PUERTO_PANEL:-8080}
NTP_ESPERA_S=${NTP_ESPERA_S:-8}
CALIBRACION_JSON=${CALIBRACION_JSON:-$project_dir/calibracion_grises.json}
PYTHON_BIN=${PYTHON_BIN:-python3}
DATE_CMD=${DATE_CMD:-date}
STAT_CMD=${STAT_CMD:-stat}
SUPERVISOR_LIB_DIR=${SUPERVISOR_LIB_DIR:-/usr/local/lib/uax-robot}
SUPERVISOR_DEPLOY_DIR=${SUPERVISOR_DEPLOY_DIR:-$project_dir/deploy/supervisor}
ANIO_MINIMO=2026

persona=""; sin_red=0
while [ $# -gt 0 ]; do
    case $1 in
        --persona)
            [ $# -ge 2 ] || { echo "Falta el NOMBRE tras --persona." >&2; exit 2; }
            persona=$2; shift 2 ;;
        --sin-red) sin_red=1; shift ;;
        -h|--help)
            echo "Uso: sh scripts/preparar_sesion.sh [--persona NOMBRE] [--sin-red]"
            echo "--sin-red: sin Internet (clase): git fetch y la API pasan a AVISO."
            echo "Chequeo integral previo a la sesión (sin mover motores)."
            exit 0 ;;
        *) echo "Opción desconocida: $1 (use --help)." >&2; exit 2 ;;
    esac
done

n_ok=0; n_mal=0; n_aviso=0
ok()    { n_ok=$((n_ok + 1)); printf '  ✔ %s\n' "$1"; }
mal()   { n_mal=$((n_mal + 1)); printf '  ✘ %s\n' "$1"; }
aviso() { n_aviso=$((n_aviso + 1)); printf '  ! %s\n' "$1"; }
titulo() { printf '\n[%s]\n' "$1"; }
tiene() { command -v "$1" >/dev/null 2>&1; }

# Pregunta [s/N]; sin respuesta (EOF) cuenta como no.
preguntar() {
    printf '  %s [s/N] ' "$1"
    resp=""
    read -r resp || resp=""
    case $resp in s|S|si|SI|Si|sí|Sí) return 0 ;; *) return 1 ;; esac
}

# Primera palabra del comando inyectable (p. ej. SUDO="env -i"): se usa sin comillas a propósito.
valor_env() { sed -n "s/^$1=//p" "$SESION_ENV" 2>/dev/null | tail -n 1 | tr -d "\"' "; }

poner_env() { # clave valor: reemplaza la línea activa o la añade
    tmp="$SESION_ENV.tmp.$$"
    if grep -q "^$1=" "$SESION_ENV"; then
        sed "s|^$1=.*|$1=$2|" "$SESION_ENV" > "$tmp"
    else
        cat "$SESION_ENV" > "$tmp"; printf '%s=%s\n' "$1" "$2" >> "$tmp"
    fi
    chmod 600 "$tmp"; mv "$tmp" "$SESION_ENV"
}

printf 'Preparación de sesión del robot%s\n' "${persona:+ (persona: $persona)}"

# ---- config
umask 077
mkdir -p "$(dirname "$SESION_ENV")"
if [ ! -f "$SESION_ENV" ]; then
    if [ -f "$SESION_ENV_EXAMPLE" ]; then
        cp "$SESION_ENV_EXAMPLE" "$SESION_ENV"
        echo "Creado $SESION_ENV desde sesion.env.example."
    else
        echo "No existe $SESION_ENV_EXAMPLE; no se puede crear $SESION_ENV." >&2
        exit 1
    fi
fi
chmod 600 "$SESION_ENV"

# Hora a mano: la Pi no tiene RTC y en clase puede no haber NTP; la API (TLS) y los registros dependen de la hora.
# Devuelve 0 si la puso, 1 si no.
poner_hora_a_mano() {
    echo "     Sin RTC ni NTP la hora puede ser falsa (registros mal fechados; la API TLS falla con certificados 'aún no válidos')."
    preguntar "¿Poner la hora a mano (sudo date -s)?" || return 1
    hoy=$($DATE_CMD +%Y-%m-%d)
    printf '     Hora actual (HH:MM): '; hora=""; read -r hora || hora=""
    case $hora in
        [0-1][0-9]:[0-5][0-9]|2[0-3]:[0-5][0-9]) ;;
        *) aviso "Hora no válida ('$hora'): no se cambia nada"; return 1 ;;
    esac
    printf '     Fecha de hoy (AAAA-MM-DD, Enter = %s): ' "$hoy"; fecha_man=""; read -r fecha_man || fecha_man=""
    fecha_man=${fecha_man:-$hoy}
    case $fecha_man in
        [0-9][0-9][0-9][0-9]-[01][0-9]-[0-3][0-9]) ;;
        *) aviso "Fecha no válida ('$fecha_man'): no se cambia nada"; return 1 ;;
    esac
    # Se desactiva NTP para que no pise la hora puesta (si falla no importa: puede no haber timedatectl).
    $SUDO $TIMEDATECTL_CMD set-ntp false >/dev/null 2>&1 || true
    if $SUDO $DATE_CMD -s "$fecha_man $hora:00" >/dev/null; then
        ok "Hora puesta a mano: $fecha_man $hora"
        return 0
    fi
    mal "No se pudo poner la hora a mano (sudo date -s \"$fecha_man $hora:00\")"
    return 1
}

# (a) reloj
titulo "a) Fecha y hora"
printf '  Ahora: %s
' "$($DATE_CMD '+%Y-%m-%d %H:%M:%S %Z')"
sync=desconocido
if tiene "${TIMEDATECTL_CMD%% *}"; then
    sync=$($TIMEDATECTL_CMD show -p NTPSynchronized --value 2>/dev/null || echo desconocido)
fi
if [ "$sync" = yes ]; then
    ok "Reloj sincronizado (NTP)"
else
    aviso "Reloj NO sincronizado por NTP (NTPSynchronized=$sync): los registros podrían salir con fecha falsa"
    poner_hora_a_mano || true
fi
anio=$($DATE_CMD +%Y 2>/dev/null || echo 0)
case $anio in
    ''|*[!0-9]*) anio=0 ;;
esac
if [ "$anio" -lt "$ANIO_MINIMO" ]; then
    mal "El año del sistema ($anio) es anterior a $ANIO_MINIMO: la hora es falsa. Ponla con: sudo date -s 'AAAA-MM-DD HH:MM:SS'"
fi

# (b) git
titulo "b) Código (git)"
if tiene "${GIT_CMD%% *}" && $GIT_CMD -C "$project_dir" rev-parse --short HEAD >/dev/null 2>&1; then
    ok "Commit actual: $($GIT_CMD -C "$project_dir" rev-parse --short HEAD)"
    if ! cambios=$($GIT_CMD -C "$project_dir" status --short 2>&1); then
        mal "git status falla (¿repositorio roto?): $(printf '%s' "$cambios" | head -n 1)"
        cambios=""
    elif [ -n "$cambios" ]; then
        aviso "Hay cambios sin subir/sin guardar (git status --short):"
        printf '%s\n' "$cambios" | head -n 10 | sed 's/^/       /'
    else
        ok "Sin cambios locales"
    fi
    # Sin preguntas interactivas ni esperas largas si no hay red o clave.
    limite=""; tiene timeout && limite="timeout 20"
    if GIT_TERMINAL_PROMPT=0 GIT_SSH_COMMAND=${GIT_SSH_COMMAND:-"ssh -o BatchMode=yes -o ConnectTimeout=10"}         $limite $GIT_CMD -C "$project_dir" fetch >/dev/null 2>&1 </dev/null; then
        ok "git fetch correcto"
    else
        if [ "$sin_red" -eq 1 ]; then
            aviso "git fetch falla (--sin-red: se esperaba sin Internet)"
        else
            mal "git fetch falla (normalmente la clave SSH no está cargada)"
        fi
        echo "     Solución (guía): eval \"\$(ssh-agent -s)\" && ssh-add ~/.ssh/id_ed25519   y repite."
    fi
else
    mal "No se pudo leer el repositorio git"
fi

# (c) venv
titulo "c) Entorno Python de la IA"
if [ -x "$VENV_PY" ]; then
    if "$VENV_PY" -I -c 'import ai_edge_litert, numpy, PIL' >/dev/null 2>&1; then
        ok "$VENV_PY importa ai_edge_litert, numpy y PIL"
    else
        mal "$VENV_PY no puede importar ai_edge_litert/numpy/PIL"
    fi
else
    mal "No existe $VENV_PY (venv ~/uax-venv)"
fi
uax_python=$(set -a; . "$SESION_ENV" >/dev/null 2>&1; printf '%s' "${UAX_PYTHON:-}")
if [ -n "$uax_python" ] && [ -x "$uax_python" ] && "$uax_python" -I -c 'import ai_edge_litert' >/dev/null 2>&1; then
    ok "UAX_PYTHON ($uax_python) importa ai_edge_litert"
else
    mal "UAX_PYTHON='${uax_python:-vacío}' no importa ai_edge_litert: pon UAX_PYTHON=$HOME/uax-venv/bin/python en datos/sesion.env (nano datos/sesion.env) y repite los pasos del venv (3.2-3.4)"
fi

# (d) modelo
titulo "d) Modelo"
if [ -f "$MODEL_FILE" ]; then
    suma=$($SHA256_CMD "$MODEL_FILE" | cut -d' ' -f1)
    if [ "$suma" = "$MODEL_SHA" ]; then
        ok "models/actual/model.tflite con SHA-256 esperado"
    else
        aviso "models/actual/model.tflite DIFIERE del SHA-256 esperado ($suma)"
    fi
    # La misión comprueba al cargar que model.tflite y labels.txt cuadran con metadata.json: si no,
    # TODAS las fotos dan MODEL_HASH_MISMATCH/LABELS_INVALID (INCIDENCIA). Se comprueba aquí antes.
    meta_py=$PYTHON_BIN
    [ -x "$VENV_PY" ] && meta_py=$VENV_PY
    if meta_msg=$("$meta_py" -I -B -c '
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[1])
from robotica.vision_model import ModelIntegrityError, ModelLabelsError, verify_model_metadata
model = Path(sys.argv[2])
labels = [l.strip() for l in (model.parent / "labels.txt").read_text(encoding="utf-8").splitlines() if l.strip()]
meta = model.parent / "metadata.json"
try:
    verify_model_metadata(model, labels)
except (ModelIntegrityError, ModelLabelsError) as error:
    print(f"{type(error).__name__}: {error}")
    sys.exit(1)
print("cuadra con metadata.json" if meta.is_file() else "sin metadata.json (v1 antiguo: solo aviso)")
' "$project_dir/src" "$MODEL_FILE" 2>&1); then
        ok "Modelo y etiquetas: $meta_msg"
    else
        mal "Modelo y metadata.json NO cuadran ($meta_msg): la misión daría INCIDENCIA en todas las fotos. Instala el modelo completo (model.tflite + labels.txt + metadata.json de la MISMA Release) con sh scripts/instalar_modelo.sh CARPETA"
    fi
else
    mal "Falta $MODEL_FILE"
fi

# (e) servicios
titulo "e) Servicios"
for unidad in uax-mcu-hold uax-supervisor; do
    if $SYSTEMCTL_CMD is-active --quiet "$unidad" 2>/dev/null; then
        ok "$unidad activo"
    else
        mal "$unidad NO activo (sudo systemctl status $unidad)"
    fi
done
# uax-h4 (misión al arrancar) choca con ensayo_mision.sh: el modo recomendado es la terminal (tmux) con uax-h4 parado.
if [ "$($SYSTEMCTL_CMD is-active uax-h4.service 2>/dev/null || true)" = active ]; then
    aviso "uax-h4 ACTIVO (arranque automático): bien si lo usáis a propósito; ensayo_mision.sh NO funcionará a la vez. Para usar la terminal: sudo systemctl disable --now uax-h4 (y comprueba: systemctl is-active uax-h4 -> inactive)"
else
    ok "uax-h4 no activo (modo terminal)"
fi

# (e2) supervisor instalado = supervisor del repo (el supervisor queda siempre encendido con la copia instalada)
titulo "e2) Supervisor instalado"
REINSTALAR="sudo sh scripts/install_services.sh"
for f in "$SUPERVISOR_DEPLOY_DIR"/*.sh; do
    [ -f "$f" ] || continue
    nombre=$(basename "$f")
    if [ ! -f "$SUPERVISOR_LIB_DIR/$nombre" ]; then
        mal "$nombre no está instalado en $SUPERVISOR_LIB_DIR. Reinstala: $REINSTALAR"
    elif cmp -s "$f" "$SUPERVISOR_LIB_DIR/$nombre"; then
        ok "$nombre instalado = el del repo"
    else
        mal "$nombre DIFIERE del instalado en $SUPERVISOR_LIB_DIR. Reinstala: $REINSTALAR"
    fi
done

# (f) pinctrl 25
titulo "f) Botón USR (GPIO 25)"
if tiene "${PINCTRL_CMD%% *}"; then
    pin=$($PINCTRL_CMD get 25 2>&1 || true)
    printf '  %s\n' "$pin"
    case $pin in
        *" pu "*) ok "GPIO 25 con pull-up" ;;
        *)
            mal "GPIO 25 sin pull-up"
            if preguntar "¿Ejecutar 'sudo pinctrl set 25 ip pu'?"; then
                $SUDO $PINCTRL_CMD set 25 ip pu && ok "Pull-up aplicado" || mal "No se pudo aplicar el pull-up"
            fi ;;
    esac
else
    mal "pinctrl no disponible"
fi

# (g) rearme
titulo "g) Parada enclavada y control"
if [ -e "$RUN_DIR/stop.latch" ]; then
    aviso "Existe $RUN_DIR/stop.latch: el robot está PARADO (enclavado)"
    if preguntar "¿Rearmar ahora?"; then
        if [ -z "$persona" ]; then
            printf '  Nombre de quien rearma: '; read -r persona || persona=""
        fi
        if [ -z "$persona" ]; then
            mal "Sin nombre no se puede rearmar"
        elif $SUDO env UAX_RUN_GROUP=admin "$SUPERVISOR_SH" --rearmar --confirmado-por "$persona"; then
            ok "Rearmado por $persona"
        else
            mal "El rearme falló (¿misión o control activos?)"
        fi
    fi
else
    ok "Sin stop.latch (robot no enclavado)"
fi
if [ -d "$RUN_DIR/ctl" ]; then
    ls -ld "$RUN_DIR/ctl" | sed 's/^/  /'
    info=$($STAT_CMD -c '%G %a' "$RUN_DIR/ctl" 2>/dev/null || echo "? ?")
    if [ "$info" = "admin 1770" ]; then
        ok "ctl con grupo admin y modo 1770"
    else
        mal "ctl es '$info' (se esperaba 'admin 1770'): rearma con UAX_RUN_GROUP=admin"
    fi
else
    mal "No existe $RUN_DIR/ctl (¿supervisor parado?): sin ella el mando y las misiones no arrancan"
    if preguntar "¿Crearla ahora (sudo install -d -m 1770 -o root -g admin $RUN_DIR/ctl)?"; then
        if $SUDO install -d -m 0755 "$RUN_DIR" && $SUDO install -d -m 1770 -o root -g admin "$RUN_DIR/ctl"; then
            ok "Creada $RUN_DIR/ctl (admin 1770)"
        else
            mal "No se pudo crear $RUN_DIR/ctl"
        fi
    fi
fi

# (h) ultrasonido
titulo "h) Ultrasonido (D2:D3)"
if salida=$(sh "$SENSORS_SH" --ultrasonido D2:D3 --cableado-verificado --muestras 3 --json 2>&1); then
    dist=$(printf '%s\n' "$salida" | grep -o '"value": *[0-9.]*' | head -n 1 | sed 's/.*: *//')
    if [ -n "$dist" ]; then
        ok "Distancia leída: $dist cm"
    else
        mal "Lectura sin valor de distancia"
    fi
else
    mal "La lectura del ultrasonido falló"
    printf '%s\n' "$salida" | tail -n 3 | sed 's/^/       /'
fi

# (i) temperatura
titulo "i) Temperatura y alimentación"
if tiene "${VCGENCMD_CMD%% *}"; then
    printf '  %s\n' "$($VCGENCMD_CMD measure_temp 2>&1 || true)"
    thr=$($VCGENCMD_CMD get_throttled 2>&1 || true)
    printf '  %s\n' "$thr"
    case $thr in
        *=0x0) ok "Sin throttling ni subtensión" ;;
        *) aviso "get_throttled distinto de 0x0 (subtensión o calor): revisa batería/refrigeración" ;;
    esac
else
    aviso "vcgencmd no disponible"
fi

# (i2) batería de los motores y disco (peores casos del día del reto)
titulo "i2) Batería y espacio en disco"
bat_py=${BATTERY_PY:-$VENV_PY}
bat_timeout=""
tiene timeout && bat_timeout="timeout 5"  # un I2C colgado no debe bloquear la preparación
volt=""
[ -x "$bat_py" ] && volt=$($bat_timeout "$bat_py" -c 'from robot_hat import get_battery_voltage as g; print(round(float(g()), 2))' 2>/dev/null | tail -n 1) || volt=""
# Solo un número cuenta como lectura: vacío o texto no es «batería baja», es «no se pudo leer».
case $volt in ''|*[!0-9.]*|*.*.*|.) volt="" ;; esac
if [ -n "$volt" ]; then
    case $(LC_ALL=C awk -v v="$volt" 'BEGIN { if (v < 7.0) print "baja"; else if (v < 7.6) print "justa"; else print "bien" }') in
        baja) mal "Batería ${volt} V (< 7,0 V): la misión rechazará el INICIO (BATTERY_LOW). Cárgala o cámbiala" ;;
        justa) aviso "Batería ${volt} V (< 7,6 V): cárgala antes del intento" ;;
        *) ok "Batería ${volt} V" ;;
    esac
else
    aviso "No se pudo leer la batería (robot_hat con $bat_py)"
fi
libre_kb=$(${DF_CMD:-df} -Pk "$project_dir" 2>/dev/null | LC_ALL=C awk 'NR==2 {print $4}')
case $libre_kb in
    ''|*[!0-9]*) aviso "No se pudo leer el espacio libre (df)" ;;
    *) if [ "$libre_kb" -lt 512000 ]; then
           mal "Disco casi lleno: $((libre_kb / 1024)) MiB libres (< 500 MiB); borra capturas/ o datos/ antiguos"
       else
           ok "Disco: $((libre_kb / 1024)) MiB libres"
       fi ;;
esac

# (j) panel
titulo "j) Panel web"
token=$(valor_env UAX_PANEL_TOKEN)
if [ -z "$token" ]; then
    token=$(head -c 24 /dev/urandom | od -An -tx1 | tr -d ' \n')
    poner_env UAX_PANEL_TOKEN "$token"
    ok "Token del panel generado y guardado en $SESION_ENV (permisos 600)"
else
    ok "Token del panel reutilizado de $SESION_ENV"
fi
ip=$($HOSTNAME_CMD -I 2>/dev/null | awk '{print $1}' || true)
if [ -n "$ip" ]; then
    ok "IP: $ip"
    if [ -t 1 ]; then
        url="http://$ip:$PUERTO_PANEL/?clave=$token"
        echo "  URL para el móvil: $url"
        echo "  AVISO: esa URL lleva el token; no la compartas fuera del equipo."
        if tiene "${QRENCODE_CMD%% *}"; then
            $QRENCODE_CMD -t ANSIUTF8 "$url" || true
        else
            echo "  (instala qrencode para ver un QR: sudo apt install qrencode)"
        fi
    else
        # La salida va a un archivo o tubería (registro): no se escribe el token ni el QR.
        echo "  URL para el móvil: http://$ip:$PUERTO_PANEL/ (sin la clave)"
        echo "  Nota: la salida no es una terminal; no se muestra ?clave=<token> para que no quede en registros."
        echo "  Ejecuta el script en la terminal para ver la URL completa y el QR (el token está en $SESION_ENV)."
    fi
else
    mal "Sin IP (hostname -I vacío): ¿Wi-Fi conectado?"
fi

# (l) calibración de grises (modo línea)
titulo "l) Calibración de grises (modo línea, H4)"
if [ -f "$CALIBRACION_JSON" ]; then
    if info=$(PYTHONPATH="$project_dir/src${PYTHONPATH:+:$PYTHONPATH}" "$PYTHON_BIN" -B - "$CALIBRACION_JSON" 2>&1 <<'PYEOF'
import json, sys
from robotica.grayscale_calibration import load_calibration
cal = load_calibration(sys.argv[1])
canales = ",".join(c.channel for c in cal.channels)
if canales != "A0,A1,A2":
    raise SystemExit("canales %s (se esperaba A0,A1,A2)" % canales)
with open(sys.argv[1], encoding="utf-8") as fh:
    print(json.load(fh).get("creado", "fecha desconocida"))
PYEOF
    ); then
        ok "$CALIBRACION_JSON válida (A0,A1,A2), creada: $info"
    else
        mal "$CALIBRACION_JSON no es válida: $(printf '%s' "$info" | tail -n 1)"
    fi
else
    mal "Falta $CALIBRACION_JSON: necesaria para el modo línea (H4). Calibra con: sh scripts/calibrate_grayscale.sh … --con-marca --sobrescribir"
fi

# (k) API
titulo "k) API externa"
if [ -n "$(valor_env UAX_API_KEY)" ]; then
    if (set -a; . "$SESION_ENV"; set +a; sh "$EXTERNAL_SH" --listar-modelos >/dev/null 2>&1); then
        ok "La API responde (listar modelos)"
    else
        if [ "$sin_red" -eq 1 ]; then
            aviso "La API NO responde (--sin-red: se esperaba sin Internet)"
        else
            mal "La API NO responde: revisa clave, modelo, internet (nano datos/sesion.env)"
        fi
    fi
else
    aviso "Sin UAX_API_KEY en datos/sesion.env: se omite (pon la clave con: nano datos/sesion.env)"
fi

printf '\nResumen: %s correctos, %s fallos, %s avisos.\n' "$n_ok" "$n_mal" "$n_aviso"
if [ "$n_mal" -gt 0 ]; then
    echo "Hay fallos: corrígelos antes de mover el robot."
    echo "No abras la cámara en otra terminal (infer_image, rpicam-hello) mientras corre una misión o P04: rpicam-still falla con 'busy'."
    exit 1
fi
echo "Todo listo."
echo "No abras la cámara en otra terminal (infer_image, rpicam-hello) mientras corre una misión o P04: rpicam-still falla con 'busy'."
