#!/bin/sh
# Supervisor de parada independiente del proceso de control (H3).
# Se ejecuta como root (servicio uax-supervisor). POSIX sh, sin bashismos.
#
# Vigila los latidos del control y el botón USR de la HAT. Si algo falla,
# DISPARA: da un PULSO de reset a GPIO5 (MCU de la HAT: bajo RESET_PULSE_MS y
# luego alto; el MCU rearranca con PWM a 0), pone los pines de dirección de los
# motores como entrada con pull-down, congela (SIGSTOP), resetea y mata (SIGKILL) el servicio de control y enclava
# stop.latch. El rearme es siempre manual (--rearmar).
#
# PENDIENTE DE VALIDAR EN BANCO. INCIDENTE REAL (30-nov-2026): con el supervisor
# activo, tras una parada por pérdida de enlace, el supervisor MANTUVO GPIO5 en
# bajo y el motor de P13/D4 empezó a girar solo hacia atrás (se paró con el
# interruptor de la HAT). Hipótesis: con el MCU en reset sus salidas PWM quedan
# flotando y, con D4/D5 aún como salida desde la misión, el puente H se activa.
# El ensayo B2 (pulso de 10 ms) sí paró los motores el 24-nov. Por eso la acción
# es ahora un PULSO (el modo mantenido RESET_HOLD=1 se ELIMINÓ: el script se niega a arrancar con él) y
# los pines de dirección (MOTOR_DIR_PINS, por defecto 23 y 24 = D4 y D5 de
# robot-hat 2.5.x) pasan a "ip pd". Antes de confiar en esto hay que repetir
# B1-B3 y el ensayo de pérdida de enlace con el supervisor activo, ruedas en el
# aire. Los servicios siguen DESHABILITADOS hasta entonces.
#
# Separación de privilegios (el supervisor es root):
#   UAX_RUN_DIR (/run/uax-robot)   root:root 0755. SOLO root escribe aquí:
#                                  supervisor.hb y stop.latch (mktemp + mv -f).
#   UAX_RUN_DIR/ctl                root:<grupo de control> 1770. Ahí escribe el
#                                  control: control.hb, panel.hb y armed. El
#                                  supervisor solo LEE de ctl (fichero regular,
#                                  no symlink, lectura con timeout) y solo
#                                  borra con rm -f (no sigue symlinks).
# Cualquier anomalía en ctl estando armado (symlink, FIFO, ilegible) DISPARA.
#
# Uso:
#   uax-supervisor.sh                          bucle de supervisión (servicio)
#   uax-supervisor.sh --una-vuelta             una sola vuelta (pruebas)
#   uax-supervisor.sh --disparar MOTIVO        dispara ahora
#   uax-supervisor.sh --disparar-si-anomalo M  dispara si hay armed o SERVICE_RESULT != success
#   uax-supervisor.sh --rearmar --confirmado-por NOMBRE
#
# Rearme pedido desde el panel: el control (no root) escribe ctl/rearm.request
# ("NOMBRE\nEPOCH\n", src/robotica/rearm_request.py). El fichero es HOSTIL (ctl lo
# escribe el grupo de la misión): solo se acepta si es regular y no symlink, de
# <= 200 bytes, con NOMBRE [A-Za-zÁÉÍÓÚÜÑáéíóúüñ -]{2,40} y EPOCH de hace <= 10 s;
# además debe haber stop.latch y control.hb FRESCO (<= REARM_REQ_HB_MAX_S, 2 s):
# quien pide está vivo (a diferencia del rearme por CLI, que exige control PARADO).
# SOLO se acepta si el motivo del latch es BOOT o PARADA_CONFIRMADA:* (salvo
# BOTON_USR) y NO existe ctl/armed (no se borra); si no, se registra
# LATCH_NEEDS_CLI / MISSION_ARMED y hace falta --rearmar con sudo.
# Después aplica el mismo rearme (mismos pasos y registro con el nombre). La
# petición se borra siempre (rm -f, sin seguir symlinks). REARM_NOW: epoch (pruebas).
#
# Variables (todas opcionales):
#   UAX_RUN_DIR (/run/uax-robot)  PINCTRL (pinctrl)  SYSTEMCTL (systemctl)
#   UPTIME_FILE (/proc/uptime)    CONTROL_MAX_AGE (0.5)  PANEL_MAX_AGE (1.0)
#   LOOP_INTERVAL (0.05)          USR_PIN (25)  USR_ACTIVE_LEVEL (0 = bajo al pulsar)
#   RESET_PIN (5)  RESET_PULSE_MS (10)  RESET_HOLD (debe ser 0 o vacío; otro valor = error al arrancar)
#   MOTOR_DIR_PINS ("23 24": BCM de D4 y D5)  LED_PIN (26)   MISSION_UNIT (lista: "uax-mision.service uax-h4.service")
#   REARM_QUIET_S (2)  REARM_SETTLE (0.2)  UAX_RUN_GROUP (grupo de ctl)
#   ROOT_UID (0; solo pruebas: uid que se considera "root" para stop.latch)
#   MKTEMP (mktemp)  READ_TIMEOUT (0.2 s por lectura en ctl)
#   PROC_DIR (/proc)   (TERM_WAIT ya no se usa: no hay SIGTERM)
#   BUTTON_FAIL_LOG_EVERY (200: cada cuántas lecturas fallidas seguidas del botón se avisa)
#
# Petición de parada: si el control crea ctl/stop.request (motivo corto), el
# supervisor dispara con PETICION_CONTROL:<motivo> aunque no esté armado.
# Si la primera línea es "confirmada <motivo>", Python ya paró los motores: el
# supervisor SOLO enclava (PARADA_CONFIRMADA:<motivo>), sin reset, STOP ni KILL.
# Orden del disparo: SIGSTOP (unidad + PID de control) -> pulso de reset -> SIGKILL.
#
# Decisión de rearme: se libera GPIO5 con "pinctrl set 5 op dh" y la línea se
# DEJA como salida en alto (igual que el SDK robot-hat tras su reset): así no
# queda flotante. El SDK vuelve a pulsar el reset al iniciar el control, lo cual
# es inocuo. El LED (GPIO26) se apaga al rearmar.
#
# Con systemd Type=notify/NotifyAccess=all se envía WATCHDOG=1 con
# systemd-notify; si no hay systemd-notify, el watchdog de hardware de la Pi y
# la comprobación de supervisor.hb por parte del control cubren su caída.

set -u

RUN_DIR=${UAX_RUN_DIR:-/run/uax-robot}
PINCTRL=${PINCTRL:-pinctrl}
SYSTEMCTL=${SYSTEMCTL:-systemctl}
UPTIME_FILE=${UPTIME_FILE:-/proc/uptime}
CONTROL_MAX_AGE=${CONTROL_MAX_AGE:-0.5}
# 1,0 s (no 0,5): la misión detecta la pérdida de enlace a los 0,5 s, para y DESARMA; con el
# robot desarmado este control no aplica y la misión puede quedar en pausa de enlace y
# reanudarse desde el panel sin rearmar con sudo. Si la misión no reacciona, esto dispara
# a 1,0 s (dentro de los 2 s del reto, con margen para el reset); un proceso colgado ya lo
# para CONTROL_MAX_AGE (0,5 s). La misión para y desarma en ~0,6-0,7 s: POR MEDIR en banco.
PANEL_MAX_AGE=${PANEL_MAX_AGE:-1.0}
LOOP_INTERVAL=${LOOP_INTERVAL:-0.05}
USR_PIN=${USR_PIN:-25}
USR_ACTIVE_LEVEL=${USR_ACTIVE_LEVEL:-0}
RESET_PIN=${RESET_PIN:-5}
RESET_PULSE_MS=${RESET_PULSE_MS:-10}
RESET_HOLD=${RESET_HOLD:-0}
MOTOR_DIR_PINS=${MOTOR_DIR_PINS:-23 24}
LED_PIN=${LED_PIN:-26}
MISSION_UNIT=${MISSION_UNIT:-uax-mision.service uax-h4.service}
REARM_QUIET_S=${REARM_QUIET_S:-2}
REARM_SETTLE=${REARM_SETTLE:-0.2}
WATCHDOG_EVERY=${WATCHDOG_EVERY:-5}
BUTTON_FAIL_LOG_EVERY=${BUTTON_FAIL_LOG_EVERY:-200}  # ~10 s con LOOP_INTERVAL=0.05
ROOT_UID=${ROOT_UID:-0}
MKTEMP=${MKTEMP:-mktemp}
READ_TIMEOUT=${READ_TIMEOUT:-0.2}
PROC_DIR=${PROC_DIR:-/proc}
REARM_REQ_MAX_AGE_S=${REARM_REQ_MAX_AGE_S:-10}
REARM_REQ_HB_MAX_S=${REARM_REQ_HB_MAX_S:-2}
REARM_REQ_MAX_BYTES=200

CTL_DIR="$RUN_DIR/ctl"
HAT_LOCK="$CTL_DIR/hat.lock"
CONTROL_HB="$CTL_DIR/control.hb"
PANEL_HB="$CTL_DIR/panel.hb"
ARMED="$CTL_DIR/armed"
REARM_REQ="$CTL_DIR/rearm.request"
STOP_REQ="$CTL_DIR/stop.request"
CONFIRMED_TAG=confirmada
SUPERVISOR_HB="$RUN_DIR/supervisor.hb"
LATCH="$RUN_DIR/stop.latch"

log() {
    printf '%s uax-supervisor: %s\n' "$(date '+%Y-%m-%dT%H:%M:%S%z')" "$*" >&2
}

die() {
    log "ERROR: $1"
    exit "${2:-1}"
}

# El reset mantenido (RESET_HOLD=1) provocó el incidente del 30-nov-2026: ya no existe.
case ${RESET_HOLD:-0} in
    ''|0) ;;
    *) die "RESET_HOLD=${RESET_HOLD} no está soportado: el reset mantenido se eliminó (incidente 30-nov-2026). Quite RESET_HOLD del EnvironmentFile." 2 ;;
esac

# to_ms VALOR -> REPLY_MS (milisegundos enteros). Falla si no es decimal válido.
to_ms() {
    _v=$1
    case $_v in
        ''|*[!0-9.]*|*.*.*|.) return 1 ;;
    esac
    case $_v in
        *.*) _int=${_v%%.*}; _frac=${_v#*.} ;;
        *) _int=$_v; _frac= ;;
    esac
    [ -n "$_int" ] || _int=0
    while :; do
        case $_int in
            0?*) _int=${_int#0} ;;
            *) break ;;
        esac
    done
    case $_int in
        ????????????*) return 1 ;;
    esac
    _frac=${_frac}000
    _frac=${_frac%"${_frac#???}"}
    REPLY_MS=$((_int * 1000 + (1$_frac - 1000)))
}

read_now_ms() {
    _up=
    { read -r _up _rest; } < "$UPTIME_FILE" 2>/dev/null || return 1
    to_ms "$_up" || return 1
    NOW_MS=$REPLY_MS
}

# reg_state FICHERO: 0 fichero regular, 1 no existe, 2 anomalía (symlink,
# FIFO, directorio...). Nunca abre el fichero.
reg_state() {
    [ -L "$1" ] && return 2
    [ -e "$1" ] || return 1
    [ -f "$1" ] || return 2
    return 0
}

# safe_read FICHERO -> REPLY_TXT (primera línea, máx. 64 bytes). Retorno: 0 bien,
# 1 no existe, 2 anomalía o ilegible. La lectura es acotada y con timeout, así
# una FIFO colocada tras la comprobación no puede bloquear al root.
safe_read() {
    reg_state "$1"
    _rs=$?
    [ "$_rs" -eq 0 ] || return "$_rs"
    _txt=$(timeout "$READ_TIMEOUT" head -c 64 -- "$1" 2>/dev/null) || return 2
    REPLY_TXT=${_txt%%
*}
    return 0
}

# file_age_ms FICHERO -> AGE_MS. Retorno: 0 bien, 1 no existe, 2 ilegible/anómalo.
file_age_ms() {
    safe_read "$1"
    _rc=$?
    [ "$_rc" -eq 0 ] || return "$_rc"
    to_ms "$REPLY_TXT" || return 2
    AGE_MS=$((NOW_MS - REPLY_MS))
    [ "$AGE_MS" -ge -1000 ] || return 2
    [ "$AGE_MS" -ge 0 ] || AGE_MS=0
    return 0
}

# Escritura atómica de un fichero de texto en el directorio RAIZ (solo root
# escribe ahí): temporal con nombre aleatorio (mktemp) + mv -f.
atomic_write() {
    _tmp=$("$MKTEMP" "$RUN_DIR/.$(basename "$1").XXXXXXXX" 2>/dev/null) || return 1
    if printf '%s\n' "$2" > "$_tmp" 2>/dev/null && chmod 0644 "$_tmp" 2>/dev/null \
            && mv -f "$_tmp" "$1" 2>/dev/null; then
        return 0
    fi
    rm -f -- "$_tmp" 2>/dev/null
    return 1
}

owned_by_root() {
    _owner=$(stat -c %u -- "$1" 2>/dev/null) || return 1
    [ "$_owner" = "$ROOT_UID" ]
}

latch_present() { [ -e "$LATCH" ] || [ -L "$LATCH" ]; }

# Latch válido: fichero regular, no symlink, propiedad de root.
latch_valid() {
    [ -f "$LATCH" ] && [ ! -L "$LATCH" ] && owned_by_root "$LATCH"
}

# ensure_latch MOTIVO: conserva un latch válido; si falta o es ajeno/symlink lo
# sustituye por uno propio (rm -f no sigue symlinks).
ensure_latch() {
    latch_valid && return 0
    rm -f -- "$LATCH" 2>/dev/null
    atomic_write "$LATCH" "$1 $(date '+%Y-%m-%dT%H:%M:%S%z')" \
        || log "aviso: no se pudo escribir $LATCH"
}

prepare_run_dir() {
    mkdir -p "$RUN_DIR" 2>/dev/null || die "no se puede crear $RUN_DIR" 2
    # Raíz: root:root 0755. Los fallos de chown (pruebas sin root) no son fatales.
    chown 0:0 "$RUN_DIR" 2>/dev/null || true
    chmod 0755 "$RUN_DIR" 2>/dev/null || log "aviso: no se pudo fijar 0755 en $RUN_DIR"
    if [ -L "$CTL_DIR" ] || { [ -e "$CTL_DIR" ] && [ ! -d "$CTL_DIR" ]; }; then
        die "$CTL_DIR no es un directorio normal" 2
    fi
    [ -d "$CTL_DIR" ] || mkdir -m 0755 "$CTL_DIR" 2>/dev/null || die "no se puede crear $CTL_DIR" 2
    # ctl: root:<grupo control> 1770. Sin grupo válido queda 0755 root: el
    # control no puede escribir latidos y por tanto no se mueve (fallo seguro).
    if [ -n "${UAX_RUN_GROUP:-}" ] && chgrp "$UAX_RUN_GROUP" "$CTL_DIR" 2>/dev/null; then
        chmod 1770 "$CTL_DIR" 2>/dev/null || log "aviso: no se pudo fijar 1770 en $CTL_DIR"
    else
        chmod 0755 "$CTL_DIR" 2>/dev/null
        log "aviso: UAX_RUN_GROUP ausente o inválido; $CTL_DIR queda 0755 root (el control no podrá moverse)"
    fi
    return 0
}

# Pines de dirección de los motores (D4=GPIO23, D5=GPIO24): como entrada con
# pull-down el puente H no recibe dirección aunque el PWM flote.
safe_motor_dir_pins() {
    for _p in $MOTOR_DIR_PINS; do
        case $_p in ''|*[!0-9]*) continue ;; esac
        "$PINCTRL" set "$_p" ip pd >/dev/null 2>&1             || log "aviso: pinctrl no pudo poner GPIO$_p como entrada pd"
    done
}

# Rearme: los pines de dirección vuelven a ser SALIDAS (en bajo). Sin esto quedaban como
# entrada con pull-down tras cualquier parada y la placa ignoraba el sentido que manda la
# misión: cada rueda giraba hacia su lado (16-dic, en el robot).
restore_motor_dir_pins() {
    for _p in $MOTOR_DIR_PINS; do
        case $_p in ''|*[!0-9]*) continue ;; esac
        "$PINCTRL" set "$_p" op dl >/dev/null 2>&1             || log "aviso: pinctrl no pudo devolver GPIO$_p a salida"
    done
}

# pulse_sleep_s -> REPLY_S (segundos con 3 decimales; 10 ms si el valor no es válido).
pulse_sleep_s() {
    case $RESET_PULSE_MS in
        ''|*[!0-9]*|????*) _ms=10 ;;
        *) _ms=$RESET_PULSE_MS ;;
    esac
    while :; do
        case $_ms in 0?*) _ms=${_ms#0} ;; *) break ;; esac
    done
    REPLY_S=$(printf '%d.%03d' $((_ms / 1000)) $((_ms % 1000)))
}

# Acción de disparo sobre el MCU: pulso de reset y pines de dirección sin excitar.
hold_reset() {
    safe_motor_dir_pins
    pulse_sleep_s
    "$PINCTRL" set "$RESET_PIN" op dl >/dev/null 2>&1         || log "aviso: pinctrl no pudo poner GPIO$RESET_PIN en bajo"
    sleep "$REPLY_S"
    "$PINCTRL" set "$RESET_PIN" op dh >/dev/null 2>&1         || log "aviso: pinctrl no pudo liberar GPIO$RESET_PIN tras el pulso"
}

# Con el latch ya presente: pulso una sola vez por proceso; los pines de
# dirección se reafirman en cada vuelta.
reassert_latched() {
    if [ "${_latched_pulsed:-0}" -eq 0 ]; then
        _latched_pulsed=1
        hold_reset
    else
        safe_motor_dir_pins
    fi
}

sanitize() {
    printf '%s' "$1" | tr -c 'A-Za-z0-9._:= -' '_' | cut -c1-120
}

# pid_is_control PID: 0 solo si PID es numérico, >1, distinto del supervisor y
# de su padre, existe en PROC_DIR y su cmdline contiene "robotica". Un zombi
# (cmdline vacía) no cuenta como vivo.
pid_is_control() {
    case $1 in ''|*[!0-9]*) return 1 ;; esac
    [ "${#1}" -le 9 ] || return 1
    [ "$1" -gt 1 ] || return 1
    [ "$1" -ne "$$" ] && [ "$1" -ne "${PPID:-0}" ] || return 1
    [ -d "$PROC_DIR/$1" ] || return 1
    _cmd=$(timeout "$READ_TIMEOUT" tr '\0' ' ' < "$PROC_DIR/$1/cmdline" 2>/dev/null) || return 1
    case $_cmd in *robotica*) return 0 ;; *) return 1 ;; esac
}

# control_pids -> CONTROL_PIDS (PIDs validados de ctl/hat.lock "<PID> <modo>" y
# ctl/armed "control <t> <pid> <modo>", sin repetir). Debe llamarse ANTES de
# matar nada: armed puede desaparecer. Nunca devuelve un PID sin validar.
control_pids() {
    CONTROL_PIDS=
    _c1=
    _c2=
    if safe_read "$HAT_LOCK"; then
        set -- $REPLY_TXT
        _c1=${1:-}
    fi
    if safe_read "$ARMED"; then
        set -- $REPLY_TXT
        [ "${1:-}" = control ] && _c2=${3:-}
    fi
    for _c in $_c1 $_c2; do
        if pid_is_control "$_c"; then
            case " $CONTROL_PIDS " in *" $_c "*) ;; *) CONTROL_PIDS="$CONTROL_PIDS $_c" ;; esac
        else
            log "PID $_c de hat.lock/armed NO validado (no es proceso robotica): no se toca"
        fi
    done
}

# signal_control_pids SEÑAL: envía la señal solo a los PID validados que siguen
# siendo del control (se revalida justo antes de enviar).
signal_control_pids() {
    for _p in $CONTROL_PIDS; do
        pid_is_control "$_p" || continue
        if kill -s "$1" "$_p" 2>/dev/null; then
            log "señal $1 enviada al PID $_p del control"
        else
            log "aviso: no se pudo enviar $1 al PID $_p"
        fi
    done
}

# trip MOTIVO: orden fijo (a) SIGSTOP a la unidad de misión Y a los PID del control
# (hat.lock/armed: la misión lanzada a mano no es la unidad): congelados no pueden
# reordenar drive_forward a la MCU recién reseteada, (b) pulso de reset de GPIO5 +
# pines de dirección, (c) latch, (d) SIGKILL a unidad y PID (un proceso parado
# muere con KILL), (e) LED, (f) registro. Ya no hay SIGTERM ni espera.
trip() {
    _reason=$(sanitize "$1")
    control_pids
    for _u in $MISSION_UNIT; do "$SYSTEMCTL" kill -s STOP "$_u" >/dev/null 2>&1 || true; done
    signal_control_pids STOP
    hold_reset
    ensure_latch "$_reason"
    for _u in $MISSION_UNIT; do "$SYSTEMCTL" kill -s KILL "$_u" >/dev/null 2>&1 || true; done
    signal_control_pids KILL
    "$PINCTRL" set "$LED_PIN" op dh >/dev/null 2>&1 || true
    log "PARADA DISPARADA: $_reason (PID control:${CONTROL_PIDS:- ninguno})"
}

# Parada ya confirmada por Python (motores a 0): solo se enclava. Sin reset ni
# señales; y se marca el pulso como dado para que reassert_latched no lo haga.
latch_only() {
    _reason=$(sanitize "$1")
    ensure_latch "$_reason"
    _latched_pulsed=1
    "$PINCTRL" set "$LED_PIN" op dh >/dev/null 2>&1 || true
    log "PARADA CONFIRMADA POR EL CONTROL: $_reason (solo enclavada, sin reset ni kill)"
}

# Petición de parada del control (ctl/stop.request). Devuelve 0 si disparó.
check_stop_request() {
    safe_read "$STOP_REQ"
    case $? in
        0) case $REPLY_TXT in
               "$CONFIRMED_TAG "*) _confirmed=1; _raw=${REPLY_TXT#"$CONFIRMED_TAG "} ;;
               *) _confirmed=0; _raw=$REPLY_TXT ;;
           esac
           _why=$(printf '%s' "$_raw" | tr -c 'A-Za-z0-9_:-' '_' | cut -c1-64)
           if [ "$_confirmed" -eq 1 ]; then
               latch_only "PARADA_CONFIRMADA:$_why"
           else
               trip "PETICION_CONTROL:$_why"
           fi ;;
        1) return 1 ;;
        *) trip "PETICION_CONTROL_ANOMALA" ;;
    esac
    rm -f -- "$STOP_REQ" 2>/dev/null
    return 0
}

# Lecturas del botón fallidas seguidas: se anota la primera y luego una cada
# BUTTON_FAIL_LOG_EVERY vueltas (no una por vuelta). Solo informa: no dispara.
BUTTON_FAILS=0
button_read_failed() {
    BUTTON_FAILS=$((BUTTON_FAILS + 1))
    if [ "$BUTTON_FAILS" -eq 1 ]; then
        log "aviso: lectura del botón USR fallida ($1); el botón no para el robot mientras falle"
    elif [ $((BUTTON_FAILS % BUTTON_FAIL_LOG_EVERY)) -eq 0 ]; then
        log "aviso: lectura del botón USR fallida $BUTTON_FAILS lecturas seguidas ($1)"
    fi
    return 1
}

button_pressed() {
    _out=$("$PINCTRL" get "$USR_PIN" 2>/dev/null) || { button_read_failed "pinctrl get $USR_PIN falló"; return 1; }
    case $_out in
        *"| lo"*) _lvl=0 ;;
        *"| hi"*) _lvl=1 ;;
        *) button_read_failed "salida de pinctrl no reconocida"; return 1 ;;
    esac
    if [ "$BUTTON_FAILS" -gt 0 ]; then
        log "lectura del botón USR recuperada tras $BUTTON_FAILS fallo(s)"
        BUTTON_FAILS=0
    fi
    [ "$_lvl" = "$USR_ACTIVE_LEVEL" ]
}

# Comprobaciones con el estado armado. Siempre devuelve 0. Toda anomalía en ctl
# (symlink, FIFO, directorio, contenido ilegible) dispara: fail-safe.
check_armed() {
    reg_state "$ARMED"
    case $? in
        0) ;;
        1) return 0 ;; # armed desapareció entre comprobaciones: reposo
        *) trip "ARMED_ANOMALO"; return 0 ;;
    esac
    file_age_ms "$CONTROL_HB"
    case $? in
        0)
            if [ "$AGE_MS" -gt "$CONTROL_MAX_MS" ]; then
                trip "CONTROL_SIN_LATIDO edad_ms=$AGE_MS"; return 0
            fi ;;
        1)
            # Armado sin ningún latido: se usa la hora anotada en armed.
            _t=
            if safe_read "$ARMED"; then
                _t=${REPLY_TXT#* }; _t=${_t%% *}
            fi
            if to_ms "$_t" && [ $((NOW_MS - REPLY_MS)) -le "$CONTROL_MAX_MS" ]; then
                :
            else
                trip "ARMADO_SIN_LATIDO_DE_CONTROL"; return 0
            fi ;;
        *) trip "CONTROL_LATIDO_ILEGIBLE"; return 0 ;;
    esac
    file_age_ms "$PANEL_HB"
    case $? in
        0)
            if [ "$AGE_MS" -gt "$PANEL_MAX_MS" ]; then
                trip "PANEL_SIN_LATIDO edad_ms=$AGE_MS"; return 0
            fi ;;
        1) : ;; # sin panel (modo terminal): no se exige
        *) trip "PANEL_LATIDO_ILEGIBLE"; return 0 ;;
    esac
    return 0
}

armed_present() { [ -e "$ARMED" ] || [ -L "$ARMED" ]; }

one_lap() {
    if read_now_ms; then
        atomic_write "$SUPERVISOR_HB" "$_up" || log "aviso: no se pudo escribir supervisor.hb"
        _clock_ok=1
    else
        _clock_ok=0
    fi
    if check_rearm_request; then
        return 0
    fi
    if latch_present; then
        ensure_latch "LATCH_NO_VALIDO"
        reassert_latched
        return 0
    fi
    if check_stop_request; then
        return 0
    fi
    if button_pressed; then
        trip "BOTON_USR"; return 0
    fi
    if armed_present; then
        if [ "$_clock_ok" -eq 0 ]; then
            trip "RELOJ_ILEGIBLE"; return 0
        fi
        check_armed
        return 0
    fi
    # En reposo, un panel.hb viejo (o anómalo) de una sesión anterior se retira
    # para que no dispare al armar de nuevo. rm -f no sigue symlinks.
    if [ "$_clock_ok" -eq 1 ]; then
        file_age_ms "$PANEL_HB"
        case $? in
            0) if [ "$AGE_MS" -gt "$PANEL_MAX_MS" ]; then rm -f -- "$PANEL_HB" 2>/dev/null; fi ;;
            1) : ;;
            *) rm -f -- "$PANEL_HB" 2>/dev/null ;;
        esac
    fi
    return 0
}

notify() {
    [ -n "${NOTIFY_SOCKET:-}" ] || return 0
    command -v systemd-notify >/dev/null 2>&1 || return 0
    systemd-notify "$@" >/dev/null 2>&1 || true
}

run_loop() {
    trap 'log "recibida señal de fin; GPIO$RESET_PIN se deja como está"; exit 0' TERM INT
    notify --ready
    log "supervisor en marcha (dir=$RUN_DIR, control>${CONTROL_MAX_AGE}s, panel>${PANEL_MAX_AGE}s)"
    _n=0
    while :; do
        one_lap
        _n=$((_n + 1))
        if [ "$_n" -ge "$WATCHDOG_EVERY" ]; then
            _n=0
            notify WATCHDOG=1
        fi
        sleep "$LOOP_INTERVAL"
    done
}

# rearm_fail CODIGO MENSAJE: deja el motivo en REARM_ERR_* y devuelve 1 (sin salir).
rearm_fail() {
    REARM_ERR_CODE=$1
    REARM_ERR_MSG=$2
    return 1
}

# rearm_release NOMBRE ORIGEN: pasos comunes del rearme (CLI y panel). No sale: devuelve 1.
rearm_release() {
    log "REARME $2 confirmado por: $1"
    rm -f -- "$LATCH" "$ARMED" "$CONTROL_HB" "$PANEL_HB" "$STOP_REQ" 2>/dev/null
    if latch_present; then
        rearm_fail 4 "no se pudo borrar $LATCH (no es un fichero normal); rearme abortado"; return 1
    fi
    # Espera a que una vuelta del bucle que ya viera el latch termine de
    # reafirmar GPIO5 en bajo antes de liberarlo.
    sleep "$REARM_SETTLE"
    if ! "$PINCTRL" set "$RESET_PIN" op dh >/dev/null 2>&1; then
        atomic_write "$LATCH" "REARME_FALLIDO $(date '+%Y-%m-%dT%H:%M:%S%z')"
        rearm_fail 4 "pinctrl no pudo liberar GPIO$RESET_PIN; se restablece el latch"; return 1
    fi
    "$PINCTRL" set "$LED_PIN" op dl >/dev/null 2>&1 || true
    restore_motor_dir_pins
    log "GPIO$RESET_PIN liberado (salida en alto); latch y armed borrados"
}

rearm() {
    _who=$1
    case $_who in
        ''|*[!A-Za-z0-9._\ -]*) die "--confirmado-por requiere un NOMBRE (letras, cifras, . _ - y espacios)" 2 ;;
    esac
    to_ms "$REARM_QUIET_S" || die "REARM_QUIET_S inválido" 2
    _quiet_ms=$REPLY_MS
    for _u in $MISSION_UNIT; do
        if "$SYSTEMCTL" is-active --quiet "$_u" >/dev/null 2>&1; then
            die "el servicio $_u sigue activo; deténgalo antes de rearmar" 3
        fi
    done
    if read_now_ms && file_age_ms "$CONTROL_HB" && [ "$AGE_MS" -le "$_quiet_ms" ]; then
        die "control.hb es reciente (${AGE_MS} ms): hay un control activo; deténgalo antes de rearmar" 3
    fi
    rearm_release "$_who" manual || die "$REARM_ERR_MSG" "$REARM_ERR_CODE"
}

# --- Rearme pedido desde el panel (ctl/rearm.request; el fichero es hostil) ---
REARM_NAME_RE='^([A-Za-z -]|Á|É|Í|Ó|Ú|Ü|Ñ|á|é|í|ó|ú|ü|ñ){2,40}$'
_rearm_anom_logged=0

# Motivos de stop.latch que el panel puede liberar: TODOS (decisión del equipo, 16-dic:
# rearmar siempre desde el móvil). Se mantienen las demás comprobaciones: latch propio
# de root y no symlink, nombre válido, petición fresca, latido de control fresco y
# misión sin armar (ctl/armed).
# panel_rearm_reason_ok: deja LATCH_REASON (primer token, saneado) y devuelve 0 si permitido.
panel_rearm_reason_ok() {
    LATCH_REASON=
    latch_valid || return 1
    safe_read "$LATCH" || return 1
    _first=${REPLY_TXT%% *}
    LATCH_REASON=$(printf '%s' "$_first" | tr -c 'A-Za-z0-9_:.-' '_' | cut -c1-64)
    [ -n "$LATCH_REASON" ]
}

# rearm_req_parse: lee la petición (<= 200 bytes, con timeout, sin eval) y deja
# REQ_NAME y REQ_EPOCH validados. Devuelve 1 si algo no cuadra (REQ_WHY = motivo).
rearm_req_parse() {
    _raw=$(timeout "$READ_TIMEOUT" head -c $((REARM_REQ_MAX_BYTES + 1)) -- "$REARM_REQ" 2>/dev/null) \
        || { REQ_WHY="ilegible"; return 1; }
    [ "$(printf '%s' "$_raw" | wc -c)" -le "$REARM_REQ_MAX_BYTES" ] || { REQ_WHY="demasiado grande"; return 1; }
    REQ_NAME=$(printf '%s\n' "$_raw" | sed -n '1p')
    REQ_EPOCH=$(printf '%s\n' "$_raw" | sed -n '2p')
    [ "$(printf '%s\n' "$_raw" | wc -l)" -le 2 ] || { REQ_WHY="demasiadas líneas"; return 1; }
    case $REQ_NAME in *[!\ -]*) ;; *) REQ_WHY="nombre vacío"; return 1 ;; esac
    if ! printf '%s\n' "$REQ_NAME" | LC_ALL=C grep -Eq "$REARM_NAME_RE"; then
        REQ_WHY="nombre inválido"; return 1
    fi
    case $REQ_EPOCH in ''|*[!0-9]*) REQ_WHY="hora inválida"; return 1 ;; esac
    [ "${#REQ_EPOCH}" -le 12 ] || { REQ_WHY="hora inválida"; return 1; }
    _now=${REARM_NOW:-$(date +%s)}
    case $_now in ''|*[!0-9]*) REQ_WHY="reloj ilegible"; return 1 ;; esac
    _age=$((_now - REQ_EPOCH))
    [ "$_age" -ge -2 ] || { REQ_WHY="hora en el futuro"; return 1; }
    [ "$_age" -le "$REARM_REQ_MAX_AGE_S" ] || { REQ_WHY="caducada (${_age} s)"; return 1; }
    return 0
}

# check_rearm_request: devuelve 0 solo si rearmó (la vuelta termina). Borra siempre la petición.
check_rearm_request() {
    reg_state "$REARM_REQ"
    case $? in
        1) return 1 ;;
        2) rm -f -- "$REARM_REQ" 2>/dev/null
           if [ -e "$REARM_REQ" ] || [ -L "$REARM_REQ" ]; then
               [ "$_rearm_anom_logged" -eq 1 ] || log "aviso: rearm.request anómalo (no regular) y no se pudo borrar"
               _rearm_anom_logged=1
           else
               log "petición de rearme IGNORADA: no es un fichero regular (symlink/FIFO/directorio)"
           fi
           return 1 ;;
    esac
    _rearm_anom_logged=0
    if ! rearm_req_parse; then
        rm -f -- "$REARM_REQ" 2>/dev/null
        log "petición de rearme IGNORADA: ${REQ_WHY:-malformada}"
        return 1
    fi
    _name=$REQ_NAME
    rm -f -- "$REARM_REQ" 2>/dev/null
    if ! latch_present; then
        log "petición de rearme de $_name IGNORADA: no hay parada enclavada"
        return 1
    fi
    if [ -e "$ARMED" ] || [ -L "$ARMED" ]; then
        log "petición de rearme de $_name RECHAZADA (MISSION_ARMED): existe ctl/armed; rearme por terminal"
        return 1
    fi
    if ! panel_rearm_reason_ok; then
        log "petición de rearme de $_name RECHAZADA (LATCH_NEEDS_CLI): bloqueo por ${LATCH_REASON:-ilegible}; rearme por terminal con sudo --rearmar"
        return 1
    fi
    log "rearme confirmado por $_name desde el panel (latch ${LATCH_REASON})"
    if ! { [ "$_clock_ok" -eq 1 ] && file_age_ms "$CONTROL_HB" && [ "$AGE_MS" -le $((REARM_HB_MS)) ]; }; then
        log "petición de rearme de $_name IGNORADA: control.hb no es fresco (el control que pide no está vivo)"
        return 1
    fi
    rearm_release "$_name" "desde el panel" || { log "rearme desde el panel FALLIDO: $REARM_ERR_MSG"; return 1; }
    _latched_pulsed=0
    return 0
}

# --- Programa principal ---
mode=loop
reason=
who=
while [ $# -gt 0 ]; do
    case $1 in
        --una-vuelta) mode=once ;;
        --rearmar) mode=rearm ;;
        --confirmado-por)
            [ $# -ge 2 ] || die "falta el NOMBRE tras --confirmado-por" 2
            who=$2; shift ;;
        --disparar)
            [ $# -ge 2 ] || die "falta el MOTIVO tras --disparar" 2
            mode=trip; reason=$2; shift ;;
        --disparar-si-anomalo)
            [ $# -ge 2 ] || die "falta el MOTIVO tras --disparar-si-anomalo" 2
            mode=trip_anomalous; reason=$2; shift ;;
        -h|--ayuda|--help) sed -n '2,/^set -u/p' "$0"; exit 0 ;;
        *) die "argumento desconocido: $1" 2 ;;
    esac
    shift
done

if [ "$mode" != rearm ] && [ -n "$who" ]; then
    die "--confirmado-por solo es válido con --rearmar" 2
fi

to_ms "$CONTROL_MAX_AGE" || die "CONTROL_MAX_AGE inválido: $CONTROL_MAX_AGE" 2
CONTROL_MAX_MS=$REPLY_MS
to_ms "$PANEL_MAX_AGE" || die "PANEL_MAX_AGE inválido: $PANEL_MAX_AGE" 2
PANEL_MAX_MS=$REPLY_MS
to_ms "$REARM_REQ_HB_MAX_S" || die "REARM_REQ_HB_MAX_S inválido: $REARM_REQ_HB_MAX_S" 2
REARM_HB_MS=$REPLY_MS

for _cmd in timeout head stat basename "$MKTEMP"; do
    command -v "$_cmd" >/dev/null 2>&1 || die "falta el comando requerido: $_cmd" 2
done
# Sin pinctrl el bucle no lee el botón ni puede resetear la MCU: mejor no arrancar
# (la misión no ve supervisor listo). Los disparos (--disparar*) no se bloquean:
# deben poder escribir el latch aunque falte pinctrl.
case $mode in
    trip|trip_anomalous) ;;
    *) command -v "$PINCTRL" >/dev/null 2>&1 || die "falta el comando requerido: $PINCTRL" 2 ;;
esac
case $BUTTON_FAIL_LOG_EVERY in
    ''|*[!0-9]*|0) die "BUTTON_FAIL_LOG_EVERY inválido: $BUTTON_FAIL_LOG_EVERY" 2 ;;
esac

# Lanzado a mano (p. ej. --rearmar con sudo) no hereda el EnvironmentFile del
# servicio: se lee solo la línea UAX_RUN_GROUP del fichero de valores (no se
# hace "source": ese fichero también guarda el token del panel).
UAX_DEFAULTS_FILE=${UAX_DEFAULTS_FILE:-/etc/default/uax-robot}
if [ -z "${UAX_RUN_GROUP:-}" ] && [ -r "$UAX_DEFAULTS_FILE" ]; then
    _grp=$(sed -n 's/^UAX_RUN_GROUP=//p' "$UAX_DEFAULTS_FILE" | tail -n 1 | tr -d "\"' ")
    case $_grp in
        ''|*[!A-Za-z0-9_.-]*) ;;  # vacío o con caracteres raros: se ignora (fallo seguro)
        *) UAX_RUN_GROUP=$_grp ;;
    esac
fi

prepare_run_dir

case $mode in
    loop) run_loop ;;
    once) one_lap ;;
    trip) trip "$reason" ;;
    trip_anomalous)
        if armed_present || [ "${SERVICE_RESULT:-success}" != success ]; then
            trip "$reason ${SERVICE_RESULT:-}${EXIT_STATUS:+ estado=$EXIT_STATUS}"
        else
            log "salida limpia de control (sin armed): no se dispara"
        fi ;;
    rearm)
        [ -n "$who" ] || die "--rearmar exige --confirmado-por NOMBRE" 2
        rearm "$who" ;;
esac
exit 0
