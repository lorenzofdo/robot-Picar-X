#!/bin/sh
# Al arrancar la Pi: da un PULSO de reset al MCU de la HAT (GPIO5 bajo
# RESET_PULSE_MS, 10 ms por defecto, y luego alto: el MCU rearranca con PWM a 0),
# pone los pines de dirección de los motores (MOTOR_DIR_PINS, por defecto
# "23 24" = BCM de D4 y D5) como entrada con pull-down y enclava stop.latch con
# motivo BOOT. NO deja el MCU en reset indefinido: el 30-nov-2026 un reset
# mantenido con el supervisor activo dejó girar un motor solo. RESET_HOLD=1
# ya no existe: el script termina con error al arrancar. Solo un rearme manual
# (uax-supervisor.sh --rearmar --confirmado-por NOMBRE) retira el latch.
# PENDIENTE DE VALIDAR EN BANCO; los servicios siguen deshabilitados hasta
# repetir B1-B3 y el ensayo de pérdida de enlace (ruedas en el aire).
# Se ejecuta como root, muy pronto en el arranque (uax-mcu-hold.service).
#
# Directorios (separación de privilegios):
#   UAX_RUN_DIR (/run/uax-robot)  root:root 0755; solo root escribe (stop.latch).
#   UAX_RUN_DIR/ctl               root:UAX_RUN_GROUP 1770; ahí escribe el control.
# Si falta UAX_RUN_GROUP (o el grupo no existe) ctl queda 0755 root: el control
# no puede escribir latidos y por tanto no puede moverse (fallo seguro); se
# registra en el diario.
set -u
RUN_DIR=${UAX_RUN_DIR:-/run/uax-robot}
PINCTRL=${PINCTRL:-pinctrl}
MKTEMP=${MKTEMP:-mktemp}
RESET_PIN=${RESET_PIN:-5}
RESET_PULSE_MS=${RESET_PULSE_MS:-10}
RESET_HOLD=${RESET_HOLD:-0}
case $RESET_HOLD in
    ''|0) ;;
    *) echo "uax-mcu-hold: RESET_HOLD=$RESET_HOLD no está soportado: el reset mantenido se eliminó (incidente 30-nov-2026). Quite RESET_HOLD del EnvironmentFile." >&2; exit 2 ;;
esac
MOTOR_DIR_PINS=${MOTOR_DIR_PINS:-23 24}
CTL_DIR="$RUN_DIR/ctl"
LATCH="$RUN_DIR/stop.latch"

mkdir -p "$RUN_DIR" || { echo "uax-mcu-hold: no se puede crear $RUN_DIR" >&2; exit 2; }
chown 0:0 "$RUN_DIR" 2>/dev/null || true
chmod 0755 "$RUN_DIR" || { echo "uax-mcu-hold: no se pudo fijar 0755 en $RUN_DIR" >&2; exit 2; }

status=0
# Primero el latch: así, aunque pinctrl falle, el control no arrancará.
# mktemp (nombre aleatorio) + mv -f en el directorio raíz, que solo escribe root.
if tmp=$("$MKTEMP" "$RUN_DIR/.stop.latch.XXXXXXXX") \
        && printf 'BOOT %s\n' "$(date '+%Y-%m-%dT%H:%M:%S%z')" > "$tmp" \
        && chmod 0644 "$tmp" && mv -f "$tmp" "$LATCH"; then
    :
else
    [ -z "${tmp:-}" ] || rm -f -- "$tmp"
    status=1
fi
for dir_pin in $MOTOR_DIR_PINS; do
    case $dir_pin in ''|*[!0-9]*) continue ;; esac
    "$PINCTRL" set "$dir_pin" ip pd         || echo "uax-mcu-hold: aviso: no se pudo poner GPIO$dir_pin (dirección) como entrada pd" >&2
done
if ! "$PINCTRL" set "$RESET_PIN" op dl; then
    echo "uax-mcu-hold: pinctrl no pudo poner GPIO$RESET_PIN en bajo" >&2
    status=1
else
    case $RESET_PULSE_MS in ''|*[!0-9]*|????*) pulse_ms=10 ;; *) pulse_ms=$RESET_PULSE_MS ;; esac
    while :; do
        case $pulse_ms in 0?*) pulse_ms=${pulse_ms#0} ;; *) break ;; esac
    done
    sleep "$(printf '%d.%03d' $((pulse_ms / 1000)) $((pulse_ms % 1000)))"
    if ! "$PINCTRL" set "$RESET_PIN" op dh; then
        echo "uax-mcu-hold: pinctrl no pudo liberar GPIO$RESET_PIN tras el pulso" >&2
        status=1
    fi
fi
# Botón USR de la HAT: tras arrancar, GPIO25 queda sin configurar (flotante).
# Con pull-up se lee "hi" suelto y "lo" pulsado (medido el 24-11-2026).
if ! "$PINCTRL" set "${USR_PIN:-25}" ip pu; then
    echo "uax-mcu-hold: aviso: no se pudo poner pull-up en GPIO${USR_PIN:-25} (botón USR)" >&2
fi

# Subdirectorio del control.
if [ -L "$CTL_DIR" ] || { [ -e "$CTL_DIR" ] && [ ! -d "$CTL_DIR" ]; }; then
    rm -rf -- "$CTL_DIR" 2>/dev/null
fi
if mkdir -p -m 0755 "$CTL_DIR"; then
    if [ -n "${UAX_RUN_GROUP:-}" ] && chgrp "$UAX_RUN_GROUP" "$CTL_DIR" 2>/dev/null; then
        chmod 1770 "$CTL_DIR" || status=1
    else
        chmod 0755 "$CTL_DIR"
        echo "uax-mcu-hold: UAX_RUN_GROUP ausente o inválido; $CTL_DIR queda 0755 root y el control no podrá escribir latidos (fallo seguro)" >&2
    fi
else
    echo "uax-mcu-hold: no se puede crear $CTL_DIR" >&2
    status=1
fi

echo "uax-mcu-hold: pulso de reset dado y latch BOOT creado; rearme manual necesario" >&2
exit "$status"
