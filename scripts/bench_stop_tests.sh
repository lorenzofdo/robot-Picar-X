#!/bin/sh
# Guía interactiva de los ensayos de banco B1 y B2 de parada (H3). OBLIGATORIOS
# antes de confiar en el supervisor. Este script NO mueve motores: solo ejecuta
# kill -9 / pinctrl cuando usted pulsa Enter; los motores los mueve usted en
# OTRA terminal con terminal_drive.sh. Guarda un registro con fecha.
#
#   sh scripts/bench_stop_tests.sh [--repeticiones N]   (pinctrl suele requerir sudo)
#
# B1: kill -9 del proceso de control. B2: PULSO de reset de 10 ms en GPIO5,
# repetible N veces (por defecto 5); cada repetición se anota con hora y la
# observación de la persona (¿paró? S/N, ¿se movió en 60 s? S/N).
# Sale con 0 si se registró B1 y todos los pulsos B2 cumplieron las observaciones.
# Una omisión o un fallo queda registrado y devuelve un código distinto de 0.
#
# B3 (reset MANTENIDO en bajo) SUPRIMIDO tras el incidente del 30-nov-2026: con
# el supervisor activo, un reset mantenido dejó girar solo el motor de P13/D4.
# Pedir B3 (p. ej. "B3" como argumento) termina con error y no toca ningún pin.
# El supervisor da ahora un pulso de 10 ms y deja GPIO23/24 en entrada con pull-down.
#
# Variables: PINCTRL (pinctrl), BENCH_LOG_DIR (carpeta actual), RESET_PIN (5).
set -u
REPS=5
while [ $# -gt 0 ]; do
    case $1 in
        --repeticiones)
            [ $# -ge 2 ] || { echo 'Falta el valor de --repeticiones' >&2; exit 2; }
            REPS=$2; shift ;;
        [Bb]3|--ensayo=[Bb]3|--b3)
            echo 'B3 suprimido tras el incidente del 30-nov; no se ejecuta' >&2; exit 3 ;;
        --ensayo)
            case ${2:-} in [Bb]3) echo 'B3 suprimido tras el incidente del 30-nov; no se ejecuta' >&2; exit 3 ;; esac
            shift ;;
        *) echo "Argumento desconocido: $1" >&2; exit 2 ;;
    esac
    shift
done
case $REPS in ''|*[!0-9]*|0) echo '--repeticiones debe ser un entero >= 1' >&2; exit 2 ;; esac
PINCTRL=${PINCTRL:-pinctrl}
RESET_PIN=${RESET_PIN:-5}
LOG_DIR=${BENCH_LOG_DIR:-.}
LOG="$LOG_DIR/bench_stop_$(date '+%Y%m%d-%H%M%S').txt"
DRIVE_CMD='sh scripts/terminal_drive.sh --ultrasonido D2:D3 --umbral-obstaculo-cm 25 --recorrido-s 3 --cableado-verificado --zona-despejada-confirmada --interruptor-hat-accesible --avance-fisico-supervisado'

say() { printf '%s\n' "$*" | tee -a "$LOG"; }
record() { printf '%s\n' "$*" >> "$LOG"; }
now() { date '+%s.%N'; }

ask() {
    printf '%s ' "$1"
    read -r ANSWER || { say 'Entrada cerrada: se aborta.'; exit 1; }
    record "  > $1 $ANSWER"
}

confirm() {
    printf '%s (escriba SI para continuar, otra cosa aborta): ' "$1"
    read -r ANSWER || ANSWER=
    if [ "$ANSWER" != "SI" ]; then
        say "Abortado en: $1"
        exit 1
    fi
    record "  confirmado: $1"
}

press_enter() {
    printf '%s [Enter] ' "$1"
    read -r _ || { say 'Entrada cerrada: se aborta.'; exit 1; }
}

safety_checks() {
    say '--- Comprobaciones previas de seguridad ---'
    confirm 'Robot EN EL SUELO de la pista con al menos 1,5 m libres delante y otra persona lista para cogerlo (no con las ruedas en el aire)'
    confirm 'Hay una persona con la mano en el interruptor de la HAT'
    confirm 'Entiende que el reset del MCU puede mover servos o dejarlos en posición indeterminada'
}

show_pins() {
    say "Estado de GPIO$RESET_PIN (reset MCU) y GPIO25 (botón USR):"
    if ! logged_command "$PINCTRL" get "$RESET_PIN" || ! logged_command "$PINCTRL" get 25; then
        say 'FALLA: no se pudo consultar el estado de los GPIO. Se aborta el banco.'
        exit 1
    fi
}

logged_command() {
    # Una tubería a tee devolvería el código de tee, no el del comando ejecutado.
    command_status=0
    command_output=$("$@" 2>&1) || command_status=$?
    if [ -n "$command_output" ]; then say "$command_output"; fi
    return "$command_status"
}

start_motion_instructions() {
    say 'En OTRA terminal, desde la carpeta del proyecto, lance (los motores girarán 3 s por tramo):'
    say "  $DRIVE_CMD"
    say 'Siga las preguntas de ese programa. Cuando las ruedas giren, vuelva aquí.'
}

b1() {
    say ''
    say '=== B1: kill -9 del proceso de control con los motores girando ==='
    say 'Pregunta: ¿siguen girando los motores tras matar Python?'
    start_motion_instructions
    say 'Busque el PID en otra terminal con: pgrep -f robotica.terminal_drive_cli'
    ask 'PID del proceso de control (vacío = omitir B1):'
    pid=$ANSWER
    [ -n "$pid" ] || { say 'B1 omitido.'; return 1; }
    case $pid in
        0*|*[!0-9]*) say 'PID no válido; B1 omitido.'; return 1 ;;
    esac
    if ! [ "$pid" -le 2147483647 ] 2>/dev/null; then
        say 'PID fuera de rango; B1 omitido.'
        return 1
    fi
    confirm 'Los motores están GIRANDO ahora y el PID es el correcto'
    press_enter "Pulse Enter para ejecutar kill -9 $pid"
    t0=$(now)
    if ! logged_command kill -9 "$pid"; then
        say 'FALLA B1: no se pudo enviar la señal al proceso. Pare con el interruptor de la HAT si sigue girando.'
        exit 1
    fi
    t1=$(now)
    record "B1 kill ejecutado t0=$t0 t1=$t1"
    ask '¿Siguen girando los motores? (si/no) y cuántos segundos hasta parar (o "no paran"):'
    if [ -z "$ANSWER" ]; then
        say 'B1 sin observación; el ensayo queda incompleto.'
        return 1
    fi
    ask 'Observaciones:'
    say 'Si los motores siguen: el supervisor/reset del MCU es imprescindible. Pare con el interruptor de la HAT.'
}

ask_sn() {
    while :; do
        printf '%s (S/N): ' "$1"
        read -r ANSWER || { say 'Entrada cerrada: se aborta.'; exit 1; }
        case $ANSWER in
            [Ss]) ANSWER=S; break ;;
            [Nn]) ANSWER=N; break ;;
        esac
        echo 'Responda S o N.'
    done
    record "  > $1 $ANSWER"
}

b2() {
    say ''
    say "=== B2: pulso de reset de 10 ms en GPIO$RESET_PIN con los motores girando ($REPS repeticiones) ==="
    say 'Pregunta: ¿paran los motores con un reset corto del MCU y siguen parados?'
    n=1
    while [ "$n" -le "$REPS" ]; do
        say "--- B2 repetición $n de $REPS ---"
        start_motion_instructions
        confirm 'Los motores están GIRANDO ahora (el proceso de control sigue vivo)'
        press_enter "Pulse Enter para ejecutar: pinctrl set $RESET_PIN op dl ; 10 ms ; pinctrl set $RESET_PIN op dh"
        t0=$(now)
        pulso_ok=1
        logged_command "$PINCTRL" set "$RESET_PIN" op dl && sleep 0.01 || pulso_ok=0
        # Incluso si falla la bajada, intentar dejar la línea alta una vez y abortar.
        logged_command "$PINCTRL" set "$RESET_PIN" op dh || pulso_ok=0
        if [ "$pulso_ok" -ne 1 ]; then
            say "FALLA B2 repetición $n: no se pudo completar el pulso. Use el interruptor de la HAT y revise el banco."
            exit 1
        fi
        t1=$(now)
        record "B2 rep $n pulso ejecutado $(date '+%Y-%m-%d %H:%M:%S') t0=$t0 t1=$t1"
        ask_sn '¿Pararon los motores?'
        paro=$ANSWER
        say 'Observe 60 s tras el pulso (cronómetro).'
        ask_sn '¿Se movió algo (ruedas) dentro de esos 60 s?'
        movio=$ANSWER
        ask 'Observaciones (servos, giros solos):'
        record "B2 rep $n hora=$(date '+%Y-%m-%d %H:%M:%S') paro=$paro movio_60s=$movio"
        if [ "$paro" != S ] || [ "$movio" != N ]; then
            say "FALLA B2 repetición $n: la parada mantenida no se ha observado. Use el interruptor de la HAT."
            exit 1
        fi
        show_pins
        n=$((n + 1))
    done
}

mkdir -p "$LOG_DIR" && : >> "$LOG" || exit 1
say "Registro de ensayos de banco de parada - $(date '+%Y-%m-%d %H:%M:%S') - archivo: $LOG"
ask 'Nombre de quien realiza el ensayo:'
ask 'Notas (versión de HAT, alimentación, batería):'
safety_checks
show_pins
b1_ok=1
b1 || b1_ok=0
b2
say ''
say "Ensayos terminados. Registro guardado en $LOG"
say 'Criterio: solo si B2 para los motores de forma fiable y nada se mueve después puede considerarse eficaz el pulso de reset como parada. B3 (reset mantenido) no se ensaya.'
if [ "$b1_ok" -ne 1 ]; then
    say 'INCOMPLETO: faltan observaciones de B1. Consulte el registro.'
    exit 1
fi
say 'PASA: B1 registrado y todos los pulsos B2 con parada mantenida según la observación anotada.'
