#!/bin/sh
# Apoyo a la sesión de correcciones (banco del 10-dic). sh POSIX, sin secretos.
# NO mueve motores ni toca GPIO (solo "pinctrl get"); no lee el token.
#
#   sh scripts/sesion_correcciones.sh preparar --dia AAAA-MM-DD
#   sh scripts/sesion_correcciones.sh ensayo --dia D --id E1..E7 --rep N --accion TEXTO
#   sh scripts/sesion_correcciones.sh recoger --dia D [--desde AAAA-MM-DDTHH:MM]
#
# preparar: crea sesiones/<dia>/{sistema,banco,modelo,panel,video} y guarda en
#   sistema/ el estado del árbol, hashes, servicios, claves permitidas de
#   /etc/default/uax-robot (nunca el token), pines, reloj y alimentación.
# ensayo:   añade una fila a banco/ensayos_banco.csv (pide por teclado lo que no
#   se puede medir). NO PASA si hubo movimiento, se usó el interruptor o
#   t_parada > 2 s (> 0,5 s si la acción contiene PARADA o BOTON).
# recoger:  copia registros modificados desde --desde (por defecto el inicio del
#   día) y el journal del supervisor; más los del 30-nov por la tarde.
# Variables (pruebas): UAX_INSTALL_DIR, UAX_ENV_FILE, UAX_JOURNAL_DIR.
set -u

ROOT=$(cd "$(dirname "$0")/.." && pwd)
INSTALL_DIR=${UAX_INSTALL_DIR:-/usr/local/lib/uax-robot}
ENV_FILE=${UAX_ENV_FILE:-/etc/default/uax-robot}
JOURNAL_DIR=${UAX_JOURNAL_DIR:-/var/log/journal}
ENV_KEYS='^(RESET_HOLD|RESET_PIN|MOTOR_DIR_PINS|PANEL_MAX_AGE|CONTROL_MAX_AGE|LOOP_INTERVAL|USR_PIN|LED_PIN)='
NA='no disponible'

if [ -t 1 ]; then RED=$(printf '\033[31m'); OFF=$(printf '\033[0m'); else RED=; OFF=; fi
red() { printf '%s%s%s\n' "$RED" "$*" "$OFF"; }
die() { echo "Error: $*" >&2; exit 2; }
have() { command -v "$1" >/dev/null 2>&1; }

usage() { sed -n 2,15p "$0" | sed 's/^# \{0,1\}//'; exit 2; }

valid_day() {
    case $1 in
        [0-9][0-9][0-9][0-9]-[0-1][0-9]-[0-3][0-9]) return 0 ;;
    esac
    return 1
}

# capture FICHERO CMD...: guarda la salida o "no disponible"; nunca aborta.
capture() {
    out=$1; shift
    if have "$1" && "$@" > "$out.tmp" 2>&1; then
        mv "$out.tmp" "$out"
    else
        rm -f "$out.tmp"
        echo "$NA" > "$out"
    fi
}

sha_of() {
    if have sha256sum; then sha256sum "$1" | cut -d' ' -f1
    elif have shasum; then shasum -a 256 "$1" | cut -d' ' -f1
    else echo "$NA"; fi
}

tree_state() {   # LIMPIO / MODIFICADO (ignora sesiones/ y datos/, que genera este script)
    if ! have git; then echo MODIFICADO; return; fi
    st=$(git -C "$ROOT" status --porcelain -- . ':(exclude)sesiones' ':(exclude)datos' 2>/dev/null) || { echo MODIFICADO; return; }
    if [ -z "$st" ]; then echo LIMPIO; else echo MODIFICADO; fi
}

# ---------------------------------------------------------------- preparar
cmd_preparar() {
    dia=
    while [ $# -gt 0 ]; do
        case $1 in --dia) [ $# -ge 2 ] || die 'falta valor de --dia'; dia=$2; shift ;; *) die "argumento desconocido: $1" ;; esac
        shift
    done
    valid_day "$dia" || die '--dia AAAA-MM-DD obligatorio'
    base="$ROOT/sesiones/$dia"
    for d in sistema banco modelo panel video; do mkdir -p "$base/$d" || die "no se pudo crear $base/$d"; done
    sis="$base/sistema"
    resumen="$sis/resumen.txt"
    : > "$resumen"
    note() { echo "$*" >> "$resumen"; }
    bad=0

    capture "$sis/git_head.txt" git -C "$ROOT" rev-parse HEAD
    capture "$sis/git_status.txt" git -C "$ROOT" status --porcelain
    capture "$sis/git_diff_stat.txt" git -C "$ROOT" diff --stat
    if [ "$(tree_state)" = LIMPIO ]; then
        note 'arbol: LIMPIO'; echo 'arbol: LIMPIO'
    else
        red 'ATENCION: el árbol de git NO está limpio (hay cambios sin confirmar).'
        note 'arbol: MODIFICADO (NO limpio)'; bad=1
    fi

    # hashes del supervisor: repo frente a instalado
    : > "$sis/sha256_supervisor.txt"
    coinciden=1; hay=0
    for f in "$ROOT"/deploy/supervisor/*.sh; do
        [ -f "$f" ] || continue
        n=$(basename "$f"); h=$(sha_of "$f")
        echo "repo       $h  $n" >> "$sis/sha256_supervisor.txt"
        inst="$INSTALL_DIR/$n"
        if [ -f "$inst" ]; then
            hi=$(sha_of "$inst"); hay=1
            echo "instalado  $hi  $n" >> "$sis/sha256_supervisor.txt"
            [ "$h" = "$hi" ] || coinciden=0
        fi
    done
    if [ "$hay" -eq 0 ]; then
        echo "instalado: $NA" >> "$sis/sha256_supervisor.txt"
        note "hashes supervisor: instalado $NA"
    elif [ "$coinciden" -eq 1 ]; then
        echo 'COINCIDEN' >> "$sis/sha256_supervisor.txt"; note 'hashes supervisor: COINCIDEN'; echo 'Supervisor repo/instalado: COINCIDEN'
    else
        echo 'NO COINCIDEN — no empezar' >> "$sis/sha256_supervisor.txt"
        note 'hashes supervisor: NO COINCIDEN — no empezar'; red 'Supervisor repo/instalado: NO COINCIDEN — no empezar'; bad=1
    fi

    # servicios
    : > "$sis/systemd.txt"
    if have systemctl; then
        for u in uax-supervisor uax-mcu-hold; do
            en=$(systemctl is-enabled "$u" 2>&1 | head -n1); ac=$(systemctl is-active "$u" 2>&1 | head -n1)
            echo "$u is-enabled=${en:-$NA} is-active=${ac:-$NA}" >> "$sis/systemd.txt"
        done
    else
        echo "systemctl: $NA" > "$sis/systemd.txt"
    fi

    # solo claves permitidas de la configuración; nunca el token
    if have sudo && sudo grep -E "$ENV_KEYS" "$ENV_FILE" > "$sis/uax_robot_claves.txt" 2>/dev/null; then
        :
    else
        [ -s "$sis/uax_robot_claves.txt" ] || echo "$NA" > "$sis/uax_robot_claves.txt"
    fi
    if grep -E '^RESET_HOLD=' "$sis/uax_robot_claves.txt" 2>/dev/null | grep -Evq '^RESET_HOLD=["'"'"']?0?["'"'"']?[[:space:]]*$'; then
        red 'AVISO GRAVE: RESET_HOLD distinto de 0 en la configuración (reset mantenido: causó el incidente del 30-nov). No empezar.'
        note 'AVISO GRAVE: RESET_HOLD activo'; bad=1
    fi

    capture "$sis/pinctrl.txt" pinctrl get 5,23,24,25,26
    capture "$sis/timedatectl.txt" timedatectl
    if grep -qi 'synchronized: yes' "$sis/timedatectl.txt" 2>/dev/null; then
        note 'reloj: sincronizado'
    else
        red 'AVISO: el reloj NO consta como sincronizado (o timedatectl no disponible).'
        note 'reloj: NO sincronizado / no disponible'
    fi
    if [ -d "$JOURNAL_DIR" ]; then echo 'diario persistente: SI' > "$sis/journal_persistente.txt"
    else echo 'diario persistente: NO' > "$sis/journal_persistente.txt"; red 'AVISO: no hay diario persistente (journal solo en RAM).'; fi
    capture "$sis/throttled.txt" vcgencmd get_throttled
    { echo "utc:   $(date -u)"; echo "local: $(date)"; } > "$sis/fecha.txt"

    echo "Estado guardado en $sis"
    if [ "$bad" -ne 0 ]; then red 'HAY AVISOS: revise sistema/resumen.txt antes de empezar.'; return 1; fi
    return 0
}

# ------------------------------------------------------------------ ensayo
csv() {  # cita un campo CSV
    printf '"%s"' "$(printf '%s' "$1" | tr '\r\n' '  ' | sed 's/"/""/g')"
}

read_line() { read -r LINE || die 'entrada cerrada'; }

ask_num() {
    while :; do
        printf '%s: ' "$1"; read_line
        v=$(printf '%s' "$LINE" | tr ',' '.')
        case $v in ''|*[!0-9.]*|*.*.*|.|*.) ;; *) NUM=$v; return ;; esac
        echo 'Escriba un número >= 0 (p. ej. 0,8).'
    done
}

ask_sn() {
    while :; do
        printf '%s (S/N): ' "$1"; read_line
        case $LINE in [Ss]) SN=S; return ;; [Nn]) SN=N; return ;; esac
        echo 'Responda S o N.'
    done
}

cmd_ensayo() {
    dia=; id=; rep=; accion=
    while [ $# -gt 0 ]; do
        [ $# -ge 2 ] || die "falta valor de $1"
        case $1 in
            --dia) dia=$2 ;; --id) id=$2 ;; --rep) rep=$2 ;; --accion) accion=$2 ;;
            *) die "argumento desconocido: $1" ;;
        esac
        shift 2
    done
    valid_day "$dia" || die '--dia AAAA-MM-DD obligatorio'
    case $id in E[1-7]) ;; *) die '--id debe ser E1..E7' ;; esac
    case $rep in ''|*[!0-9]*|0) die '--rep debe ser un entero >= 1' ;; esac
    [ -n "$accion" ] || die '--accion obligatoria'

    dir="$ROOT/sesiones/$dia/banco"; mkdir -p "$dir" || die 'no se pudo crear banco/'
    csvf="$dir/ensayos_banco.csv"
    if [ ! -s "$csvf" ]; then
        echo 'id,rep,hora_utc,sha,arbol,supervisor,accion,t_parada_s,movimiento_60s,gpio_5_23_24,proceso_vivo,interruptor_usado,video,resultado,notas' > "$csvf"
    fi

    printf 'Ensayo %s rep %s: %s\nHaga la acción y pulse Enter justo después de disparar... ' "$id" "$rep" "$accion"
    read_line
    hora=$(date -u '+%Y-%m-%dT%H:%M:%SZ')
    sha=$(git -C "$ROOT" rev-parse HEAD 2>/dev/null) || sha=$NA
    arbol=$(tree_state)
    if have systemctl && [ "$(systemctl is-active uax-supervisor 2>/dev/null | head -n1)" = active ]; then sup=activo; else sup=inactivo; fi
    gpio=$(pinctrl get 5,23,24 2>/dev/null | tr '\n' '|' | sed 's/|$//; s/|/ | /g') || gpio=
    [ -n "$gpio" ] || gpio=$NA
    if have pgrep && pgrep -f robotica 2>/dev/null | grep -qvx "$$"; then vivo=S; else vivo=N; fi

    ask_num 't_parada_s (segundos hasta rueda parada)'; tp=$NUM
    ask_sn '¿Hubo movimiento en los 60 s siguientes?'; mov=$SN
    ask_sn '¿Se usó el interruptor de la HAT?'; sw=$SN
    printf 'Nombre del vídeo (o vacío): '; read_line; video=$LINE
    printf 'Notas: '; read_line; notas=$LINE

    limite=2
    case $accion in *PARADA*|*BOTON*|*BOTÓN*) limite=0.5 ;; esac
    if [ "$mov" = S ] || [ "$sw" = S ] || awk -v t="$tp" -v l="$limite" 'BEGIN{exit !(t>l)}'; then res='NO PASA'; else res=PASA; fi

    {
        csv "$id"; printf ,; csv "$rep"; printf ,; csv "$hora"; printf ,; csv "$sha"; printf ,
        csv "$arbol"; printf ,; csv "$sup"; printf ,; csv "$accion"; printf ,; csv "$tp"; printf ,
        csv "$mov"; printf ,; csv "$gpio"; printf ,; csv "$vivo"; printf ,; csv "$sw"; printf ,
        csv "$video"; printf ,; csv "$res"; printf ,; csv "$notas"; printf '\n'
    } >> "$csvf"
    echo "Resultado: $res (anotado en $csvf)"
    [ "$res" = PASA ] || red 'NO PASA: no continuar sin consultar.'
    return 0
}

# ------------------------------------------------------------------ recoger
# copy_new ORIGEN DESTINO_REL [find-test...]: copia ficheros nuevos conservando la ruta.
copy_new() {
    src=$1; rel=$2; shift 2
    [ -e "$src" ] || return 0
    find "$src" -type f -newermt "$DESDE" "$@" \
        ! -iname '*.env' ! -iname '.env*' ! -iname '*key*' ! -iname '*token*' ! -iname '*secret*' \
        ! -iname '*.pt' ! -iname '*.pth' ! -iname '*.onnx' ! -iname '*.tflite' ! -iname '*.h5' \
        ! -iname '*.pkl' ! -iname '*.safetensors' ! -iname '*.pem' -print 2>/dev/null |
    while IFS= read -r f; do
        r=${f#"$ROOT"/}
        mkdir -p "$OUT/$(dirname "$r")" && cp -p "$f" "$OUT/$r" && echo "  $r"
    done
}

cmd_recoger() {
    dia=; desde=
    while [ $# -gt 0 ]; do
        [ $# -ge 2 ] || die "falta valor de $1"
        case $1 in --dia) dia=$2 ;; --desde) desde=$2 ;; *) die "argumento desconocido: $1" ;; esac
        shift 2
    done
    valid_day "$dia" || die '--dia AAAA-MM-DD obligatorio'
    if [ -z "$desde" ]; then desde="${dia}T00:00"; fi
    case $desde in
        [0-9][0-9][0-9][0-9]-[0-1][0-9]-[0-3][0-9]T[0-2][0-9]:[0-5][0-9]) ;;
        *) die '--desde debe ser AAAA-MM-DDTHH:MM' ;;
    esac
    DESDE=$(printf '%s' "$desde" | tr 'T' ' ')
    base="$ROOT/sesiones/$dia"
    mkdir -p "$base/sistema" || die 'no se pudo crear sesiones'
    OUT=$base
    D="$ROOT/datos"
    echo "Copiando a $base lo modificado desde $DESDE"
    copy_new "$D/ensayos" datos/ensayos
    copy_new "$D/telemetria" datos/telemetria
    copy_new "$D/misiones" datos/misiones \( -name informe.html -o -name resumen.json \)
    copy_new "$D/informes_api.jsonl" datos
    copy_new "$D/incidencias" datos/incidencias

    if have journalctl && journalctl -u uax-supervisor --since "$DESDE" --no-pager > "$base/sistema/journal_uax-supervisor.txt" 2>&1; then
        echo '  journal de uax-supervisor guardado'
    else
        echo "$NA" > "$base/sistema/journal_uax-supervisor.txt"; echo "  journal: $NA"
    fi

    # evidencia pendiente del 30-nov por la tarde (sin filtro de fecha)
    DESDE='1970-01-02 00:00'
    OUT=$base/h3_30nov_tarde
    for f in "$D"/ensayos/*20261130-1[4-9]* "$D"/telemetria/*20261130-1[4-9]*; do
        [ -e "$f" ] && copy_new "$f" x
    done
    [ -d "$OUT" ] && echo '  (30-nov tarde copiado a h3_30nov_tarde/)'
    echo 'Recogida terminada.'
}

[ $# -ge 1 ] || usage
sub=$1; shift
case $sub in
    preparar) cmd_preparar "$@" ;;
    ensayo) cmd_ensayo "$@" ;;
    recoger) cmd_recoger "$@" ;;
    *) usage ;;
esac
