#!/bin/sh
# Recoge las evidencias de la sesión con el robot en un solo archivo.
# Solo lee: no mueve motores ni servos y no usa sudo por sí mismo.
set -eu

REPO=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)

ayuda() {
    cat <<'AYUDA'
recoger_evidencias.sh - recoge las evidencias de la sesión con el robot.

Uso:
  sh scripts/recoger_evidencias.sh sistema    [--salida CARPETA]
  sh scripts/recoger_evidencias.sh empaquetar [--salida CARPETA] [--nombre NOMBRE]
  sh scripts/recoger_evidencias.sh --help

Modos:
  sistema     Crea CARPETA/AAAAMMDD-HHMMSS-sistema/ con un .txt por comando
              (versión del sistema, modelo de Pi, temperatura, red, disco,
              servicios uax-supervisor, uax-mcu-hold y uax-h4, git, modelos,
              journal del arranque actual de esos servicios y lista de
              arranques...) y un RESUMEN.txt con OK/FALLO por comando. Si un
              comando falla o no existe, lo anota y sigue.
  empaquetar  Crea CARPETA/NOMBRE-AAAAMMDD-HHMMSS.tar.gz con: las carpetas
              previas de CARPETA, datos/, mediciones_*.csv,
              calibracion_grises.json, los registros bench_stop_*.txt y las
              fotos de misión y búsqueda (capturas/mision, capturas/busqueda).
              Antes guarda una carpeta AAAAMMDD-HHMMSS-journal con
              `journalctl -b -u uax-supervisor -u uax-mcu-hold -u uax-h4`
              y `journalctl --list-boots` (qué pasó si la Pi se reinició).
              Imprime la ruta, el tamaño y el comando scp.

Opciones:
  --salida CARPETA  Dónde guardar (por defecto: evidencias). Si es relativa,
                    se cuenta desde la carpeta del repositorio.
  --nombre NOMBRE   Prefijo del paquete (por defecto: sesion-h4-AAAA-MM-DD).

Copiar a un USB (sin portátil):
  sh scripts/recoger_evidencias.sh empaquetar --salida /media/<usuario>/<USB>
  sync        (espere a que termine antes de quitar el USB)
  Con --salida en /media/... o /mnt/... solo se escribe el .tar.gz en el
  USB: las carpetas previas y el journal se toman de evidencias/ del
  repositorio (no se empaqueta el resto del contenido del USB). El script
  ejecuta sync al terminar, pero repetirlo no hace daño.

Seguridad y tamaño:
  - Nunca se incluye /etc/default/uax-robot, ningún *.env (p. ej.
    datos/sesion.env) ni app_usuarios.json. Si un archivo a empaquetar
    contiene el valor literal de UAX_PANEL_TOKEN o UAX_API_KEY de
    datos/sesion.env o algo con forma de clave (AIza..., sk-...), se EXCLUYE.
    Si contiene UAX_PANEL_TOKEN=, UAX_API_KEY= o una URL del panel con la
    clave (?clave=...), se incluye una COPIA con la clave censurada
    (CENSURADO) y se avisa; el original no se toca.
  - Se excluyen models/*.tflite, models/*/model.tflite y dataset/ por tamaño: las fotos de dataset/
    se pasan aparte.
  - Variables útiles: PI_HOST (usuario@host del scp; por
    defecto admin@IP de hostname -I, impreso junto a admin@raspberrypi.local),
    UAX_PYTHON (intérprete de Python) y BENCH_LOG_DIR
    (carpeta de los registros de bench_stop_tests.sh).
AYUDA
}

error() { printf 'Error: %s\n' "$*" >&2; exit 2; }

MODO=
SALIDA=evidencias
NOMBRE=sesion-h4-$(date +%Y-%m-%d)
while [ $# -gt 0 ]; do
    case $1 in
        -h|--help|ayuda) ayuda; exit 0 ;;
        sistema|empaquetar)
            [ -z "$MODO" ] || error "solo se admite un modo"
            MODO=$1 ;;
        --salida)
            [ $# -ge 2 ] && [ -n "$2" ] || error "--salida necesita un valor"
            SALIDA=$2; shift ;;
        --nombre)
            [ $# -ge 2 ] && [ -n "$2" ] || error "--nombre necesita un valor"
            NOMBRE=$2; shift ;;
        *) error "argumento desconocido: $1 (pruebe --help)" ;;
    esac
    shift
done
[ -n "$MODO" ] || { ayuda >&2; exit 2; }
case $NOMBRE in */*|*..*) error "--nombre no puede contener / ni .." ;; esac
case $SALIDA in /*) ;; *) SALIDA=$REPO/$SALIDA ;; esac
SELLO=$(date '+%Y%m%d-%H%M%S')

# ---------------------------------------------------------------- sistema
DEST=
RESUMEN=

have() { command -v "$1" >/dev/null 2>&1; }

# run ARCHIVO comando args... : guarda "$ comando" y la salida en ARCHIVO.txt.
run() {
    nombre=$1; shift
    fichero=$DEST/$nombre.txt
    printf '$ %s\n' "$*" > "$fichero"
    if "$@" >> "$fichero" 2>&1; then
        printf 'OK     %s\n' "$nombre" >> "$RESUMEN"
    else
        rc=$?
        printf '[FALLO: código de salida %s]\n' "$rc" >> "$fichero"
        printf 'FALLO  %s (código %s)\n' "$nombre" "$rc" >> "$RESUMEN"
    fi
}

omitir() { printf 'OMITIDO %s (%s no existe)\n' "$1" "$2" >> "$RESUMEN"; }
# run_si COMANDO ARCHIVO comando args... : solo si COMANDO existe.
run_si() {
    req=$1; shift
    if have "$req"; then run "$@"; else omitir "$1" "$req"; fi
}

f_modelo() { tr -d '\0' < /proc/device-tree/model; echo; }
f_versiones() {
    "${UAX_PYTHON:-python3}" -c '
import importlib
for m in ("ai_edge_litert", "numpy", "PIL"):
    try:
        x = importlib.import_module(m)
        print(m, getattr(x, "__version__", "(sin __version__)"))
    except Exception as e:
        print(m, "no disponible:", e)
'
}
f_servicios() { systemctl is-active uax-supervisor.service uax-mcu-hold.service uax-h4.service; }
f_estado() {
    tmp=$DEST/.estado.tmp
    systemctl status --no-pager uax-supervisor.service uax-mcu-hold.service uax-h4.service > "$tmp" 2>&1 || true
    head -30 "$tmp"; rm -f "$tmp"
}
# Journal del arranque actual de los servicios del robot y lista de arranques (reinicios, cortes de luz).
guardar_journal() {
    run_si journalctl journal-servicios journalctl -b -u uax-supervisor -u uax-mcu-hold -u uax-h4 --no-pager
    run_si journalctl journal-arranques journalctl --list-boots --no-pager
}
f_modelos_ls() { ls -la "$REPO/models"; }
# Hay algún modelo en models/*.tflite o models/*/model.tflite (ls falla si UN patrón no casa).
hay_modelos() {
    for f in "$REPO"/models/*.tflite "$REPO"/models/*/model.tflite; do
        [ -f "$f" ] && return 0
    done
    return 1
}
f_modelos_sha() {
    for f in "$REPO"/models/*.tflite "$REPO"/models/*/model.tflite; do
        [ -f "$f" ] && sha256sum "$f"
    done
    return 0
}
f_run_ls() { ls -la /run/uax-robot /run/uax-robot/ctl; }

modo_sistema() {
    DEST=$SALIDA/$SELLO-sistema
    mkdir -p "$DEST"
    RESUMEN=$DEST/RESUMEN.txt
    : > "$RESUMEN"
    run os-release cat /etc/os-release
    run issue cat /boot/firmware/issue.txt
    run uname uname -a
    run modelo-pi f_modelo
    run python-version python3 --version
    run_si robot_hat robot-hat-info robot_hat info
    run versiones-python f_versiones
    run git-commit git -C "$REPO" rev-parse HEAD
    run git-status git -C "$REPO" status --short
    run_si vcgencmd temperatura vcgencmd measure_temp
    run_si vcgencmd throttled vcgencmd get_throttled
    run ip-direcciones hostname -I
    run ip-ruta ip route show default
    run disco df -h /
    run memoria free -h
    if [ -d "$REPO/models" ]; then
        run models-ls f_modelos_ls
        if hay_modelos; then
            run models-sha256 f_modelos_sha
        else
            omitir models-sha256 "models/*.tflite ni models/*/model.tflite"
        fi
    else
        omitir models-ls "$REPO/models"
    fi
    run_si systemctl servicios-activos f_servicios
    run_si systemctl servicios-estado f_estado
    if [ -d /run/uax-robot ]; then
        run run-uax-robot f_run_ls
    else
        omitir run-uax-robot /run/uax-robot
    fi
    run_si pinctrl pinctrl-lectura pinctrl get 5,25,26
    guardar_journal
    printf 'Evidencias del sistema guardadas en: %s\n' "$DEST"
    printf 'Resumen (%s):\n' "$RESUMEN"
    cat "$RESUMEN"
}

# -------------------------------------------------------------- empaquetar
LISTA=
CENSURADOS=

SECRETOS=

# valor_secreto CLAVE: valor de CLAVE= en datos/sesion.env (sin comillas ni espacios).
valor_secreto() {
    [ -f "$REPO/datos/sesion.env" ] || return 0
    v=
    while IFS= read -r linea || [ -n "$linea" ]; do
        case $linea in "$1"=*) v=${linea#*=} ;; esac
    done < "$REPO/datos/sesion.env"
    printf '%s' "$v" | tr -d "\"' \r"
}

# preparar_secretos: archivo con los valores literales de UAX_PANEL_TOKEN y
# UAX_API_KEY (solo si tienen 8+ caracteres, para no excluir todo por un "k").
preparar_secretos() {
    SECRETOS=$(mktemp "${TMPDIR:-/tmp}/evidencias-sec.XXXXXX")
    for clave in UAX_PANEL_TOKEN UAX_API_KEY; do
        v=$(valor_secreto "$clave")
        [ ${#v} -ge 8 ] && printf '%s\n' "$v" >> "$SECRETOS"
    done
    return 0
}

# anadir_archivo RUTA: la apunta en LISTA salvo .tflite, .env o secretos.
anadir_archivo() {
    [ -f "$1" ] || return 0
    case $1 in
        *.tflite) return 0 ;;
        *.env|*/app_usuarios.json|app_usuarios.json)
            printf 'AVISO: se EXCLUYE %s (configuración con claves o usuarios)\n' "$1" >&2
            return 0 ;;
    esac
    if grep -qIE 'AIza[0-9A-Za-z_-]{20,}|sk-[A-Za-z0-9]{20,}' "$1" 2>/dev/null; then
        printf 'AVISO: se EXCLUYE %s (contiene algo con forma de clave: AIza... o sk-...)\n' "$1" >&2
        return 0
    fi
    if [ -s "$SECRETOS" ] && grep -qIF -f "$SECRETOS" "$1" 2>/dev/null; then
        printf 'AVISO: se EXCLUYE %s (contiene el valor de UAX_PANEL_TOKEN o UAX_API_KEY)\n' "$1" >&2
        return 0
    fi
    if grep -qIE 'UAX_(PANEL_TOKEN|API_KEY)=|[?&]clave=[A-Za-z0-9_-]{16,}' "$1" 2>/dev/null; then
        # Se empaqueta una copia censurada (misma ruta relativa) en vez de perder el log entero.
        copia=$CENSURADOS/$1
        mkdir -p "$(dirname "$copia")"
        sed -E -e 's/(UAX_(PANEL_TOKEN|API_KEY)=).*/\1CENSURADO/' \
               -e 's/([?&]clave=)[A-Za-z0-9_-]{16,}/\1CENSURADO/g' "$1" > "$copia"
        printf 'AVISO: %s contenía una clave (UAX_PANEL_TOKEN, UAX_API_KEY o ?clave=): se incluye censurada (CENSURADO)\n' "$1" >&2
        printf '%s\n' "$copia" >> "$LISTA"
        return 0
    fi
    printf '%s\n' "$1" >> "$LISTA"
}

anadir_arbol() {
    [ -d "$1" ] || return 0
    find "$1" -type f | while IFS= read -r f; do anadir_archivo "$f"; done
}

# Carpeta de la que se toman las carpetas previas (sistema, journal): con --salida en un USB
# (/media, /mnt) es evidencias/ del repositorio, para no empaquetar el resto del USB.
origen_previas() {
    case $SALIDA in
        /media/*|/mnt/*) printf '%s\n' "$REPO/evidencias" ;;
        *) printf '%s\n' "$SALIDA" ;;
    esac
}

modo_empaquetar() {
    mkdir -p "$SALIDA"
    PREVIAS=$(origen_previas)
    # Instantánea del journal (solo lectura) dentro de las carpetas previas: entra en el paquete.
    if have journalctl; then
        DEST=$PREVIAS/$SELLO-journal
        mkdir -p "$DEST"
        RESUMEN=$DEST/RESUMEN.txt
        : > "$RESUMEN"
        guardar_journal
    else
        echo 'AVISO: journalctl no existe en este equipo: el paquete va sin journal de los servicios.' >&2
    fi
    cd "$REPO"
    LISTA=$(mktemp "${TMPDIR:-/tmp}/evidencias.XXXXXX")
    CENSURADOS=.censurados.$$
    trap 'rm -rf "$LISTA" "$CENSURADOS" "$SECRETOS"' EXIT
    preparar_secretos
    for d in "$PREVIAS"/*/; do anadir_arbol "${d%/}"; done
    anadir_arbol datos
    for f in mediciones_*.csv calibracion_grises.json; do anadir_archivo "$f"; done
    for f in "${BENCH_LOG_DIR:-.}"/bench_stop_*.txt; do anadir_archivo "$f"; done
    anadir_arbol capturas/mision
    anadir_arbol capturas/busqueda
    if [ ! -s "$LISTA" ]; then
        echo "No hay nada que empaquetar (¿ejecutó antes el modo sistema o las mediciones?)." >&2
        exit 1
    fi
    PAQUETE=$SALIDA/$NOMBRE-$SELLO.tar.gz
    tar -czf "$PAQUETE" --transform "s|^$CENSURADOS/||" --transform "s|^/||" -T "$LISTA"
    TAM=$(du -h "$PAQUETE" | cut -f1)
    printf 'Archivos incluidos: %s\n' "$(wc -l < "$LISTA" | tr -d ' ')"
    printf 'Paquete: %s\n' "$PAQUETE"
    printf 'Tamaño: %s\n' "$TAM"
    case $SALIDA in
        /media/*|/mnt/*)
            if have sync && sync; then
                echo 'sync hecho: ya puede retirar el USB (expúlselo antes si el escritorio lo ofrece).'
            else
                echo 'AVISO: no se pudo ejecutar sync: escriba sync y espere antes de quitar el USB.' >&2
            fi ;;
    esac
    echo 'No incluidos por tamaño: models/*.tflite y dataset/ (las fotos de dataset/ se pasan aparte).'
    echo 'Para traerlo a su portátil, ejecute EN EL PORTÁTIL:'
    if [ -n "${PI_HOST:-}" ]; then
        printf '  scp %s:%s .\n' "$PI_HOST" "$PAQUETE"
    else
        ip_pi=$(hostname -I 2>/dev/null | cut -d' ' -f1 || true)
        [ -z "$ip_pi" ] || printf '  scp admin@%s:%s .\n' "$ip_pi" "$PAQUETE"
        printf '  scp admin@raspberrypi.local:%s .   (alternativa; PI_HOST=usuario@host fija otro destino)\n' "$PAQUETE"
    fi
}

case $MODO in
    sistema) modo_sistema ;;
    empaquetar) modo_empaquetar ;;
esac
