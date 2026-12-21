#!/bin/sh
# Prueba de la API externa: (a) llamada real y (b) timeout forzado (--timeout-s 0.01).
# Uso: sh scripts/prueba_api.sh [--foto RUTA] [--distancia-cm X]
# Sin --foto usa la más reciente de capturas/mision/; sin --distancia-cm usa la última distance_cm
# válida de los logs de datos/ensayos/ (o la pide). Salidas en datos/api/. No mueve el robot.
# Variables inyectables (pruebas): EXTERNAL_SH, PYTHON_BIN, SESION_ENV, DATOS_DIR.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
EXTERNAL_SH=${EXTERNAL_SH:-$project_dir/scripts/external_report.sh}
PYTHON_BIN=${PYTHON_BIN:-python3}
DATOS_DIR=${DATOS_DIR:-$project_dir/datos}
SESION_ENV=${SESION_ENV:-$DATOS_DIR/sesion.env}
CAPTURAS_DIR=${CAPTURAS_DIR:-$project_dir/capturas/mision}

foto=""; distancia=""
while [ $# -gt 0 ]; do
    case $1 in
        --foto|--distancia-cm)
            [ $# -ge 2 ] || { echo "Falta el valor tras $1." >&2; exit 2; }
            if [ "$1" = --foto ]; then foto=$2; else distancia=$2; fi
            shift 2 ;;
        -h|--help)
            echo "Uso: sh scripts/prueba_api.sh [--foto RUTA] [--distancia-cm X]"
            echo "Llamada real a la API y llamada con timeout forzado; guarda ambas en datos/api/."
            exit 0 ;;
        *) echo "Opción desconocida: $1 (use --help)." >&2; exit 2 ;;
    esac
done

if [ ! -f "$SESION_ENV" ]; then
    echo "Error: falta $SESION_ENV. Ejecuta antes: sh scripts/preparar_sesion.sh" >&2
    exit 1
fi
set -a
# shellcheck disable=SC1090
. "$SESION_ENV"
set +a
if [ -z "${UAX_API_KEY:-}" ] || [ -z "${UAX_API_PROVIDER:-}" ] || [ -z "${UAX_API_MODEL:-}" ]; then
    cat >&2 <<'EOF'
La API no está configurada. Edita el archivo con:   nano datos/sesion.env
Quita el # y rellena estas líneas (la clave NO se comparte ni se sube a git):
  UAX_API_PROVIDER=openai
  UAX_API_URL=https://generativelanguage.googleapis.com/v1beta/openai
  UAX_API_MODEL=gemini-3.5-flash-lite
  UAX_API_KEY=<tu clave>
Guarda con Ctrl+O, Enter, y sal con Ctrl+X.
EOF
    exit 1
fi

if [ -z "$foto" ]; then
    # ls -t: la más reciente (una ruta por línea; admite espacios).
    foto=$(ls -t "$CAPTURAS_DIR"/*.jpg "$CAPTURAS_DIR"/*.jpeg 2>/dev/null | head -n 1 || true)
    [ -n "$foto" ] || { echo "Error: no hay fotos en capturas/mision/; usa --foto RUTA." >&2; exit 1; }
    echo "Foto: $foto (la más reciente)"
fi
[ -f "$foto" ] || { echo "Error: no existe la foto $foto." >&2; exit 1; }

if [ -z "$distancia" ]; then
    # Lista en un fichero temporal (una ruta por línea) para admitir espacios y poder hacer break.
    lista=$(mktemp)
    ls -t "$DATOS_DIR"/ensayos/*.log > "$lista" 2>/dev/null || true
    while IFS= read -r log; do
        [ -n "$log" ] || continue
        distancia=$(grep -o '"distance_cm": *[0-9][0-9.]*' "$log" | tail -n 1 | sed 's/.*: *//' || true)
        if [ -n "$distancia" ]; then echo "Distancia: $distancia cm (último distance_cm de $log)"; break; fi
    done < "$lista"
    rm -f "$lista"
fi
if [ -z "$distancia" ]; then
    printf 'No hay distancia en los logs. Escríbela en cm (p. ej. 25): '
    read -r distancia || distancia=""
fi
case $distancia in
    ''|*[!0-9.]*|*.*.*|.) echo "Error: distancia inválida (número en cm)." >&2; exit 2 ;;
esac

dir_api="$DATOS_DIR/api"
mkdir -p "$dir_api"
fecha=$(date +%Y%m%d-%H%M%S)

llamar() { # etiqueta [args extra]
    etiqueta=$1; shift
    salida="$dir_api/${etiqueta}_$fecha.json"
    if sh "$EXTERNAL_SH" --foto "$foto" --distancia-cm "$distancia" "$@" > "$salida" 2> "$salida.err"; then
        echo "  ($etiqueta: la API respondió; guardado en $salida)" >&2
    else
        echo "  ($etiqueta: terminó con error o sin informe; guardado en $salida)" >&2
    fi
    "$PYTHON_BIN" -c '
import json, sys
etq, ruta = sys.argv[1], sys.argv[2]


def corto(texto):
    return " ".join(str(texto).split()).replace("|", "/")[:80]


def primera_linea_err():
    try:
        with open(ruta + ".err", encoding="utf-8", errors="replace") as fh:
            return (fh.read().strip().splitlines() or [""])[0]
    except OSError:
        return ""


try:
    with open(ruta, encoding="utf-8") as fh:
        d = json.load(fh)
    rep = d.get("report") or {}
    causa = d.get("reason") or d.get("error") or d.get("message") or primera_linea_err() or "-"
    if isinstance(causa, dict):
        causa = causa.get("message") or causa.get("code") or json.dumps(causa)
    print("| %s | %s | %s | %s | %s |" % (etq, d.get("state", "ERROR"), corto(causa), d.get("latency_ms", "-"), rep.get("riesgo", "-")))
except (OSError, ValueError, AttributeError):
    print("| %s | SIN_INFORME | %s | - | - |" % (etq, corto(primera_linea_err() or "sin salida")))
' "$etiqueta" "$salida"
}

echo "Llamadas a la API (foto $foto, distancia $distancia cm)..."
a=$(llamar real)
b=$(llamar timeout --timeout-s 0.01)
echo
echo "| llamada | estado | motivo | latencia ms | riesgo |"
echo "|---|---|---|---|---|"
printf '%s\n%s\n' "$a" "$b" | grep '^|'
echo "Esperado: real = AVAILABLE; timeout = UNAVAILABLE por tiempo agotado (el robot sigue seguro)."
