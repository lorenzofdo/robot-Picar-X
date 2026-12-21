#!/bin/sh
# Banco de los peores casos antes de la pista (revisión de seguridad del 12-dic). Guía las 4 medidas
# que faltan y las deja en datos/banco/peores_casos_<fecha>.md. ESTE SCRIPT NO MUEVE MOTORES: solo lee
# batería y grises. Las misiones de prueba las lanzas TÚ en OTRA terminal con el comando que se muestra,
# con una persona con la mano en el interruptor de la HAT.
#
#   sh scripts/banco_peores_casos.sh [--solo bateria|grises|atasco|velocidad]
#
# 1. Batería: lectura de la placa frente al multímetro (umbral de INICIO: 7,0 V de la placa).
# 2. Grises con el robot levantado: qué leen y si la misión para a los ~2 s («No veo el suelo»).
# 3. Ruedas bloqueadas con pared a 50, 100 y 140 cm: STALL_DETECTED a los ~3,5 s («Estoy atascado»).
# 4. Velocidad real: misión en recta hacia la caja a 120-150 cm y tools/medir_velocidad.py.
# Variables: PYTHON_BIN (python3), BANCO_DIR (datos/banco), GRISES (A0 A1 A2).
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
cd "$project_dir"
# Mismo Python que la misión (UAX_PYTHON de datos/sesion.env) si no se indica otro.
if [ -z "${PYTHON_BIN:-}" ] && [ -z "${UAX_PYTHON:-}" ] && [ -f datos/sesion.env ]; then
    UAX_PYTHON=$(sed -n 's/^UAX_PYTHON=//p' datos/sesion.env | tail -n 1 | tr -d '"'"'"'"')
fi
PY=${PYTHON_BIN:-${UAX_PYTHON:-python3}}
case "$PY" in '~/'*) PY="$HOME/${PY#??}" ;; esac
BANCO_DIR=${BANCO_DIR:-datos/banco}
solo=""
while [ $# -gt 0 ]; do
    case $1 in
        --solo) [ $# -ge 2 ] || { echo "Falta el valor de --solo" >&2; exit 2; }; solo=$2; shift ;;
        -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
        *) echo "Opción desconocida: $1" >&2; exit 2 ;;
    esac
    shift
done
case $solo in ""|bateria|grises|atasco|velocidad) ;; *) echo "--solo: bateria|grises|atasco|velocidad" >&2; exit 2 ;; esac
mkdir -p "$BANCO_DIR"
informe="$BANCO_DIR/peores_casos_$(date +%Y%m%d-%H%M%S).md"
sha=$(git rev-parse --short HEAD 2>/dev/null || echo "?")
{
    echo "# Banco de peores casos ($(date '+%Y-%m-%d %H:%M'), código $sha)"
    echo
    echo "Persona con la mano en el interruptor de la HAT: (anotar)"
    echo
} > "$informe"

pregunta() { printf '%s ' "$1" >&2; read -r resp || resp=""; printf '%s' "$resp"; }
toca() { [ -z "$solo" ] || [ "$solo" = "$1" ]; }

if toca bateria; then
    echo "== 1. Batería: placa frente a multímetro =="
    echo "Mide con el multímetro en los bornes del pack (robot encendido, motores parados)."
    placa=$("$PY" -I -B -c '
import statistics, sys, time
sys.path.insert(0, "src")
from robotica.battery_watch import _robot_hat_reader
read = _robot_hat_reader(); vals = []
for _ in range(5):
    v = read()
    if v is not None: vals.append(v)
    time.sleep(0.4)
print(f"{statistics.median(vals):.2f}" if vals else "NA")' 2>/dev/null || echo NA)
    echo "Placa (mediana de 5): $placa V"
    multi=$(pregunta "Lectura del multímetro (V, p. ej. 7.62):")
    veredicto=$("$PY" -c "
import sys
p, m = sys.argv[1], sys.argv[2].replace(',', '.')
try:
    p, m = float(p), float(m)
except ValueError:
    print('INCOMPLETO (falta una de las dos lecturas)'); raise SystemExit
d = m - p
real = 7.0 + d
estado = 'OK' if abs(d) <= 0.2 else 'REVISAR'
print(f'{estado}: diferencia {d:+.2f} V; el umbral de INICIO (7,0 V de la placa) son {real:.2f} V reales')
" "$placa" "$multi")
    echo "$veredicto"
    # Para tools/calibrar_bateria.py (offset medio de varias sesiones).
    printf '{"hat_v": "%s", "multimeter_v": "%s"}\n' "$placa" "$multi" >> "$BANCO_DIR/bateria_multimetro.jsonl"
    { echo "## 1. Batería"; echo "- Placa: $placa V · multímetro: $multi V"; echo "- $veredicto"; echo; } >> "$informe"
fi

if toca grises; then
    echo "== 2. Grises con el robot LEVANTADO =="
    echo "Es la trampa «lo levantan»: una persona sujeta el robot con las dos manos ~5 cm sobre la PISTA (no sobre"
    echo "una caja), otra con la mano en el interruptor. Velocidad de la misión, nunca más."
    pregunta "Robot sujeto a ~5 cm sobre la pista: pulsa Enter..." >/dev/null
    set -- ${GRISES:-A0 A1 A2}
    lecturas=$(sh scripts/read_sensors.sh --gris-izquierdo "$1" --gris-central "$2" --gris-derecho "$3" \
        --cableado-verificado --muestras 3 --intervalo 0.3 2>/dev/null | grep grayscale || true)
    printf '%s\n' "$lecturas"
    echo "Ahora, en OTRA terminal y con el robot aún levantado (mano en el interruptor), lanza la misión:"
    echo "  sh scripts/ensayo_mision.sh --ensayo banco-levantado --linea --persona TU_NOMBRE"
    echo "Pulsa INICIO en el panel. Debe parar sola a los ~2 s: «No veo el suelo. Me paro» (ALL_LINE_TIMEOUT)."
    s=$(pregunta "¿Paró sola? (s/n):")
    t=$(pregunta "Segundos desde INICIO hasta que paró (aprox.):")
    { echo "## 2. Grises con el robot levantado"; echo '```'; printf '%s\n' "$lecturas"; echo '```';
      echo "- Paró sola: $s · tiempo: $t s (esperado ~2 s, ALL_LINE_TIMEOUT)"; echo; } >> "$informe"
fi

if toca atasco; then
    echo "== 3. Ruedas bloqueadas con pared delante =="
    echo "Robot EN EL SUELO con un tope bajo delante de las ruedas que el ultrasonido NO vea (un libro plano),"
    echo "una pared o caja a la distancia indicada y la mano en el interruptor. En OTRA terminal, por cada distancia:"
    echo "  sh scripts/ensayo_mision.sh --ensayo banco-atasco-DIST --linea --persona TU_NOMBRE"
    echo "Pulsa INICIO. Debe parar a los ~3,5 s: «Estoy atascado. Me paro» (STALL_DETECTED)."
    { echo "## 3. Ruedas bloqueadas"; echo "| Pared a | ¿Paró? | Segundos | Notas |"; echo "|---|---|---|---|"; } >> "$informe"
    for d in 50 100 140; do
        pregunta "Pared a $d cm. Lanza la misión, pulsa INICIO y luego Enter aquí..." >/dev/null
        s=$(pregunta "  ¿Paró con STALL_DETECTED? (s/n):")
        t=$(pregunta "  Segundos hasta parar:")
        n=$(pregunta "  Notas (Enter si nada):")
        echo "| $d cm | $s | $t | $n |" >> "$informe"
    done
    echo >> "$informe"
fi

if toca velocidad; then
    rondas() {
        for ruta in datos/telemetria/mision_*_r[0-9]*.jsonl; do
            [ -f "$ruta" ] || continue
            printf '%s\n' "$ruta" | grep -E '_r[0-9]+\.jsonl$' || :
        done
    }
    antes=$(rondas)
    echo "== 4. Velocidad real =="
    echo "Robot en una RECTA de la pista, de frente a la caja o una pared a 120-150 cm. En OTRA terminal:"
    echo "  sh scripts/ensayo_mision.sh --ensayo banco-velocidad --linea --persona TU_NOMBRE"
    echo "Pulsa INICIO, deja que llegue y se pare ante la caja, y pulsa PARADA."
    pregunta "Cuando haya terminado, pulsa Enter..." >/dev/null
    ultimo=$(rondas | while IFS= read -r ruta; do
        if ! printf '%s\n' "$antes" | grep -Fxq "$ruta"; then printf '%s\n' "$ruta"; fi
    done)
    if [ -n "$ultimo" ] && [ -f "$ultimo" ]; then
        echo "Telemetría: $ultimo"
        resultado=$("$PY" tools/medir_velocidad.py "$ultimo" || echo "INCOMPLETO: revisa la telemetría y el entorno Python")
    else
        resultado="INCOMPLETO: se esperaba exactamente una ronda nueva en datos/telemetria/"
    fi
    printf '%s\n' "$resultado"
    { echo "## 4. Velocidad real"; echo "- Telemetría: ${ultimo:-ninguna}"; echo '```'; printf '%s\n' "$resultado"; echo '```'; echo; } >> "$informe"
fi

echo
echo "Informe: $informe"
