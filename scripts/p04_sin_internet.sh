#!/bin/sh
# Prueba P04: la IA local funciona SIN Internet. Quita la ruta por defecto, hace las inferencias
# y RESTAURA la ruta siempre al salir (también con Ctrl+C o error).
# Uso: sh scripts/p04_sin_internet.sh [--persona NOMBRE] [--mision -- ARGS_DE_ensayo_mision.sh]
# Con --mision, en vez de la inferencia aislada se ejecuta la misión completa (decisión local integrada)
# con la LAN activa y sin Internet, y se registra un resumen del caso en datos/p04/resumen.md.
# Variables inyectables (pruebas): SUDO, IP_CMD, PING_CMD, INFER_SH, MISION_SH, PYTHON_BIN, DATOS_P04, SESION_ENV.
# AVISO: no la ejecutes por SSH sobre Wi-Fi si la ruta por defecto es la de tu conexión: perderías la sesión
# hasta que se restaure (se restaura sola al terminar). Mejor desde la pantalla/teclado de la Raspberry.
# Si ya no hay ruta por defecto (y no hay ping) se acepta como estado válido ("ya sin Internet"): no se toca la red.
# Para cortar/restaurar la red a mano desde otra terminal mientras la misión sigue viva: sh scripts/red_internet.sh.
# Antes de cada caso se comprueba que sigue sin ruta por defecto IPv4/IPv6 y sin ping (NetworkManager puede
# volver a ponerla); si no se logra, el caso se marca NO_VALIDO. Se añaden antes rutas 10/8, 172.16/12 y 192.168/16 por la pasarela para mantener LAN y campus.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
SUDO=${SUDO:-sudo}
IP_CMD=${IP_CMD:-ip}
PING_CMD=${PING_CMD:-ping}
INFER_SH=${INFER_SH:-$project_dir/scripts/infer_image.sh}
MISION_SH=${MISION_SH:-$project_dir/scripts/ensayo_mision.sh}
PYTHON_BIN=${PYTHON_BIN:-python3}
DATOS_P04=${DATOS_P04:-$project_dir/datos/p04}
SESION_ENV=${SESION_ENV:-$project_dir/datos/sesion.env}

persona=""
modo_mision=0
while [ $# -gt 0 ]; do
    case $1 in
        --persona)
            [ $# -ge 2 ] || { echo "Falta el NOMBRE tras --persona." >&2; exit 2; }
            persona=$2; shift 2 ;;
        --mision) modo_mision=1; shift ;;
        --) shift; break ;;
        -h|--help)
            echo "Uso: sh scripts/p04_sin_internet.sh [--persona NOMBRE] [--mision -- ARGS_DE_ensayo_mision.sh]"
            echo "Prueba P04: inferencia local sin Internet (quita y RESTAURA la ruta por defecto)."
            echo "Mantiene la LAN y el campus (rutas 10/8, 172.16/12, 192.168/16 por la pasarela)."
            echo "AVISO: si la sesión SSH se corta, espera 1 minuto: el script restaura la red al terminar;"
            echo "si no vuelve, apaga la Pi con 'sudo poweroff' desde otra terminal o pantalla y reinícala con el interruptor."
            echo "Si ya no hay ruta por defecto (y no hay ping) se acepta como 'ya sin Internet' y no se toca la red."
            echo "Para cortar y restaurar la red a mano desde OTRA terminal con la misión viva: sh scripts/red_internet.sh cortar|restaurar|estado"
            echo
            echo "--mision -- ARGS: dentro de la misma ventana sin Internet y con la LAN activa (panel en el móvil) lanza"
            echo "  'sh scripts/ensayo_mision.sh ARGS' en primer plano (pulsa INICIO en el panel); al acabar restaura la ruta."
            echo "  Si no se logra dejar la Pi sin Internet, la misión NO se lanza (NO_VALIDO). Resumen en datos/p04/resumen.md."
            echo "  No se admite --api/--api-externa salvo con --api-fallo-forzado (timeout|error): sin Internet la API no"
            echo "  puede responder; con API real se vería el estado 'red'."
            echo "Ejemplo RETO DE LÍNEA (H4):"
            echo "  sh scripts/p04_sin_internet.sh --persona NOMBRE --mision -- --ensayo 1 --linea --persona NOMBRE --notas 'sin Internet'"
            echo "Ejemplos (BANCO, ruedas en el aire; ensayo_mision.sh pide la lista de seguridad y escribir 's'):"
            echo "  Caso limpio:  sh scripts/p04_sin_internet.sh --persona NOMBRE --mision -- --ensayo P04L --banco --rondas 1 --persona NOMBRE --notas 'suelo limpio sin Internet'"
            echo "  Caso residuo: sh scripts/p04_sin_internet.sh --persona NOMBRE --mision -- --ensayo P04R --banco --rondas 1 --persona NOMBRE --notas 'residuo sin Internet'"
            exit 0 ;;
        *) echo "Opción desconocida: $1 (use --help)." >&2; exit 2 ;;
    esac
done
persona=${persona:-${USER:-desconocido}}
if [ "$modo_mision" -eq 1 ]; then
    [ $# -gt 0 ] || { echo "Error: --mision necesita argumentos de ensayo_mision.sh tras '--' (use --help)." >&2; exit 2; }
    api_pedida=0; fallo_forzado=0
    for a in "$@"; do
        case $a in --api|--api-externa) api_pedida=1 ;; --api-fallo-forzado) fallo_forzado=1 ;; esac
    done
    if [ "$api_pedida" -eq 1 ] && [ "$fallo_forzado" -eq 0 ]; then
        echo "Error: --api/--api-externa con --mision exige también --api-fallo-forzado timeout|error: sin Internet la API no puede responder (con API real se vería 'red')." >&2
        exit 2
    fi
fi

if [ -f "$SESION_ENV" ]; then
    set -a
    # shellcheck disable=SC1090
    . "$SESION_ENV"
    set +a
fi

mkdir -p "$DATOS_P04"
ruta_file="$DATOS_P04/ruta_default.txt"
fecha=$(date +%Y%m%d-%H%M%S)
resumen="$DATOS_P04/resumen.md"

# Si ya no hay ruta no se pisa ruta_default.txt: puede venir de scripts/red_internet.sh cortar.
actual_v4=$($IP_CMD route show default 2>/dev/null || true)
ya_sin_internet=0
if [ -n "$actual_v4" ]; then
    printf '%s\n' "$actual_v4" > "$ruta_file"
else
    if $PING_CMD -c1 -W2 8.8.8.8 >/dev/null 2>&1; then
        echo "Error: no hay ruta por defecto pero 8.8.8.8 responde (¿otra interfaz?): no se puede garantizar la prueba sin Internet." >&2
        exit 1
    fi
    ya_sin_internet=1
    echo "Ya sin Internet (no hay ruta por defecto ni ping): estado válido; no se toca la red."
fi
ruta6_file="$DATOS_P04/ruta_default_ipv6.txt"
gw=""; dev=""
if [ "$ya_sin_internet" -eq 0 ]; then
echo "Ruta(s) por defecto guardada(s) en $ruta_file:"
sed 's/^/  /' "$ruta_file"
$IP_CMD -6 route show default 2>/dev/null | sed 's/ expires [^ ]*//' > "$ruta6_file" || true
if [ -s "$ruta6_file" ]; then
    echo "Ruta(s) por defecto IPv6 guardada(s) en $ruta6_file:"
    sed 's/^/  /' "$ruta6_file"
fi

printf 'Voy a quitar la ruta por defecto con sudo (se restaura sola al terminar). ¿Seguir? [s/N] '
resp=""; read -r resp || resp=""
case $resp in s|S|si|SI|Si|sí|Sí) ;; *) echo "Cancelado: no se tocó nada."; exit 1 ;; esac

AVISO_SSH="Si la sesión SSH se corta, espera 1 minuto: el script restaura la red al terminar; si no vuelve, apaga la Pi con 'sudo poweroff' desde otra terminal o pantalla y reinícala con el interruptor."
echo "AVISO: $AVISO_SSH"

# Pasarela y dispositivo de la ruta por defecto (primera línea guardada).
primera=$(head -n 1 "$ruta_file")
gw=$(printf '%s\n' "$primera" | sed -n 's/.* via \([^ ]*\).*/\1/p')
dev=$(printf '%s\n' "$primera" | sed -n 's/.* dev \([^ ]*\).*/\1/p')
if [ -z "$gw" ] || [ -z "$dev" ]; then
    echo "Error: no se pudo leer pasarela y dispositivo de '$primera'; no se toca nada." >&2
    exit 1
fi
fi
anadidas="$DATOS_P04/rutas_añadidas.txt"
[ "$ya_sin_internet" -eq 1 ] || : > "$anadidas"
[ -f "$anadidas" ] || : > "$anadidas"

quitada=0
activo=1

# Restaura las rutas por defecto guardadas en un fichero (familia -4 o -6).
restaurar_rutas() {
    [ -s "$1" ] || return 0
    fam=""; [ "$2" = -6 ] && fam=-6
    while IFS= read -r linea; do
        [ -n "$linea" ] || continue
        # La línea guardada se pasa en palabras a propósito.
        # shellcheck disable=SC2086
        if ! $SUDO $IP_CMD $fam route add $linea; then
            # Si ya existe (p. ej. la repuso NetworkManager) no es un fallo.
            actuales=$($IP_CMD $fam route show default 2>/dev/null || true)
            printf '%s\n' "$actuales" | grep -qxF -- "$linea" \
                || echo "AVISO: no se pudo restaurar '$linea'. Hazlo a mano: sudo ip $fam route add $linea" >&2
        fi
    done < "$1"
}

# Anota en el fichero las líneas de ruta por defecto (familia $2) que aún no estén guardadas.
guardar_nuevas() {
    printf '%s\n' "$3" | while IFS= read -r linea; do
        [ -n "$linea" ] || continue
        grep -qxF -- "$linea" "$1" 2>/dev/null || printf '%s\n' "$linea" >> "$1"
    done
}

# Borra todas las rutas por defecto de una familia (-4/-6) y anota las que no estuvieran guardadas.
quitar_defecto() {
    if [ "$1" = -6 ]; then
        vistas=$($IP_CMD -6 route show default 2>/dev/null | sed 's/ expires [^ ]*//' || true); guardado=$ruta6_file
    else
        vistas=$($IP_CMD route show default 2>/dev/null || true); guardado=$ruta_file
    fi
    [ -n "$vistas" ] || return 0
    guardar_nuevas "$guardado" "$1" "$vistas"
    printf '%s\n' "$vistas" | while IFS= read -r linea; do
        [ -n "$linea" ] || continue
        # shellcheck disable=SC2086
        if [ "$1" = -6 ]; then $SUDO $IP_CMD -6 route del $linea || echo "AVISO: no se pudo quitar '$linea' (IPv6)." >&2
        else $SUDO $IP_CMD route del $linea || echo "AVISO: no se pudo quitar '$linea'." >&2; fi
    done
}

# Comprueba que no hay ruta por defecto (IPv4/IPv6) ni ping; si NetworkManager la repuso, la vuelve a quitar.
# Devuelve 0 si la prueba es válida, 1 si aun así hay Internet.
asegurar_sin_internet() {
    intento=0
    while [ "$intento" -lt 3 ]; do
        v4=$($IP_CMD route show default 2>/dev/null || true)
        v6=$($IP_CMD -6 route show default 2>/dev/null || true)
        if [ -z "$v4" ] && [ -z "$v6" ] && ! $PING_CMD -c1 -W2 8.8.8.8 >/dev/null 2>&1; then
            return 0
        fi
        intento=$((intento + 1))
        [ "$intento" -lt 3 ] || break
        echo "  ! Vuelve a haber ruta por defecto o ping (¿NetworkManager?): la quito otra vez (intento $intento)." >&2
        quitar_defecto -4
        quitar_defecto -6
        sleep 1
    done
    return 1
}
restaurar() {
    [ "$activo" -eq 1 ] || return 0
    activo=0
    echo
    echo "Restaurando la red..."
    if [ "$quitada" -eq 1 ]; then
        restaurar_rutas "$ruta_file" -4
        restaurar_rutas "$ruta6_file" -6
    fi
    # Solo se borran las rutas que añadió este script.
    while IFS= read -r red; do
        [ -n "$red" ] || continue
        [ "$ya_sin_internet" -eq 0 ] || continue   # esas rutas son de red_internet.sh, no de este script
        $SUDO $IP_CMD route del "$red" via "$gw" dev "$dev" || echo "AVISO: no se pudo borrar la ruta $red" >&2
    done < "$anadidas"
    if $PING_CMD -c1 -W2 8.8.8.8 >/dev/null 2>&1; then
        echo "  ✔ Internet de vuelta (ping 8.8.8.8 correcto)"
    else
        echo "  ! ping 8.8.8.8 sigue fallando: espera unos segundos o revisa 'ip route'" >&2
    fi
}
trap restaurar EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Redes privadas por la misma pasarela, ANTES de quitar la ruta por defecto.
if [ "$ya_sin_internet" -eq 0 ]; then
for red in 10.0.0.0/8 172.16.0.0/12 192.168.0.0/16; do
    if [ -n "$($IP_CMD route show "$red" 2>/dev/null)" ]; then
        echo "  Ruta $red ya existe: se deja como está."
        continue
    fi
    if $SUDO $IP_CMD route add "$red" via "$gw" dev "$dev"; then
        echo "$red" >> "$anadidas"
        echo "  Ruta añadida: $red via $gw dev $dev"
    else
        echo "Error: no se pudo añadir la ruta $red; no se quita la ruta por defecto." >&2
        exit 1
    fi
done

quitada=1  # se marca antes de borrar: si el borrado falla a medias, se intenta restaurar igual
while IFS= read -r linea; do
    [ -n "$linea" ] || continue
    # shellcheck disable=SC2086
    $SUDO $IP_CMD route del $linea || { echo "Error: no se pudo quitar '$linea'." >&2; exit 1; }
done < "$ruta_file"
quitar_defecto -6
fi

if [ -n "${SSH_CONNECTION:-}" ]; then
    cliente=${SSH_CONNECTION%% *}
    if $IP_CMD route get "$cliente" >/dev/null 2>&1; then
        echo "  ✔ El cliente SSH ($cliente) sigue enrutado"
    else
        echo "  ✘ El cliente SSH ($cliente) NO tiene ruta: la sesión puede cortarse" >&2
    fi
fi

estado_ping="FALLA (correcto)"
if $PING_CMD -c1 -W2 8.8.8.8 >/dev/null 2>&1; then
    estado_ping="RESPONDE (incorrecto: sigue habiendo Internet)"
    echo "  ✘ ping 8.8.8.8 responde: aún hay salida a Internet; la prueba no es válida"
else
    echo "  ✔ ping 8.8.8.8 falla: sin Internet"
fi
lan=$($IP_CMD -4 addr 2>/dev/null | grep 'inet ' | grep -v ' lo$' | grep -v '127\.0\.0\.1' || true)
if [ -n "$lan" ]; then
    echo "  ✔ La LAN sigue activa:"; printf '%s\n' "$lan" | sed 's/^/      /'
    estado_lan="activa"
else
    echo "  ! No se ve ninguna dirección de LAN"; estado_lan="sin dirección"
fi

# Modo misión: decisión local integrada, en primer plano, con LAN y sin Internet.
if [ "$modo_mision" -eq 1 ]; then
    hora=$(date '+%Y-%m-%d %H:%M:%S')
    sin_internet=sí; codigo=""
    if ! asegurar_sin_internet; then
        sin_internet=no
        echo "  ✘ NO_VALIDO: sigue habiendo Internet (ruta por defecto o ping 8.8.8.8); la misión NO se lanza." >&2
        codigo=1
    fi
    lan_ip=$(printf '%s\n' "$lan" | sed -n 's/.*inet \([0-9.]*\).*/\1/p' | head -n 1)
    if [ -n "$gw" ] && $PING_CMD -c1 -W2 "$gw" >/dev/null 2>&1; then gw_ok=sí; else gw_ok=no; fi
    if [ -z "$codigo" ]; then
        echo "Lanzando la misión sin Internet (INICIO en el panel del móvil): sh $MISION_SH $*"
        trap ':' INT   # Ctrl+C detiene la misión; aquí se sigue para anotar y restaurar
        codigo=0
        sh "$MISION_SH" "$@" || codigo=$?
        trap 'exit 130' INT
    fi
    ultima=$(ls -dt "$project_dir"/datos/telemetria/mision_* 2>/dev/null | head -n 1 || true)
    {
        printf '\n## P04 misión sin Internet - %s - %s\n\n' "$fecha" "$persona"
        printf -- '- hora: %s\n- sin_internet_verificado: %s\n- LAN_ip: %s\n- LAN_puerta_enlace_alcanzable: %s (%s)\n' \
            "$hora" "$sin_internet" "${lan_ip:-ninguna}" "$gw_ok" "$gw"
        printf -- '- codigo_salida_mision: %s\n- informe_telemetria_reciente: %s\n' "$codigo" "${ultima:-ninguno}"
        [ "$sin_internet" = sí ] || printf -- '- NO_VALIDO: había Internet; la misión no se lanzó.\n'
    } >> "$resumen"
    echo "Resumen añadido a $resumen"
    exit "$codigo"
fi

# caso etiqueta archivo
casos=""
invalidos=""
medir() {
    nombre=$1; etiqueta=$2; mensaje=$3
    printf '\n%s y pulsa Enter... ' "$mensaje"
    read -r _ || true
    if ! asegurar_sin_internet; then
        echo "  ✘ $nombre NO_VALIDO: sigue habiendo Internet (ruta por defecto o ping 8.8.8.8) aunque se quitó de nuevo; no se hace la inferencia." >&2
        casos="$casos $nombre=NO_VALIDO"
        invalidos="$invalidos $nombre"
        return 0
    fi
    salida="$DATOS_P04/${nombre}_${etiqueta}_${fecha}.json"
    if sh "$INFER_SH" --capturar --repeticiones 20 --calentamiento 3 --json > "$salida"; then
        echo "  ✔ $salida"
    else
        echo "  ✘ La inferencia devolvió error (se guarda igualmente): $salida" >&2
    fi
    casos="$casos $nombre=$salida"
}
medir caso1 limpio "Pon la cámara mirando el SUELO LIMPIO"
medir caso2 residuo "Pon el RESIDUO (lata/botella) a 20–40 cm"
printf '\n¿Hacer un caso 3 con un objeto dudoso? [s/N] '
resp=""; read -r resp || resp=""
case $resp in s|S|si|SI|Si|sí|Sí) medir caso3 dudoso "Pon el OBJETO DUDOSO delante de la cámara" ;; esac

tabla=$("$PYTHON_BIN" -c '
import json, sys
filas = ["| caso | decisión | clase | confianza | latencia mediana ms | latencia p95 ms |", "|---|---|---|---|---|---|"]
for par in sys.argv[1:]:
    caso, _, ruta = par.partition("=")
    if ruta == "NO_VALIDO":
        filas.append("| %s | NO_VALIDO (había Internet) | - | - | - | - |" % caso)
        continue
    try:
        with open(ruta, encoding="utf-8") as fh:
            res = json.load(fh)
        if "resultados" in res:
            r = res["resultados"][0]
            lat = r["latencia_ms"]
            filas.append("| %s | %s | %s | %.3f | %.1f | %.1f |" % (caso, r["decision"], r["categoria"], r["confianza"], lat["mediana"], lat["p95"]))
        else:
            filas.append("| %s | %s | - | - | - | - |" % (caso, res.get("decision", "ERROR")))
    except (OSError, ValueError, KeyError, IndexError, TypeError):
        filas.append("| %s | SIN_DATOS | - | - | - | - |" % caso)
print("\n".join(filas))
' $casos) || tabla="(no se pudo generar la tabla)"

echo
echo "$tabla"
{
    printf '\n## P04 sin Internet - %s - %s\n\n' "$fecha" "$persona"
    printf -- '- ping 8.8.8.8 sin ruta: %s\n- LAN: %s\n\n' "$estado_ping" "$estado_lan"
    printf '%s\n' "$tabla"
    if [ -n "$invalidos" ]; then
        printf '\nATENCIÓN: caso(s) NO_VALIDO:%s. Había Internet (ruta por defecto repuesta, p. ej. por NetworkManager, o ping 8.8.8.8 respondía): la prueba sin Internet NO vale para ese caso; repítela.\n' "$invalidos"
    fi
} >> "$resumen"
[ -z "$invalidos" ] || echo "ATENCIÓN: caso(s) NO_VALIDO:$invalidos (había Internet); repite la prueba."
echo "Resumen añadido a $resumen"
