#!/bin/sh
# Corta y restaura la salida a Internet a mano, desde una SEGUNDA terminal, mientras la misión sigue viva.
# Uso: sh scripts/red_internet.sh cortar|restaurar|estado
# Guarda las rutas por defecto IPv4/IPv6. Con una pasarela IPv4 mantiene 10/8, 172.16/12 y
# 192.168/16 por esa pasarela. El respaldo manual se separa del ensayo P04 en datos/p04/manual.
# Completar el ciclo manual con `restaurar` antes de iniciar otro cambio de red.
# Variables inyectables (pruebas): SUDO, IP_CMD, PING_CMD, DATOS_P04.
# AVISO: no lo uses por SSH sobre Wi-Fi si esa es tu ruta por defecto sin tener otra terminal/pantalla para restaurar.
set -eu
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
SUDO=${SUDO:-sudo}
IP_CMD=${IP_CMD:-ip}
PING_CMD=${PING_CMD:-ping}
DATOS_P04=${DATOS_P04:-$project_dir/datos/p04/manual}

uso() {
    echo "Uso: sh scripts/red_internet.sh cortar|restaurar|estado"
    echo "  cortar     quita la ruta por defecto (IPv4/IPv6) y deja LAN/campus; guarda lo quitado en $DATOS_P04"
    echo "  restaurar  repone las rutas guardadas y borra las añadidas por 'cortar'"
    echo "  estado     dice si hay Internet (ruta por defecto o ping a 8.8.8.8)"
    echo "Ejemplo (misión viva en la terminal 1; en la terminal 2): cortar, esperar el aviso, restaurar."
}

ruta_file="$DATOS_P04/ruta_default.txt"
ruta6_file="$DATOS_P04/ruta_default_ipv6.txt"
anadidas="$DATOS_P04/rutas_añadidas.txt"
pasarela_file="$DATOS_P04/pasarela.txt"

rutas_default() {
    if [ "$1" = -6 ]; then
        rutas=$($IP_CMD -6 route show default) || return 1
        printf '%s\n' "$rutas" | sed 's/ expires [^ ]*//'
    else
        $IP_CMD route show default
    fi
}

leer_rutas() {
    v4=$(rutas_default -4) && v6=$(rutas_default -6) || {
        echo "Error: no se pudo comprobar la ruta por defecto en IPv4 e IPv6." >&2
        return 1
    }
}

tiene_respaldo() {
    [ -s "$ruta_file" ] || [ -s "$ruta6_file" ] || [ -s "$anadidas" ]
}

ping_internet() {
    $PING_CMD -c1 -W2 8.8.8.8 >/dev/null 2>&1
}

operar_rutas() ( # fichero familia operación
    [ -s "$1" ] || return 0
    fam=""; [ "$2" = -6 ] && fam=-6
    while IFS= read -r linea; do
        [ -n "$linea" ] || continue
        if [ "$3" = del ]; then
            # shellcheck disable=SC2086
            $SUDO $IP_CMD $fam route del $linea || {
                echo "Error: no se pudo quitar '$linea'. Ejecuta 'restaurar'." >&2
                return 1
            }
        else
            actuales=$(rutas_default "$2") || return 1
            if printf '%s\n' "$actuales" | grep -qxF -- "$linea"; then
                continue
            fi
            # Una ruta dinámica pudo reaparecer entre ambas consultas.
            # shellcheck disable=SC2086
            $SUDO $IP_CMD $fam route add $linea || true
            actuales=$(rutas_default "$2") || return 1
            if ! printf '%s\n' "$actuales" | grep -qxF -- "$linea"; then
                echo "Error: no se pudo confirmar la restauración de '$linea'." >&2
                return 1
            fi
        fi
    done < "$1"
)

conservar_lan_ipv4() {
    for red in 10.0.0.0/8 172.16.0.0/12 192.168.0.0/16; do
        existente=$($IP_CMD route show "$red") || return 1
        if [ -n "$existente" ]; then
            echo "  Ruta $red ya existe: se deja como está."
            continue
        fi
        if $SUDO $IP_CMD route add "$red" via "$gw" dev "$dev"; then
            echo "$red" >> "$anadidas"
            echo "  Ruta añadida: $red via $gw dev $dev"
        else
            echo "Error: no se pudo añadir $red; no se quita la ruta por defecto." >&2
            return 1
        fi
    done
}

cortar() {
    leer_rutas || return 1
    if [ -z "$v4" ] && [ -z "$v6" ]; then
        if ping_internet; then
            echo "Error: hay salida exterior sin ruta por defecto. El corte no se puede certificar." >&2
            return 1
        fi
        echo "Ya sin Internet (sin ruta por defecto IPv4/IPv6 ni ping). 'restaurar' repone lo guardado."
        return 0
    fi
    if tiene_respaldo; then
        echo "Error: hay un respaldo pendiente. Ejecuta 'restaurar' antes de cortar otra vez." >&2
        return 1
    fi
    if [ -n "$v4" ]; then
        primera=$(printf '%s\n' "$v4" | head -n 1)
        gw=$(printf '%s\n' "$primera" | sed -n 's/.* via \([^ ]*\).*/\1/p')
        dev=$(printf '%s\n' "$primera" | sed -n 's/.* dev \([^ ]*\).*/\1/p')
        if [ -z "$gw" ] || [ -z "$dev" ]; then
            echo "Error: no se pudo leer pasarela y dispositivo de '$primera'; no se toca nada." >&2
            return 1
        fi
    fi
    mkdir -p "$DATOS_P04"
    : > "$ruta_file"; : > "$ruta6_file"; : > "$anadidas"
    [ -z "$v4" ] || printf '%s\n' "$v4" > "$ruta_file"
    [ -z "$v6" ] || printf '%s\n' "$v6" > "$ruta6_file"
    if [ -n "$v4" ]; then
        printf '%s %s\n' "$gw" "$dev" > "$pasarela_file"
        conservar_lan_ipv4 || return 1
    fi
    operar_rutas "$ruta_file" -4 del && operar_rutas "$ruta6_file" -6 del || return 1
    leer_rutas || return 1
    if [ -n "$v4" ] || [ -n "$v6" ] || ping_internet; then
        echo "Error: aún hay ruta o ping a Internet. Se conserva el respaldo para 'restaurar'." >&2
        return 1
    fi
    echo "SIN Internet: sin ruta por defecto IPv4/IPv6 ni ping exterior. Confirma la LAN desde el panel."
}

restaurar() {
    if ! tiene_respaldo; then
        echo "No hay nada guardado que restaurar en $DATOS_P04."
        return 0
    fi
    restauradas=1
    operar_rutas "$ruta_file" -4 add || restauradas=0
    operar_rutas "$ruta6_file" -6 add || restauradas=0
    if [ "$restauradas" -eq 0 ]; then
        echo "Error: restauración incompleta. Se conservan el respaldo y las rutas LAN. Repite 'restaurar'." >&2
        return 1
    fi
    if [ -s "$anadidas" ]; then
        if [ ! -s "$pasarela_file" ] || ! read -r gw dev < "$pasarela_file" || [ -z "$gw" ] || [ -z "$dev" ]; then
            echo "Error: no se puede identificar por dónde se añadieron las rutas LAN. Se conserva el respaldo." >&2
            return 1
        fi
        while IFS= read -r red; do
            [ -n "$red" ] || continue
            actuales=$($IP_CMD route show "$red") || return 1
            if [ -n "$actuales" ] && ! $SUDO $IP_CMD route del "$red" via "$gw" dev "$dev"; then
                echo "Error: no se pudo quitar la ruta LAN temporal $red. Se conserva el respaldo." >&2
                return 1
            fi
        done < "$anadidas"
    fi
    : > "$ruta_file"; : > "$ruta6_file"; : > "$anadidas"; : > "$pasarela_file"
    if ping_internet; then
        echo "CON Internet: ping 8.8.8.8 correcto."
    else
        echo "Rutas repuestas. Sin respuesta al ping IPv4; verifica HTTPS al proveedor." >&2
    fi
}

estado() {
    leer_rutas || return 1
    if [ -n "$v4" ]; then
        echo "CON Internet (ruta por defecto IPv4 detectada; HTTPS sin comprobar)"
    elif [ -n "$v6" ]; then
        echo "CON Internet (ruta por defecto IPv6 detectada; HTTPS sin comprobar)"
    elif ping_internet; then
        echo "CON Internet (responde ping a 8.8.8.8)"
    else
        echo "SIN Internet (sin ruta por defecto ni ping)"
    fi
}

case ${1:-} in
    cortar) cortar ;;
    restaurar) restaurar ;;
    estado) estado ;;
    -h|--help) uso ;;
    *) uso >&2; exit 2 ;;
esac
