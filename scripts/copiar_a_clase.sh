#!/bin/sh
# Copia el código del robot al repositorio de clase para la entrega (H3 y H4).
#
# Uso: sh scripts/copiar_a_clase.sh [--clase RUTA] [--simular]
#   --clase RUTA  repositorio de clase destino (por defecto ../repo_new)
#   --simular     solo lista lo que copiaría; no escribe nada
#
# No hace git add, commit ni push. Al final muestra el estado del repositorio
# de clase y el commit del robot que hay que anotar en docs/hitos/H4.md.
set -eu

ROBOT_DIR=$(cd "$(dirname "$0")/.." && pwd)
CLASE_DIR=""
SIMULAR=0
MANIFIESTO=$(mktemp)
EXCLUIDOS=$(mktemp)
trap 'rm -f "$MANIFIESTO" "$EXCLUIDOS"' EXIT

# Línea de configuración con clave o token con valor real (no placeholder ni comando).
# Ej.: UAX_API_KEY=AIza... ; los valores <clave>, $(...) o cortos no disparan el aviso.
PATRON_SECRETO='^[[:space:]]*(export[[:space:]]+)?UAX_(API_KEY|PANEL_TOKEN)=.?[A-Za-z0-9_.+/=-]{16,}'

die() {
    echo "ERROR: $*" >&2
    exit 1
}

uso() {
    echo "Uso: sh scripts/copiar_a_clase.sh [--clase RUTA] [--simular]" >&2
    exit 2
}

while [ $# -gt 0 ]; do
    case "$1" in
        --clase)
            [ $# -ge 2 ] || uso
            CLASE_DIR=$2
            shift 2
            ;;
        --simular)
            SIMULAR=1
            shift
            ;;
        -h|--help)
            uso
            ;;
        *)
            echo "Argumento desconocido: $1" >&2
            uso
            ;;
    esac
done

[ -n "$CLASE_DIR" ] || CLASE_DIR="$ROBOT_DIR/../repo_new"
[ -d "$CLASE_DIR" ] || die "no existe la carpeta de clase: $CLASE_DIR"
CLASE_DIR=$(cd "$CLASE_DIR" && pwd)
[ "$CLASE_DIR" != "$ROBOT_DIR" ] || die "la clase no puede ser la carpeta del robot"
git -C "$CLASE_DIR" rev-parse --is-inside-work-tree >/dev/null 2>&1 \
    || die "$CLASE_DIR no es un repositorio git"

# Exclusiones: cachés, datos, evidencias, modelos y secretos locales.
es_excluido() {
    # $1: ruta relativa a la raíz del robot
    case "/$1/" in
        */__pycache__/*|*/dataset/*|*/datos/*|*/evidencias/*|*/capturas/*) return 0 ;;
        */validacion_real/*|*/sesiones/*) return 0 ;;
    esac
    case "${1##*/}" in
        *.pyc|*.tflite|*.env|.env.*) return 0 ;;
    esac
    return 1
}

anadir() {
    printf '%s|%s\n' "$1" "$2" >> "$MANIFIESTO"
}

anadir_arbol() {
    # $1: carpeta origen (relativa al robot); $2: carpeta destino (relativa a la clase)
    [ -d "$ROBOT_DIR/$1" ] || die "falta la carpeta $1 en el robot"
    (cd "$ROBOT_DIR/$1" && find . -type f) | sed 's|^\./||' | while IFS= read -r rel; do
        if es_excluido "$1/$rel"; then
            printf '%s\n' "$1/$rel" >> "$EXCLUIDOS"
        else
            anadir "$1/$rel" "$2/$rel"
        fi
    done
}

anadir_archivo() {
    # $1: archivo origen (relativo al robot); $2: destino (relativo a la clase)
    [ -f "$ROBOT_DIR/$1" ] || die "falta el archivo $1 en el robot"
    if es_excluido "$1"; then
        printf '%s\n' "$1" >> "$EXCLUIDOS"
    else
        anadir "$1" "$2"
    fi
}

anadir_arbol "src/robotica" "src/robotica"
anadir_arbol "scripts" "scripts"
anadir_arbol "tests" "tests"
anadir_arbol "tools" "tools"
anadir_arbol "deploy" "deploy"
anadir_archivo "pyproject.toml" "pyproject.toml"
# CSV de ejemplo de la validación etiquetada (plantilla sin fotos ni datos reales; lo lee tools/validar_modelo_escenas.py).
[ -f "$ROBOT_DIR/data/validacion/referencia_humana.example.csv" ] && \
    anadir_archivo "data/validacion/referencia_humana.example.csv" "data/validacion/referencia_humana.example.csv"
# Ejemplos de configuración que leen el código y los tests (zonas, rondas, marcas); nunca los reales.
for cfg in "$ROBOT_DIR"/config/*.example.json; do
    [ -f "$cfg" ] && anadir_archivo "config/${cfg##*/}" "config/${cfg##*/}"
done
anadir_archivo "sesion.env.example" "sesion.env.example"
anadir_archivo "SESION_ROBOT_H3.md" "docs/robot/SESION_ROBOT_H3.md"
anadir_archivo "README.md" "docs/robot/README.md"
# Guías y documentación del H4 (reto del 17-dic): el profesor no tiene acceso al repo del robot.
for doc in SESION_ROBOT_H4.md GUIA_PRUEBAS_H4.md CHECKLIST_RETO_LINEA.md; do
    [ -f "$ROBOT_DIR/$doc" ] && anadir_archivo "$doc" "docs/robot/$doc"
done
for doc in GUION_RETO_17DIC.md ARQUITECTURA_H4.md MODELO_V2.md PRUEBAS_AUTONOMIA_H4.md API_FALSA.md; do
    [ -f "$ROBOT_DIR/docs/$doc" ] && anadir_archivo "docs/$doc" "docs/robot/$doc"
done
# sesiones/ se excluye (datos de sesión); de ahí solo se copia esta guía, que es documentación.
[ -f "$ROBOT_DIR/sesiones/2026-12-15/GUIA_MARTES.md" ] && \
    anadir "sesiones/2026-12-15/GUIA_MARTES.md" "docs/robot/GUIA_MARTES.md"

TOTAL=$(wc -l < "$MANIFIESTO" | tr -d ' ')
EXCL=$(wc -l < "$EXCLUIDOS" | tr -d ' ')
[ "$TOTAL" -gt 0 ] || die "no hay archivos que copiar"

echo "Robot: $ROBOT_DIR"
echo "Clase: $CLASE_DIR"
echo "Archivos a copiar: $TOTAL (excluidos por filtro: $EXCL)"

CAMBIOS_ROBOT=$(git -C "$ROBOT_DIR" status --porcelain 2>/dev/null | wc -l | tr -d ' ')
if [ "$CAMBIOS_ROBOT" -gt 0 ]; then
    echo "AVISO: el robot tiene $CAMBIOS_ROBOT cambio(s) sin commit. Se copia lo que hay en disco, no el commit HEAD; haz commit antes de la entrega."
fi

# Busca claves o tokens con valor en los archivos a copiar. Solo imprime nombres, nunca el valor.
buscar_secretos() {
    hallados=0
    while IFS='|' read -r origen destino; do
        if grep -IEq -e "$PATRON_SECRETO" "$ROBOT_DIR/$origen"; then
            echo "  - $origen" >&2
            hallados=$((hallados + 1))
        fi
    done < "$MANIFIESTO"
    if [ "$hallados" -gt 0 ]; then
        die "$hallados archivo(s) contienen UAX_API_KEY= o UAX_PANEL_TOKEN= con valor (listados arriba). No se copia nada; quita el valor y vuelve a ejecutar."
    fi
}
buscar_secretos

copiar_archivo() {
    mkdir -p "$(dirname "$CLASE_DIR/$2")"
    if command -v rsync >/dev/null 2>&1; then
        rsync -a "$ROBOT_DIR/$1" "$CLASE_DIR/$2" </dev/null
    else
        cp "$ROBOT_DIR/$1" "$CLASE_DIR/$2" </dev/null
    fi
}

if [ "$SIMULAR" -eq 1 ]; then
    echo "SIMULACIÓN: no se copia nada. Plan:"
    while IFS='|' read -r origen destino; do
        echo "  $origen -> $destino"
    done < "$MANIFIESTO"
else
    while IFS='|' read -r origen destino; do
        copiar_archivo "$origen" "$destino"
    done < "$MANIFIESTO"
    echo "Copia terminada: $TOTAL archivo(s). No se ha hecho git add ni commit."
fi

echo ""
if [ "$SIMULAR" -eq 1 ]; then
    echo "--- Estado actual de la clase (la simulación no ha cambiado nada) ---"
else
    echo "--- Estado de la clase tras la copia ---"
fi
ESTADO=$(git -C "$CLASE_DIR" status --short)
if [ -z "$ESTADO" ]; then
    echo "(sin cambios)"
else
    N_ESTADO=$(printf '%s\n' "$ESTADO" | grep -c . || true)
    printf '%s\n' "$ESTADO" | head -n 30
    if [ "$N_ESTADO" -gt 30 ]; then
        echo "... y $((N_ESTADO - 30)) más"
    fi
fi

COMMIT_ROBOT=$(git -C "$ROBOT_DIR" rev-parse --short HEAD 2>/dev/null || echo "POR_RELLENAR")
echo "Commit del robot: $COMMIT_ROBOT (anótalo en docs/hitos/H4.md)"
