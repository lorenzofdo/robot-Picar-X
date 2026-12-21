#!/bin/sh
# Instala un modelo ya entrenado y validado en models/vN y apunta models/actual a él.
#
#   sh scripts/instalar_modelo.sh CARPETA [--version vN] [--models-dir DIR]
#   sh scripts/instalar_modelo.sh --revertir [--models-dir DIR]
#
# CARPETA es la salida del entrenamiento (model.tflite, labels.txt, metadata.json). Antes de
# copiar nada comprueba el SHA-256 del modelo contra metadata.json y valida labels.txt
# (tools/verificar_modelo.py). Nunca sobrescribe una versión: si vN existe, se niega.
# Sin --version usa la siguiente libre (v2 como mínimo: v1 es el modelo anterior a este flujo).
#
# models/actual es un ENLACE SIMBÓLICO relativo a vN: se cambia con rename(2) (ln + mv -T),
# que es atómico, así un corte de luz de la Pi nunca deja un modelo a medias, y es instantáneo
# aunque el modelo pese. Si el sistema de archivos no admite enlaces (FAT/exFAT en un USB) o se
# fuerza con UAX_SIN_ENLACES=1, se usa COPIA (cp a un temporal y mv), menos atómica pero válida.
# Si models/actual era una carpeta de un despliegue anterior, se conserva como v1 (o previo-FECHA).
# La versión anterior queda en models/.anterior_version; --revertir intercambia actual y anterior.
set -eu

project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
models_dir="$project_dir/models"
version=""
source_dir=""
revert=0

die() {
    printf 'Error: %s\n' "$*" >&2
    exit 1
}

usage() {
    sed -n '2,5p' "$0" | sed 's/^# \{0,1\}//'
}

need_value() {
    [ "$1" -ge 2 ] || die "falta el valor de $2"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --models-dir) need_value $# "$1"; models_dir=$2; shift 2 ;;
        --version) need_value $# "$1"; version=$2; shift 2 ;;
        --revertir) revert=1; shift ;;
        -h|--ayuda) usage; exit 0 ;;
        -*) die "opción desconocida: $1" ;;
        *) [ -z "$source_dir" ] || die "solo se admite una carpeta de modelo"; source_dir=$1; shift ;;
    esac
done

command -v python3 >/dev/null 2>&1 || die "no se encontró python3 en el PATH"

sha_of() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$1" | cut -d' ' -f1
    else
        shasum -a 256 "$1" | cut -d' ' -f1
    fi
}

recorded_current() {
    if [ -f "$models_dir/.actual_version" ]; then cat "$models_dir/.actual_version"; fi
}

# Versión a la que apunta models/actual (marcador, o el destino del enlace si no hay marcador).
detect_current() {
    current=$(recorded_current)
    if [ -z "$current" ] && [ -L "$models_dir/actual" ]; then
        current=$(basename "$(readlink "$models_dir/actual")")
    fi
    printf '%s' "$current"
}

# Cambia models/actual a la versión $1 (enlace relativo atómico, o copia si no hay enlaces).
switch_to() {
    target=$1
    tmp="$models_dir/.actual.$$"
    old="$models_dir/.actual.old.$$"
    if [ "${UAX_SIN_ENLACES:-0}" != 1 ] && ln -s "$target" "$tmp" 2>/dev/null; then
        if [ -d "$models_dir/actual" ] && [ ! -L "$models_dir/actual" ]; then mv "$models_dir/actual" "$old"; fi
        mv -T "$tmp" "$models_dir/actual"
        rm -rf "$old"
    else
        rm -rf "$tmp"
        cp -a "$models_dir/$target" "$tmp"
        if [ -L "$models_dir/actual" ]; then rm -f "$models_dir/actual"; fi
        if [ -d "$models_dir/actual" ]; then mv "$models_dir/actual" "$old"; fi
        mv "$tmp" "$models_dir/actual"
        rm -rf "$old"
    fi
}

finish() {
    installed=$(sha_of "$models_dir/actual/model.tflite")
    printf 'models/actual -> %s\nSHA-256 instalado: %s\n' "$1" "$installed"
    [ -z "${2:-}" ] || [ "$installed" = "$2" ] || die "el SHA-256 de models/actual ($installed) no es el esperado ($2)"
}

next_version() {
    highest=0
    for entry in "$models_dir"/v[0-9]*; do
        [ -d "$entry" ] || continue
        number=${entry##*/v}
        case "$number" in *[!0-9]*) continue ;; esac
        [ "$number" -le "$highest" ] || highest=$number
    done
    next=$((highest + 1))
    [ "$next" -ge 2 ] || next=2
    printf 'v%s' "$next"
}

preserve_legacy() {
    # models/actual como carpeta sin marcador = despliegue anterior a este flujo: se conserva.
    if [ -d "$models_dir/actual" ] && [ ! -L "$models_dir/actual" ] && [ ! -f "$models_dir/.actual_version" ]; then
        kept=v1
        [ ! -e "$models_dir/$kept" ] || kept="previo-$(date +%Y%m%dT%H%M%S)"
        mv "$models_dir/actual" "$models_dir/$kept"
        printf '%s\n' "$kept" > "$models_dir/.actual_version"
        printf 'AVISO: el models/actual anterior se conserva como %s\n' "$kept" >&2
    fi
}

record() {  # $1 = versión que queda activa, $2 = la que se sustituye (puede estar vacía)
    if [ -n "$2" ]; then printf '%s\n' "$2" > "$models_dir/.anterior_version"; fi
    printf '%s\n' "$1" > "$models_dir/.actual_version"
}

do_revert() {
    [ -f "$models_dir/.anterior_version" ] || die "no hay versión anterior registrada: nada que revertir"
    previous=$(cat "$models_dir/.anterior_version")
    [ -f "$models_dir/$previous/model.tflite" ] || die "la versión anterior $previous no está en $models_dir"
    current=$(detect_current)
    switch_to "$previous"
    record "$previous" "$current"
    finish "$previous" ""
}

do_install() {
    [ -n "$source_dir" ] || { usage >&2; die "indica la carpeta del modelo (o --revertir)"; }
    [ -d "$source_dir" ] || die "no existe la carpeta $source_dir"
    if [ -n "$version" ]; then
        case "$version" in v|v*[!0-9]*|[!v]*) die "--version debe ser vN (por ejemplo v2)" ;; esac
    fi
    expected=$(python3 -B "$project_dir/tools/verificar_modelo.py" "$source_dir") ||
        die "el modelo de $source_dir no es válido: no se instala nada"
    mkdir -p "$models_dir"
    [ -n "$version" ] || version=$(next_version)
    [ ! -e "$models_dir/$version" ] || die "$models_dir/$version ya existe: no se sobrescribe (usa otra --version)"
    stage="$models_dir/.stage.$$"
    trap 'rm -rf "$stage"' EXIT
    mkdir "$stage"
    cp "$source_dir/model.tflite" "$source_dir/labels.txt" "$source_dir/metadata.json" "$stage/"
    [ "$(sha_of "$stage/model.tflite")" = "$expected" ] || die "la copia de model.tflite no coincide con el original"
    mv "$stage" "$models_dir/$version"
    preserve_legacy
    previous=$(detect_current)
    switch_to "$version"
    record "$version" "$previous"
    finish "$version" "$expected"
}

if [ "$revert" = 1 ]; then do_revert; else do_install; fi
