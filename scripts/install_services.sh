#!/bin/sh
# Instala (o desinstala) el supervisor de parada H3 en la Raspberry Pi.
# NUNCA se ejecuta automáticamente. Requiere root (sudo) y --confirmo.
#
#   sudo sh scripts/install_services.sh --confirmo [--grupo GRUPO]
#   sudo sh scripts/install_services.sh --desinstalar --confirmo
#   sh scripts/install_services.sh --simular      (solo muestra las acciones)
#   sudo sh scripts/install_services.sh --confirmo --habilitar   (SOLO tras pasar el banco)
#   sudo sh scripts/install_services.sh --confirmo --arranque-h4 [--habilitar-h4]
#       instala ADEMÁS uax-h4.service (misión en modo línea esperando INICIO al encender,
#       scripts/arranque_h4.sh). Sin --habilitar-h4 queda NO habilitado. --habilitar-h4 lo
#       habilita (y deshabilita uax-mision.service: no pueden convivir). Edite User= y las
#       rutas de la unidad instalada si el proyecto no está en /home/admin/robot-picar-x.
#
# Instala los scripts en /usr/local/lib/uax-robot y las unidades uax-mcu-hold y
# uax-supervisor en /etc/systemd/system; NO las habilita, NO las arranca ni
# mueve motores. Solo con --habilitar explícito se ejecuta systemctl enable, y
# eso únicamente tras pasar el banco (scripts/bench_stop_tests.sh). Habilitadas,
# en cada arranque se da un pulso de reset al MCU y queda el latch BOOT hasta un
# rearme manual: uax-supervisor.sh --rearmar --confirmado-por NOMBRE.
#
# GRUPO (obligatorio, no vacío) es el grupo del usuario de control: escribe en
# /run/uax-robot/ctl (root:GRUPO 1770). Por defecto el grupo primario de
# SUDO_USER; si no hay SUDO_USER hay que pasar --grupo. Se guarda en
# /etc/default/uax-robot (0600 root, puede contener UAX_PANEL_TOKEN). Si ese
# fichero ya existe no se sobrescribe, pero debe tener UAX_RUN_GROUP no vacío.
# La raíz /run/uax-robot es root:root 0755: solo root escribe stop.latch.
#
# Variables para pruebas: LIB_DIR, UNIT_DIR, DEFAULTS_FILE, SYSTEMCTL.
set -u
project_dir=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
LIB_DIR=${LIB_DIR:-/usr/local/lib/uax-robot}
UNIT_DIR=${UNIT_DIR:-/etc/systemd/system}
DEFAULTS_FILE=${DEFAULTS_FILE:-/etc/default/uax-robot}
SYSTEMCTL=${SYSTEMCTL:-systemctl}

confirmed=0
uninstall=0
dry=0
habilitar=0
arranque_h4=0
habilitar_h4=0
grupo_arg=
expect_grupo=0
for arg in "$@"; do
    if [ "$expect_grupo" -eq 1 ]; then
        grupo_arg=$arg
        expect_grupo=0
        continue
    fi
    case $arg in
        --grupo) expect_grupo=1 ;;
        --confirmo) confirmed=1 ;;
        --desinstalar) uninstall=1 ;;
        --simular) dry=1 ;;
        --habilitar) habilitar=1 ;;
        --arranque-h4) arranque_h4=1 ;;
        --habilitar-h4) habilitar_h4=1 ;;
        -h|--ayuda) sed -n '2,30p' "$0"; exit 0 ;;
        *) printf 'Argumento desconocido: %s\n' "$arg" >&2; exit 2 ;;
    esac
done
if [ "$expect_grupo" -eq 1 ]; then
    printf '%s\n' 'Falta el nombre de grupo tras --grupo.' >&2
    exit 2
fi

if [ "$habilitar_h4" -eq 1 ] && [ "$arranque_h4" -ne 1 ]; then
    printf '%s\n' '--habilitar-h4 exige --arranque-h4.' >&2
    exit 2
fi

if [ "$dry" -eq 0 ]; then
    if [ "$confirmed" -ne 1 ]; then
        printf '%s\n' 'Falta --confirmo. Revise el encabezado del script y repita con --confirmo (o use --simular).' >&2
        exit 2
    fi
    if [ "$(id -u)" -ne 0 ]; then
        printf '%s\n' 'Debe ejecutarse como root: sudo sh scripts/install_services.sh --confirmo' >&2
        exit 1
    fi
fi

# Grupo de control: --grupo, o el grupo primario de SUDO_USER. Obligatorio al
# instalar (nunca se deja el directorio de latidos abierto a todos).
resolve_group() {
    grp=$grupo_arg
    if [ -z "$grp" ] && [ -n "${SUDO_USER:-}" ]; then
        grp=$(id -gn "$SUDO_USER" 2>/dev/null || true)
    fi
    if [ -e "$DEFAULTS_FILE" ]; then
        existing=$(sed -n 's/^UAX_RUN_GROUP=//p' "$DEFAULTS_FILE" 2>/dev/null | tail -n 1)
        if [ -z "$existing" ]; then
            printf 'ERROR: %s existe pero no define UAX_RUN_GROUP. Añádalo (grupo del usuario de control).\n' "$DEFAULTS_FILE" >&2
            exit 2
        fi
        return 0
    fi
    if [ -z "$grp" ]; then
        printf '%s\n' 'ERROR: falta el grupo del usuario de control (UAX_RUN_GROUP). Use --grupo GRUPO o ejecute con sudo desde su usuario.' >&2
        exit 2
    fi
    case $grp in
        *[!A-Za-z0-9._-]*) printf 'ERROR: nombre de grupo no válido: %s\n' "$grp" >&2; exit 2 ;;
    esac
    if [ "$dry" -eq 0 ] && ! getent group "$grp" >/dev/null 2>&1; then
        printf 'ERROR: el grupo %s no existe.\n' "$grp" >&2
        exit 2
    fi
}

run() {
    if [ "$dry" -eq 1 ]; then
        printf '[simulado] %s\n' "$*"
        return 0
    fi
    "$@"
}

scripts_list="uax-supervisor.sh uax-mcu-hold.sh"
units_list="uax-mcu-hold.service uax-supervisor.service"

if [ "$uninstall" -eq 1 ]; then
    for unit in uax-h4.service uax-supervisor.service uax-mcu-hold.service; do
        run "$SYSTEMCTL" disable --now "$unit" || true
    done
    for unit in $units_list uax-h4.service; do run rm -f "$UNIT_DIR/$unit"; done
    for s in $scripts_list; do run rm -f "$LIB_DIR/$s"; done
    run rmdir "$LIB_DIR" 2>/dev/null || true
    run "$SYSTEMCTL" daemon-reload
    printf '%s\n' 'Desinstalado. Se conserva '"$DEFAULTS_FILE"'. No se ha tocado GPIO5 ni los servicios en marcha.'
    exit 0
fi

resolve_group

if [ "$arranque_h4" -eq 1 ]; then
    for f in deploy/systemd/uax-h4.service scripts/arranque_h4.sh; do
        [ -f "$project_dir/$f" ] || { printf 'Falta %s\n' "$f" >&2; exit 1; }
    done
fi
for s in $scripts_list; do
    [ -f "$project_dir/deploy/supervisor/$s" ] || { printf 'Falta deploy/supervisor/%s\n' "$s" >&2; exit 1; }
done
for u in $units_list; do
    [ -f "$project_dir/deploy/systemd/$u" ] || { printf 'Falta deploy/systemd/%s\n' "$u" >&2; exit 1; }
done

run install -d -m 0755 -o root -g root "$LIB_DIR"
for s in $scripts_list; do
    run install -m 0755 -o root -g root "$project_dir/deploy/supervisor/$s" "$LIB_DIR/$s"
done
for u in $units_list; do
    run install -m 0644 -o root -g root "$project_dir/deploy/systemd/$u" "$UNIT_DIR/$u"
done

# /etc/default/uax-robot: 0600 root (puede contener UAX_PANEL_TOKEN).
if [ ! -e "$DEFAULTS_FILE" ]; then
    if [ "$dry" -eq 1 ]; then
        printf '[simulado] crear %s (0600 root) con UAX_RUN_GROUP=%s\n' "$DEFAULTS_FILE" "$grp"
    else
        (
            umask 077
            {
                printf '%s\n' '# Configuración de los servicios UAX (0600 root). UAX_RUN_GROUP: grupo del usuario de control.'
                printf 'UAX_RUN_GROUP=%s\n' "$grp"
            } > "$DEFAULTS_FILE"
        ) || { printf 'ERROR: no se pudo crear %s\n' "$DEFAULTS_FILE" >&2; exit 1; }
        chmod 0600 "$DEFAULTS_FILE"
        chown root:root "$DEFAULTS_FILE" 2>/dev/null || true
    fi
else
    printf 'Se conserva %s existente (se fuerzan permisos 0600 root).\n' "$DEFAULTS_FILE"
    run chmod 0600 "$DEFAULTS_FILE"
    run chown root:root "$DEFAULTS_FILE" 2>/dev/null || true
fi

if [ "$arranque_h4" -eq 1 ]; then
    run install -m 0644 -o root -g root "$project_dir/deploy/systemd/uax-h4.service" "$UNIT_DIR/uax-h4.service"
fi

run "$SYSTEMCTL" daemon-reload
if [ "$arranque_h4" -eq 1 ]; then
    if [ "$habilitar_h4" -eq 1 ]; then
        run "$SYSTEMCTL" disable uax-mision.service || true
        run "$SYSTEMCTL" enable uax-h4.service
        printf '%s\n' 'uax-h4.service HABILITADO (no arrancado): al encender lanzará la misión en modo línea esperando INICIO.'
    else
        printf '%s\n' 'uax-h4.service instalado, NO habilitado. Para habilitarlo: repita con --arranque-h4 --habilitar-h4.'
    fi
fi
if [ "$habilitar" -eq 1 ]; then
    run "$SYSTEMCTL" enable uax-mcu-hold.service uax-supervisor.service
    cat <<'EOT'
Instalado y HABILITADO (no arrancado). En el próximo arranque se dará un pulso
de reset al MCU de la HAT y quedará el latch BOOT. Para operar:
  1. Ejecute ANTES los ensayos de banco: sh scripts/bench_stop_tests.sh
  2. Rearme manual:
     sudo /usr/local/lib/uax-robot/uax-supervisor.sh --rearmar --confirmado-por SU_NOMBRE
EOT
else
    cat <<'EOT'
Instalado, NO habilitado ni arrancado. Para habilitarlo (solo tras pasar el banco,
sh scripts/bench_stop_tests.sh): repita con --habilitar.
EOT
fi
cat <<'EOT'
Arrancar ya: sudo systemctl start uax-supervisor (OJO: arrastra uax-mcu-hold por
Wants=, que da el pulso en GPIO5, pone D4/D5 en pull-down y crea el latch BOOT).
EOT
