"""Latidos en disco para el supervisor de parada independiente (H3).

Cada proceso escribe un fichero `<nombre>.hb` en el subdirectorio `ctl` del
directorio de ejecución (por defecto /run/uax-robot/ctl; la RAIZ se configura
con UAX_RUN_DIR). La raíz es de root (0755) y solo root escribe en ella
(supervisor.hb, stop.latch); `ctl` lo crea root con el grupo del usuario de
control (uax-mcu-hold). Este módulo NO crea `ctl`: si no existe, beat() y arm()
devuelven False (fallo seguro: sin latidos no hay movimiento). Las pruebas
crean `ctl` en su directorio temporal. El contenido es el
tiempo de CLOCK_BOOTTIME en segundos, como número decimal: es el mismo reloj
que el primer campo de /proc/uptime que lee el supervisor en shell. En sistemas
sin CLOCK_BOOTTIME (Windows, macOS) se usa time.monotonic como reserva; solo
sirve para pruebas, porque el supervisor real corre en la Pi.

La escritura es atómica (archivo temporal + os.replace) y `beat()` nunca lanza:
un fallo de escritura se registra una sola vez (hasta la siguiente escritura
correcta) y se devuelve False.
"""

from __future__ import annotations

import logging
import os
import re
import tempfile
import time
from pathlib import Path
from typing import Callable

LOGGER = logging.getLogger(__name__)

RUN_DIR_ENV = "UAX_RUN_DIR"
DEFAULT_RUN_DIR = "/run/uax-robot"
CONTROL_SUBDIR = "ctl"
ARMED_FILE = "armed"
STOP_REQUEST_FILE = "stop.request"
_MAX_REASON = 64
_NAME_RE = re.compile(r"[a-z]{1,16}")
_MODE_RE = re.compile(r"[A-Za-z0-9_-]{1,24}")


def boot_clock() -> float:
    """Segundos de CLOCK_BOOTTIME (Linux) o, si no existe, de time.monotonic."""
    clock_id = getattr(time, "CLOCK_BOOTTIME", None)
    if clock_id is not None:
        try:
            return time.clock_gettime(clock_id)
        except (OSError, AttributeError):
            pass
    return time.monotonic()


def default_run_dir() -> Path:
    """Directorio de ejecución: UAX_RUN_DIR si está definida, si no /run/uax-robot."""
    value = os.environ.get(RUN_DIR_ENV, "").strip()
    return Path(value) if value else Path(DEFAULT_RUN_DIR)


def default_control_dir() -> Path:
    """Subdirectorio `ctl` (escribible por el control) bajo la raíz de ejecución."""
    return default_run_dir() / CONTROL_SUBDIR


def _atomic_write(path: Path, text: str) -> None:
    # Nombre temporal único por escritura: el panel atiende peticiones en varios
    # hilos y con un nombre fijo por proceso dos latidos simultáneos se pisaban
    # (ENOENT en os.replace, visto en el robot el 24-11-2026).
    fd, tmp_name = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.", suffix=".tmp")
    tmp = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="ascii") as handle:
            handle.write(text)
        os.chmod(tmp, 0o644)
        os.replace(tmp, path)
    except OSError:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise


class HeartbeatWriter:
    """Escribe `<raíz>/ctl/<name>.hb` de forma atómica. Nombres válidos: [a-z]{1,16}."""

    def __init__(self, name: str, *, run_dir: Path | None = None,
                 clock: Callable[[], float] = boot_clock, mode: str | None = None,
                 pid: int | None = None) -> None:
        if not isinstance(name, str) or not _NAME_RE.fullmatch(name):
            raise ValueError("el nombre del latido debe cumplir [a-z]{1,16}")
        self._name = name
        root = Path(run_dir) if run_dir is not None else default_run_dir()
        self._run_dir = root / CONTROL_SUBDIR  # escribe en <raíz>/ctl
        self._clock = clock
        self._failure_logged = False
        self._pid = os.getpid() if pid is None else pid
        self._mode = mode if mode and _MODE_RE.fullmatch(mode) else name

    @property
    def path(self) -> Path:
        return self._run_dir / f"{self._name}.hb"

    def beat(self) -> bool:
        """Anota el instante actual. Devuelve False (sin lanzar) si no puede."""
        try:
            _atomic_write(self.path, f"{self._clock():.3f}\n")
        except Exception as error:  # noqa: BLE001 - el bucle de control no debe caer por esto
            if not self._failure_logged:
                self._failure_logged = True
                LOGGER.error("no se puede escribir el latido %s: %s", self.path, error)
            return False
        self._recovered()
        return True

    def _recovered(self) -> None:
        """Tras una escritura correcta, un fallo posterior se vuelve a anotar (una vez)."""
        if self._failure_logged:
            self._failure_logged = False
            LOGGER.info("latido %s recuperado: se vuelve a escribir", self.path)

    def arm(self) -> bool:
        """Crea el fichero `armed`: el supervisor empieza a exigir latidos."""
        return self._touch_armed(create=True)

    def disarm(self) -> bool:
        """Borra `armed` tras una parada limpia (reposo: no se exigen latidos).

        Si `armed` lo registró otro PID no lo borra (devuelve True: no hay nada
        propio que desarmar), para que un proceso no desarme a otro vivo.
        """
        owner = self._armed_owner()
        if owner is not None and owner != self._pid:
            LOGGER.warning("no se desarma: armed pertenece al PID %s, no a %s", owner, self._pid)
            return True
        return self._touch_armed(create=False)

    def _armed_owner(self) -> int | None:
        """PID anotado en `armed` ("<nombre> <t> <pid> <modo>"); None si falta o es antiguo."""
        try:
            parts = (self._run_dir / ARMED_FILE).read_text(encoding="ascii", errors="replace").split()
        except OSError:
            return None
        return int(parts[2]) if len(parts) >= 4 and parts[2].isdigit() else None

    def _touch_armed(self, *, create: bool) -> bool:
        target = self._run_dir / ARMED_FILE
        try:
            if create:
                _atomic_write(target, f"{self._name} {self._clock():.3f} {self._pid} {self._mode}\n")
            else:
                target.unlink(missing_ok=True)
        except Exception as error:  # noqa: BLE001
            if not self._failure_logged:
                self._failure_logged = True
                LOGGER.error("no se puede actualizar %s: %s", target, error)
            return False
        self._recovered()
        return True


CONFIRMED_TAG = "confirmada"


def request_external_stop(reason: str, *, run_dir: Path | None = None, confirmada: bool = False) -> bool:
    """Pide al supervisor que dispare la parada (crea `<raíz>/ctl/stop.request`).

    El motivo se sanea a [A-Za-z0-9_:-]{1,64}. Con `confirmada=True` (Python ya
    paró los motores: `_stop_motion` OK) la línea es "confirmada <motivo>" y el
    supervisor solo enclava, sin reset ni kill. Con False conserva el disparo
    completo. Escritura atómica; nunca lanza:
    devuelve False si no se pudo escribir (p. ej. ctl no existe).
    """
    try:
        clean = re.sub(r"[^A-Za-z0-9_:-]", "_", str(reason))[:_MAX_REASON] or "SIN_MOTIVO"
        root = Path(run_dir) if run_dir is not None else default_run_dir()
        _atomic_write(root / CONTROL_SUBDIR / STOP_REQUEST_FILE, (f"{CONFIRMED_TAG} " if confirmada else "") + clean + "\n")
    except Exception as error:  # noqa: BLE001 - se invoca durante una parada
        LOGGER.error("no se puede pedir la parada al supervisor: %s", error)
        return False
    return True
