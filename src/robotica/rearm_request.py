"""Petición de rearme del supervisor desde el panel (sin terminal).

El control (proceso no root) escribe `<run_dir>/ctl/rearm.request` con dos
líneas, NOMBRE y la hora epoch. El supervisor (root, deploy/supervisor/
uax-supervisor.sh) la atiende en su bucle con las mismas comprobaciones del
rearme por CLI, la registra con el nombre y la borra. Una petición de más de
10 s está caducada y el supervisor la ignora. Este módulo solo lee/escribe
ficheros: no ejecuta nada y no toca GPIO.
"""

from __future__ import annotations

import logging
import os
import re
import stat
import tempfile
import time
from pathlib import Path

LOGGER = logging.getLogger(__name__)

REQUEST_FILE = "rearm.request"
LATCH_FILE = "stop.latch"
ARMED_FILE = "armed"
CONTROL_SUBDIR = "ctl"
REQUEST_MAX_AGE_S = 10.0
_READ_LIMIT = 200
# Mismo conjunto que valida el supervisor (2-40 letras, espacios o guion).
NAME_PATTERN = r"[A-Za-zÁÉÍÓÚÜÑáéíóúüñ -]{2,40}"
_NAME_RE = re.compile(NAME_PATTERN)
_LETTER_RE = re.compile(r"[A-Za-zÁÉÍÓÚÜÑáéíóúüñ]")
_REASON_RE = re.compile(r"[^A-Za-z0-9_:.-]")


def valid_name(name: object) -> bool:
    """Nombre aceptable: 2-40 caracteres, con al menos una letra."""
    return (isinstance(name, str) and _NAME_RE.fullmatch(name) is not None
            and _LETTER_RE.search(name) is not None)


def _read_small(path: Path) -> str | None:
    """Lee como mucho 200 bytes de un fichero regular que no sea symlink; None si no."""
    try:
        info = os.lstat(path)
        if not stat.S_ISREG(info.st_mode):
            return None
        with open(path, "rb") as handle:
            return handle.read(_READ_LIMIT).decode("utf-8", errors="replace")
    except OSError:
        return None


def _exists(path: Path) -> bool:
    try:
        os.lstat(path)
    except OSError:
        return False
    return True


def _pending(ctl: Path, now: float) -> bool:
    """Hay una petición vigente (no caducada) en ctl."""
    text = _read_small(ctl / REQUEST_FILE)
    if text is None:
        return False
    lines = text.split("\n")
    try:
        written = float(lines[1].strip())
    except (IndexError, ValueError):
        return False
    return -2.0 <= now - written <= REQUEST_MAX_AGE_S


def supervisor_state(run_dir: Path) -> dict:
    """Estado del supervisor para el snapshot del panel (solo lectura de ficheros).

    Claves: armed, latched, latch_reason, rearm_pending, panel_rearm_allowed.
    armed/latched son None si no se puede saber (el directorio de ejecución no
    existe). panel_rearm_allowed: el panel puede pedir el rearme (latch con motivo
    en lista blanca y sin ctl/armed).
    """
    root = Path(run_dir)
    ctl = root / CONTROL_SUBDIR
    if not root.is_dir():
        return {"armed": None, "latched": None, "latch_reason": None,
                "rearm_pending": False, "panel_rearm_allowed": False}
    latched = _exists(root / LATCH_FILE)
    reason = _latch_reason(root) if latched else None
    armed = _exists(ctl / ARMED_FILE)
    return {
        "armed": armed,
        "latched": latched,
        "latch_reason": reason,
        "rearm_pending": _pending(ctl, time.time()),
        "panel_rearm_allowed": latched and not armed and reason_allows_panel_rearm(reason),
    }


def _latch_reason(root: Path) -> str:
    text = _read_small(root / LATCH_FILE)
    first = text.split(None, 1)[0] if text and text.strip() else ""
    return _REASON_RE.sub("_", first)[:64] or "DESCONOCIDO"


def reason_allows_panel_rearm(reason: str | None) -> bool:
    """Cualquier motivo se puede rearmar desde el panel (decisión del equipo, 16-dic; mismo criterio que el
    supervisor). Siguen haciendo falta nombre, casilla, misión sin armar y latido de control fresco."""
    return bool(reason)


def request_rearm(run_dir: Path, name: str, *, now: float | None = None) -> tuple[bool, str]:
    """Pide al supervisor que rearme. Devuelve (aceptada, motivo).

    Motivos: REARM_REQUESTED, INVALID_NAME, NOT_LATCHED, MISSION_ARMED,
    LATCH_NEEDS_CLI, REARM_PENDING, WRITE_FAILED.
    """
    if not valid_name(name):
        return False, "INVALID_NAME"
    root = Path(run_dir)
    ctl = root / CONTROL_SUBDIR
    stamp = time.time() if now is None else float(now)
    if not _exists(root / LATCH_FILE):
        return False, "NOT_LATCHED"
    if _exists(ctl / ARMED_FILE):
        return False, "MISSION_ARMED"
    reason = _latch_reason(root)
    if not reason_allows_panel_rearm(reason):
        LOGGER.warning("rearme desde el panel rechazado: bloqueo por %s (requiere CLI)", reason)
        return False, "LATCH_NEEDS_CLI"
    if _pending(ctl, stamp):
        return False, "REARM_PENDING"
    tmp: Path | None = None
    try:
        fd, tmp_name = tempfile.mkstemp(dir=ctl, prefix=".rearm.", suffix=".tmp")
        tmp = Path(tmp_name)
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(f"{name}\n{int(stamp)}\n")
        os.chmod(tmp, 0o644)
        os.replace(tmp, ctl / REQUEST_FILE)
    except OSError as error:
        LOGGER.error("no se puede escribir la petición de rearme: %s", error)
        if tmp is not None:
            try:
                tmp.unlink()
            except OSError:
                pass
        return False, "WRITE_FAILED"
    return True, "REARM_REQUESTED"
