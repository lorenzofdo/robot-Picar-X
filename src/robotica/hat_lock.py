"""Instancia única sobre la Robot HAT: un solo proceso (misión, mando o búsqueda) a la vez.

Bloqueo exclusivo no bloqueante sobre `<raíz>/ctl/hat.lock` (por defecto
/run/uax-robot/ctl/hat.lock, el mismo `ctl` de los latidos). El titular escribe
`<PID> <modo>` en el fichero; el kernel libera el bloqueo si el proceso muere,
así que un `kill -9` no deja la HAT bloqueada. El fichero no se borra al salir
(evita carreras), solo se vacía.

Backends: fcntl.flock en Linux; msvcrt.locking (1 byte lejos del texto) en
Windows, solo para pruebas. El backend es inyectable. Se toma ANTES de importar
robot_hat y solo en modo hardware real.
"""

from __future__ import annotations

import os
import re
import stat
from pathlib import Path
from typing import Any, Protocol

from robotica.heartbeat import default_control_dir

LOCK_FILE = "hat.lock"
EXIT_HAT_BUSY = 2
_MODE_RE = re.compile(r"[A-Za-z0-9_-]{1,24}")
_WIN_LOCK_OFFSET = 1 << 20  # el texto del titular queda legible para otros procesos


class HatBusyError(RuntimeError):
    """La HAT ya la tiene otro proceso. `pid`/`mode` son None si no se pudieron leer."""

    def __init__(self, mode: str | None, pid: int | None) -> None:
        self.mode, self.pid = mode, pid
        if mode is None or pid is None:
            text = "La HAT ya la usa otro proceso (titular desconocido)"
        else:
            text = f"La HAT ya la usa {mode} (PID {pid})"
        super().__init__(text)


class LockBackend(Protocol):
    def try_lock(self, fd: int) -> bool: ...
    def unlock(self, fd: int) -> None: ...


class _FlockBackend:
    def try_lock(self, fd: int) -> bool:
        import fcntl

        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            return False
        return True

    def unlock(self, fd: int) -> None:
        import fcntl

        fcntl.flock(fd, fcntl.LOCK_UN)


class _MsvcrtBackend:
    def try_lock(self, fd: int) -> bool:
        import msvcrt

        os.lseek(fd, _WIN_LOCK_OFFSET, os.SEEK_SET)
        try:
            msvcrt.locking(fd, msvcrt.LK_NBLCK, 1)
        except OSError:
            return False
        finally:
            os.lseek(fd, 0, os.SEEK_SET)
        return True

    def unlock(self, fd: int) -> None:
        import msvcrt

        os.lseek(fd, _WIN_LOCK_OFFSET, os.SEEK_SET)
        try:
            msvcrt.locking(fd, msvcrt.LK_UNLCK, 1)
        finally:
            os.lseek(fd, 0, os.SEEK_SET)


def _default_backend() -> LockBackend:
    return _MsvcrtBackend() if os.name == "nt" else _FlockBackend()


def default_lock_path() -> Path:
    return default_control_dir() / LOCK_FILE


def read_holder(path: Path | None = None) -> tuple[int, str] | None:
    """(PID, modo) anotados en el fichero, o None si no hay o no se entienden."""
    try:
        text = Path(path or default_lock_path()).read_text(encoding="ascii", errors="replace")
    except OSError:
        return None
    parts = text.split()
    if len(parts) != 2 or not parts[0].isdigit() or not _MODE_RE.fullmatch(parts[1]):
        return None
    return int(parts[0]), parts[1]


class HatLock:
    """Bloqueo ya tomado; libera con release() o al salir del `with`."""

    def __init__(self, fd: int, backend: LockBackend, path: Path, mode: str) -> None:
        self._fd: int | None = fd
        self._backend = backend
        self.path = path
        self.mode = mode

    def release(self) -> None:
        fd, self._fd = self._fd, None
        if fd is None:
            return
        try:
            os.ftruncate(fd, 0)
        except OSError:
            pass
        try:
            self._backend.unlock(fd)
        finally:
            os.close(fd)

    def __enter__(self) -> "HatLock":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.release()


def acquire_hat_lock(mode: str, path: Path | str | None = None, *,
                     backend: LockBackend | None = None) -> HatLock:
    """Toma el bloqueo o lanza HatBusyError con el titular. Errores de E/S se propagan (fallo seguro)."""
    if not isinstance(mode, str) or not _MODE_RE.fullmatch(mode):
        raise ValueError("el modo del bloqueo debe cumplir [A-Za-z0-9_-]{1,24}")
    target = Path(path) if path is not None else default_lock_path()
    lock_backend = backend or _default_backend()
    # O_NOFOLLOW: un enlace simbólico plantado en ctl/ no debe truncar otro fichero.
    fd = os.open(target, os.O_RDWR | os.O_CREAT | getattr(os, "O_NOFOLLOW", 0), 0o664)
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise OSError(f"{target} no es un fichero normal")
        try:
            os.fchmod(fd, 0o664)  # que otro lanzador del mismo grupo pueda abrirlo
        except (AttributeError, OSError):
            pass  # Windows o no somos el dueño: el permiso ya lo fijó quien lo creó
        if not lock_backend.try_lock(fd):
            holder = read_holder(target)
            raise HatBusyError(holder[1] if holder else None, holder[0] if holder else None)
        os.ftruncate(fd, 0)
        os.write(fd, f"{os.getpid()} {mode}\n".encode("ascii"))
    except BaseException:
        os.close(fd)
        raise
    return HatLock(fd, lock_backend, target, mode)


def acquire_or_report(mode: str, report: Any, path: Path | str | None = None) -> HatLock | None:
    """Para los CLI: toma el bloqueo o informa con `report(texto)` y devuelve None (salir con código 2)."""
    try:
        return acquire_hat_lock(mode, path)
    except HatBusyError as busy:
        report(str(busy))
    except OSError as error:
        report(f"No se pudo tomar el bloqueo de la HAT ({type(error).__name__}); no se arranca")
    return None


def acquire_for_motion_cli(mode: str, out: Any = None) -> HatLock | None:
    """Para los CLI de banco que mueven motores: como `acquire_or_report`, pero
    informa con un JSON {"outcome": "ERROR", "reason": "HAT_BUSY"} (stderr por
    defecto). Devuelve None si hay que salir con EXIT_HAT_BUSY (2).
    """
    import json
    import sys

    stream = out if out is not None else sys.stderr

    def report(text: str) -> None:
        print(json.dumps({"outcome": "ERROR", "reason": "HAT_BUSY", "detail": text}, ensure_ascii=False), file=stream)

    return acquire_or_report(mode, report)
