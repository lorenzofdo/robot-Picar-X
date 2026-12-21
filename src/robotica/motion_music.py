"""Música mientras el robot se mueve (adelante o atrás); se corta al parar.

Solo es ambientación: nunca interviene en el movimiento ni en la seguridad. ``set_moving`` solo
cambia un estado deseado y avisa a un hilo propio, que es quien lanza o para el reproductor:
así un ``fork`` nunca se hace dentro del cerrojo de la HAT ni retrasa una parada.
Cualquier fallo (reproductor ausente, archivo inválido, altavoz) se registra y la música se apaga.

Reproductores (subprocess con lista de argumentos, sin shell):
  - .mp3 → ``mpg123 -q --loop -1`` (bucle infinito; ``sudo apt install mpg123``)
  - .wav → ``aplay -q`` (se relanza al terminar mientras siga en marcha)
En Linux el reproductor recibe SIGTERM si muere el proceso del robot (PR_SET_PDEATHSIG),
también con ``kill -9``: no queda música huérfana.

El archivo lo pone el equipo en la Pi (no se versiona: ``musica/`` está en .gitignore).
Se activa con ``--musica RUTA`` o con ``UAX_MUSICA=RUTA`` en ``datos/sesion.env``.
"""

from __future__ import annotations

import atexit
import logging
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable

LOGGER = logging.getLogger(__name__)

PLAYERS: dict[str, tuple[str, ...]] = {
    ".mp3": ("mpg123", "-q", "--loop", "-1"),
    ".wav": ("aplay", "-q"),
}
KILL_AFTER_S = 0.5
WORKER_PERIOD_S = 0.5
FAST_EXIT_S = 1.0  # un reproductor que muere antes de esto cuenta como fallo
MAX_FAST_EXITS = 3
PR_SET_PDEATHSIG = 1


def _enable_speaker() -> None:
    from robot_hat.utils import enable_speaker  # import perezoso: solo en la Pi

    enable_speaker()


def _die_with_parent() -> None:  # pragma: no cover - solo Linux, en el hijo tras fork
    import ctypes

    ctypes.CDLL("libc.so.6", use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGTERM)


class MotionMusic:
    """Arranca el reproductor al empezar a moverse y lo para al detenerse (desde su propio hilo)."""

    def __init__(self, path: str | Path, *, popen: Callable[..., Any] = subprocess.Popen,
                 which: Callable[[str], str | None] = shutil.which,
                 enable_speaker: Callable[[], None] = _enable_speaker,
                 register_exit: Callable[[Callable[[], None]], Any] = atexit.register,
                 monotonic: Callable[[], float] = time.monotonic, start_thread: bool = True) -> None:
        self._path = Path(path)
        self._popen = popen
        self._monotonic = monotonic
        self._proc: Any | None = None
        self._started_at = 0.0
        self._fast_exits = 0
        self._dying: list[Any] = []
        self._wanted = False
        self._closed = False
        self._wake = threading.Event()
        self._lock = threading.Lock()
        self._command = self._resolve_command(which)
        self._thread: threading.Thread | None = None
        if self._command is not None:
            try:
                enable_speaker()
            except Exception as error:  # noqa: BLE001 - el altavoz no debe tumbar la misión
                LOGGER.warning("música: no se pudo activar el altavoz de la HAT (%s); se intenta igual",
                               type(error).__name__)
            register_exit(self.close)
            if start_thread:
                self._thread = threading.Thread(target=self._run, name="musica", daemon=True)
                self._thread.start()

    @property
    def available(self) -> bool:
        return self._command is not None

    def _resolve_command(self, which: Callable[[str], str | None]) -> list[str] | None:
        if not self._path.is_file():
            LOGGER.warning("música desactivada: no existe %s", self._path)
            return None
        player = PLAYERS.get(self._path.suffix.lower())
        if player is None:
            LOGGER.warning("música desactivada: formato %s no admitido (usa .mp3 o .wav)", self._path.suffix)
            return None
        binary = which(player[0])
        if binary is None:
            LOGGER.warning("música desactivada: falta %s (sudo apt install %s)", player[0], player[0])
            return None
        return [binary, *player[1:], str(self._path)]

    def set_moving(self, moving: bool) -> None:
        """Llamado por el backend de motores en cada orden: solo marca el estado; nunca lanza ni bloquea."""
        moving = bool(moving)
        if moving != self._wanted:
            self._wanted = moving
            self._wake.set()

    def step(self) -> None:
        """Una pasada de reconciliación (la hace el hilo; los tests la llaman directamente)."""
        with self._lock:
            try:
                self._reap()
                if self._command is None or self._closed:
                    self._stop_player()
                    return
                if self._wanted:
                    self._ensure_playing()
                else:
                    self._stop_player()
            except Exception as error:  # noqa: BLE001 - la música nunca afecta al movimiento
                LOGGER.warning("música desactivada tras un fallo: %s", type(error).__name__)
                self._command = None
                self._stop_player()

    def _ensure_playing(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            return
        if self._proc is not None:  # terminó solo: ¿fallo rápido o fin de canción (.wav)?
            if self._monotonic() - self._started_at < FAST_EXIT_S:
                self._fast_exits += 1
                if self._fast_exits >= MAX_FAST_EXITS:
                    LOGGER.warning("música desactivada: el reproductor termina al instante (%d veces)",
                                   self._fast_exits)
                    self._command = None
                    self._proc = None
                    return
            else:
                self._fast_exits = 0
        kwargs: dict[str, Any] = {"stdin": subprocess.DEVNULL, "stdout": subprocess.DEVNULL,
                                  "stderr": subprocess.DEVNULL}
        if sys.platform.startswith("linux"):
            kwargs["preexec_fn"] = _die_with_parent
        self._proc = self._popen(self._command, **kwargs)
        self._started_at = self._monotonic()

    def _run(self) -> None:
        while not self._closed:
            self._wake.wait(WORKER_PERIOD_S)
            self._wake.clear()
            self.step()

    def close(self) -> None:
        self._closed = True
        self._wanted = False
        self._wake.set()
        with self._lock:
            self._stop_player()
            for proc in self._dying:
                try:
                    proc.wait(timeout=KILL_AFTER_S)
                except Exception:  # noqa: BLE001
                    try:
                        proc.kill()
                    except Exception:  # noqa: BLE001
                        LOGGER.warning("música: no se pudo terminar el reproductor")
            self._dying = []

    def _stop_player(self) -> None:
        proc, self._proc = self._proc, None
        if proc is None or proc.poll() is not None:
            return
        try:
            proc.terminate()
        except Exception:  # noqa: BLE001
            LOGGER.warning("música: no se pudo parar el reproductor")
        self._dying.append(proc)

    def _reap(self) -> None:
        self._dying = [proc for proc in self._dying if proc.poll() is None]


def build_motion_music(path: str | Path | None) -> MotionMusic | None:
    """MotionMusic si hay ruta y el reproductor está disponible; si no, None."""
    if not path:
        return None
    music = MotionMusic(path)
    return music if music.available else None
