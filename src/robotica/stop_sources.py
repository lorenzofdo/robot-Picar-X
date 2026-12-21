"""Fuentes de parada adicionales (sin Ctrl+C) que alimentan al ``StopArbiter``.

* ``KeyboardStopSource``: ESPACIO, P o S en la terminal (tecla a tecla, sin Enter).
  Si ya vigilaba y la entrada termina (EOF) o falla, pide la parada
  ``KEYBOARD_LOST`` (igual que ``HAT_BUTTON_LOST`` con el botón).
* ``HatButtonStopSource``: botón USR de la Robot HAT V4 (GPIO25), solo lectura.

Son paradas **lógicas** dentro del proceso de la misión: si Python se cuelga,
dejan de funcionar. La parada que no depende de este proceso es el supervisor
externo (``deploy/supervisor``), que vigila el mismo botón USR de forma
independiente, y la física es el interruptor de la HAT. Estas fuentes son una
capa adicional, útil también sin supervisor instalado.

Limitaciones: la tecla solo llega si la terminal (SSH) está en primer plano y
con el foco en esa sesión; en la Pi el botón se lee con ``pinctrl get`` y nunca
se escribe en ningún GPIO.
"""

from __future__ import annotations

import atexit
from collections.abc import Callable, Mapping, Sequence
from contextlib import AbstractContextManager, contextmanager
import re
import subprocess
import sys
import threading
from typing import Any, Iterator, TextIO

from robotica.stop_arbiter import StopArbiter, StopSource

DEFAULT_KEYS: tuple[str, ...] = (" ", "p", "P", "s", "S")
KEY_POLL_S = 0.1
JOIN_TIMEOUT_S = 1.0
START_TIMEOUT_S = 2.0
PINCTRL_TIMEOUT_S = 1.0
DEBOUNCE_READS = 2
MAX_READ_FAILURES = 5
HAT_USR_PIN = 25

# Lector de una tecla: espera como máximo ``timeout`` s. Devuelve "" si no hubo
# tecla y None si el flujo terminó.
KeyRead = Callable[[float], "str | None"]
TerminalFactory = Callable[[TextIO], AbstractContextManager[KeyRead]]
LevelReader = Callable[[], str]


def _default_log(text: str) -> None:
    sys.stderr.write(f"[stop_sources] {text}\n")
    sys.stderr.flush()


def _key_label(key: str) -> str:
    return "SPACE" if key == " " else key.upper()


@contextmanager
def _posix_cbreak(stream: TextIO) -> Iterator[KeyRead]:
    import select
    import termios
    import tty

    import os

    fd = stream.fileno()
    saved = termios.tcgetattr(fd)
    tty.setcbreak(fd)  # conserva ISIG: Ctrl+C sigue siendo SIGINT

    def read(timeout: float) -> str | None:
        ready, _, _ = select.select([fd], [], [], timeout)
        if not ready:
            return ""
        # os.read evita el búfer de sys.stdin: con stream.read(1) los bytes de una
        # flecha o de teclas seguidas quedan en el búfer, select ya no los ve y un
        # ESPACIO posterior se quedaría retenido sin parar el robot.
        data = os.read(fd, 64)
        return data.decode("utf-8", "replace") if data else None

    try:
        yield read
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)


@contextmanager
def _windows_getwch(stream: TextIO) -> Iterator[KeyRead]:
    import msvcrt
    import time

    def read(timeout: float) -> str | None:
        deadline = time.monotonic() + timeout
        while True:
            if msvcrt.kbhit():
                return msvcrt.getwch()
            if time.monotonic() >= deadline:
                return ""
            time.sleep(0.01)

    yield read


def default_terminal_factory() -> TerminalFactory:
    return _windows_getwch if sys.platform == "win32" else _posix_cbreak


class KeyboardStopSource:
    """Hilo daemon que pide la parada al pulsar una de ``keys`` (sin Enter)."""

    def __init__(self, arbiter: StopArbiter, *, keys: Sequence[str] = DEFAULT_KEYS,
                 stream: TextIO | None = None, terminal_factory: TerminalFactory | None = None,
                 log: Callable[[str], None] = _default_log,
                 action_keys: Mapping[str, Callable[[], Any]] | None = None) -> None:
        if not keys or any(not isinstance(k, str) or len(k) != 1 for k in keys):
            raise ValueError("keys debe ser una secuencia de caracteres sueltos")
        actions = dict(action_keys or {})
        if any(not isinstance(k, str) or len(k) != 1 or not callable(v) for k, v in actions.items()):
            raise ValueError("action_keys debe mapear caracteres sueltos a funciones")
        if set(actions) & set(keys):
            raise ValueError("action_keys no puede reutilizar teclas de parada")
        self._arbiter = arbiter
        self._keys = frozenset(keys)
        self._actions = actions  # teclas que ejecutan una acción y NO paran
        self._stream = stream if stream is not None else sys.stdin
        self._factory = terminal_factory
        self._log = log
        self._stop_event = threading.Event()
        self._ready = threading.Event()
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._active = False
        self._started_ok = False

    @property
    def active(self) -> bool:
        return self._active

    def start(self) -> bool:
        """Arranca el hilo; False (y lo registra) si no hay TTY o el terminal falla."""
        with self._lock:
            if self._thread is not None:
                return self._started_ok
            if not self._is_tty():
                self._log("teclado de parada inactivo: la entrada no es un terminal (TTY)")
                return False
            # Antes de lanzar el hilo: aunque tarde en arrancar, al salir se para y
            # se restaura el terminal.
            atexit.register(self.stop)
            self._thread = threading.Thread(target=self._run, name="stop-keyboard", daemon=True)
            self._thread.start()
        self._ready.wait(START_TIMEOUT_S)
        return self._started_ok

    def stop(self) -> None:
        """Para el hilo y garantiza la restauración del terminal. Idempotente."""
        self._stop_event.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(JOIN_TIMEOUT_S)
        self._active = False
        atexit.unregister(self.stop)

    def _is_tty(self) -> bool:
        try:
            return bool(self._stream.isatty())
        except (AttributeError, ValueError, OSError):
            return False

    def _run(self) -> None:
        factory = self._factory or default_terminal_factory()
        try:
            with factory(self._stream) as read:
                self._active = True
                self._started_ok = True
                self._ready.set()
                self._loop(read)
        except Exception as error:  # termios.error, OSError, ImportError...
            self._log(f"teclado de parada desactivado: {type(error).__name__}: {error}")
            if self._started_ok:
                self._lost()
        finally:
            self._active = False
            self._ready.set()

    def _loop(self, read: KeyRead) -> None:
        while not self._stop_event.is_set():
            chunk = read(KEY_POLL_S)
            if chunk is None:
                self._log("teclado de parada: fin de la entrada")
                self._lost()
                return
            # La parada tiene prioridad sobre cualquier tecla de acción del mismo bloque.
            key = next((char for char in chunk if char in self._keys), None)
            if key is not None:
                self._arbiter.request(StopSource.KEYBOARD, f"KEY_{_key_label(key)}")
                return
            for char in chunk:
                action = self._actions.get(char)
                if action is not None:
                    self._run_action(char, action)

    def _lost(self) -> None:
        """Ya vigilaba y se perdió la terminal: la tecla ya no puede parar, así que se para."""
        if self._stop_event.is_set():
            return  # cierre normal con stop(): no es una pérdida
        self._log("AVISO: el teclado ya NO para el robot (KEYBOARD_LOST); se pide la parada")
        self._arbiter.request(StopSource.KEYBOARD, "KEYBOARD_LOST")

    def _run_action(self, key: str, action: Callable[[], Any]) -> None:
        try:
            action()
        except Exception as error:  # una acción rota nunca debe matar la escucha de la parada
            self._log(f"tecla de acción {key!r} fallida: {type(error).__name__}")


def parse_pinctrl_level(output: str) -> str:
    """Extrae 'hi' o 'lo' de la salida de ``pinctrl get`` (p. ej. ``25: ip pu | hi // GPIO25 = input``)."""
    match = re.search(r"\|\s*(hi|lo)\b", output or "")
    if match is None:
        raise ValueError(f"salida de pinctrl no reconocida: {output!r}")
    return match.group(1)


def read_pinctrl_level(pin: int, *, run: Callable[..., Any] = subprocess.run,
                       timeout_s: float = PINCTRL_TIMEOUT_S) -> str:
    """Lee el nivel del pin con ``pinctrl get <pin>``: solo lectura, sin shell."""
    result = run(["pinctrl", "get", str(pin)], capture_output=True, text=True,
                 timeout=timeout_s, check=False, shell=False)
    if result.returncode != 0:
        raise RuntimeError(f"pinctrl devolvió {result.returncode}")
    return parse_pinctrl_level(result.stdout)


class HatButtonStopSource:
    """Sondea el botón USR de la Robot HAT V4 (GPIO25) en solo lectura.

    Pide la parada tras ``DEBOUNCE_READS`` lecturas seguidas en nivel activo.
    Si el primer sondeo falla (o ``pinctrl`` no existe) se desactiva y lo informa;
    con ``fail_closed=True`` además pide la parada. Si ya estaba vigilando y falla
    ``MAX_READ_FAILURES`` veces seguidas, pide siempre la parada (``HAT_BUTTON_LOST``). El supervisor externo vigila el mismo botón de forma independiente.
    """

    def __init__(self, arbiter: StopArbiter, *, pin: int = HAT_USR_PIN, active_level: str = "lo",
                 period_s: float = 0.05, reader: LevelReader | None = None, fail_closed: bool = False,
                 log: Callable[[str], None] = _default_log) -> None:
        if active_level not in ("lo", "hi"):
            raise ValueError("active_level debe ser 'lo' o 'hi'")
        if not isinstance(pin, int) or isinstance(pin, bool) or not 0 <= pin <= 57:
            raise ValueError("pin fuera de rango")
        if not period_s > 0:
            raise ValueError("period_s debe ser positivo")
        self._arbiter = arbiter
        self._active_level = active_level
        self._period_s = period_s
        self._reader = reader or (lambda: read_pinctrl_level(pin))
        self._fail_closed = fail_closed
        self._log = log
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._active = False
        self._hits = 0
        self._failures = 0
        self._lock = threading.Lock()

    @property
    def active(self) -> bool:
        return self._active

    def start(self) -> bool:
        """Sondeo inicial; si falla, queda inactivo (o pide parada con fail_closed)."""
        with self._lock:
            if self._thread is not None:
                return self._active
            try:
                self._reader()
            except Exception as error:
                self._disable(f"{type(error).__name__}: {error}")
                return False
            self._active = True
            self._thread = threading.Thread(target=self._run, name="stop-hat-button", daemon=True)
            self._thread.start()
            return True

    def stop(self) -> None:
        self._stop_event.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(JOIN_TIMEOUT_S)
        self._active = False

    def poll_once(self) -> bool:
        """Una lectura con antirrebote. Devuelve False cuando el sondeo debe terminar."""
        try:
            level = self._reader()
            if level not in ("lo", "hi"):
                raise ValueError(f"nivel desconocido: {level!r}")
        except Exception as error:
            self._hits = 0
            self._failures += 1
            if self._failures >= MAX_READ_FAILURES:
                # Ya estaba vigilando: perder el botón en marcha siempre para.
                self._disable(f"{self._failures} lecturas fallidas: {type(error).__name__}: {error}",
                              stop_reason="HAT_BUTTON_LOST")
                return False
            return True
        self._failures = 0
        self._hits = self._hits + 1 if level == self._active_level else 0
        if self._hits >= DEBOUNCE_READS:
            self._arbiter.request(StopSource.HAT_BUTTON, "HAT_USR_BUTTON")
            return False
        return True

    def _run(self) -> None:
        while not self._stop_event.is_set():
            if not self.poll_once():
                break
            self._stop_event.wait(self._period_s)
        self._active = False

    def _disable(self, detail: str, *, stop_reason: str | None = None) -> None:
        self._active = False
        lost = " (HAT_BUTTON_LOST)" if stop_reason == "HAT_BUTTON_LOST" else ""
        self._log(f"botón HAT desactivado ({detail}){lost}")
        self._log("AVISO: el botón USR de la HAT NO para el robot ahora. "
                  f"Solución: ejecuta `sudo pinctrl set {HAT_USR_PIN} ip pu` y relanza la misión")
        if stop_reason is None and self._fail_closed:
            stop_reason = "HAT_BUTTON_UNREADABLE"
        if stop_reason is not None:
            self._arbiter.request(StopSource.HAT_BUTTON, stop_reason)


def start_stop_sources(arbiter: StopArbiter, *, keyboard: bool = True, hat_button: bool = True,
                       keyboard_options: dict[str, Any] | None = None,
                       hat_options: dict[str, Any] | None = None,
                       log: Callable[[str], None] = _default_log) -> list[Any]:
    """Arranca las fuentes pedidas y devuelve solo las que quedaron activas."""
    candidates: list[Any] = []
    if keyboard:
        candidates.append(KeyboardStopSource(arbiter, log=log, **(keyboard_options or {})))
    if hat_button:
        candidates.append(HatButtonStopSource(arbiter, log=log, **(hat_options or {})))
    return [source for source in candidates if source.start()]


def stop_all(sources: Sequence[Any]) -> None:
    """Para todas las fuentes; un fallo en una no impide parar las demás."""
    for source in sources:
        try:
            source.stop()
        except Exception as error:
            _default_log(f"error al parar {type(source).__name__}: {error}")
