"""Enlace del proceso de control con el supervisor de parada (H3).

El control solo debe mover si el supervisor está vivo (supervisor.hb reciente)
y no hay parada enclavada (stop.latch). Si el operador decide ejecutar sin
supervisor, debe hacerlo de forma explícita: entonces la parada depende solo
del propio proceso Python (si muere, el MCU de la HAT puede conservar la última
orden de motor).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from robotica.heartbeat import boot_clock

SUPERVISOR_FILE = "supervisor.hb"
LATCH_FILE = "stop.latch"
DEFAULT_MAX_AGE_S = 1.0


@dataclass(frozen=True)
class SupervisorState:
    ready: bool
    reason: str


def read_latch(run_dir: Path) -> str | None:
    """Contenido del latch (motivo y hora) o None si no existe."""
    try:
        return (Path(run_dir) / LATCH_FILE).read_text(encoding="utf-8", errors="replace").strip() or "(sin motivo)"
    except FileNotFoundError:
        return None
    except OSError as error:
        # Si no se puede leer, se trata como enclavado: es el lado seguro.
        return f"(latch ilegible: {error})"


def check_supervisor(run_dir: Path, *, max_age_s: float = DEFAULT_MAX_AGE_S,
                     clock: Callable[[], float] = boot_clock) -> SupervisorState:
    """ready solo con supervisor.hb reciente y sin stop.latch."""
    latch = read_latch(run_dir)
    if latch is not None:
        return SupervisorState(False, f"parada enclavada: {latch}")
    path = Path(run_dir) / SUPERVISOR_FILE
    try:
        beat = float(path.read_text(encoding="ascii").strip())
    except FileNotFoundError:
        return SupervisorState(False, "supervisor ausente: no existe supervisor.hb")
    except (OSError, ValueError) as error:
        return SupervisorState(False, f"supervisor.hb ilegible: {error}")
    age = clock() - beat
    if not (-0.5 <= age <= max_age_s):  # edad negativa grande = reloj incoherente
        return SupervisorState(False, f"supervisor.hb no es reciente (edad {age:.2f} s)")
    return SupervisorState(True, "supervisor activo")
