"""Progreso en la pista (no un mapa): fases con sus tiempos, para el panel.

Fases: ESPERANDO, EN_RUTA, OBSTACULO, BAHIA, INSPECCION, FIN. Solo registra los cambios de fase
(una fase repetida no abre otra) y se acota para no crecer sin límite.
"""

from __future__ import annotations

from collections.abc import Callable
import threading
from typing import Any

PHASES = ("ESPERANDO", "EN_RUTA", "OBSTACULO", "BAHIA", "INSPECCION", "FIN")
MAX_PHASES = 60


class ProgressTracker:
    def __init__(self, monotonic: Callable[[], float]) -> None:
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._origin = monotonic()
        self._phases: list[dict[str, Any]] = [{"name": "ESPERANDO", "start_s": 0.0, "end_s": None}]

    def enter(self, phase: str) -> None:
        if phase not in PHASES:
            raise ValueError(f"fase desconocida: {phase}")
        with self._lock:
            now = round(max(0.0, self._monotonic() - self._origin), 2)
            if self._phases[-1]["name"] == phase:
                return
            if self._phases[-1]["name"] == "FIN" and phase != "ESPERANDO":
                return  # tras el FIN solo cabe empezar de nuevo
            self._phases[-1]["end_s"] = now
            self._phases.append({"name": phase, "start_s": now, "end_s": None})
            if len(self._phases) > MAX_PHASES:
                del self._phases[0]

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            now = round(max(0.0, self._monotonic() - self._origin), 2)
            return {"phase": self._phases[-1]["name"], "phases": [dict(p) for p in self._phases],
                    "elapsed_s": now}
