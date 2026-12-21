"""Monitor de progreso al avanzar (patrón SimpleProgressChecker de Nav2).

Puro: sin hardware. Combina el voto visual de ``motion_check.assess_motion``
con la variación del ultrasonido. ``stuck=None`` significa "sin información":
quien lo use no debe decidir nada con él.

Fotogramas: ``camera_grabber.Frame`` (width, height, rgb RGB888) ya es
compatible por duck typing con ``motion_check.assess_motion``; no hace falta
convertir JPEG. ``moving_from_frames`` lo envuelve sin lanzar excepciones.
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable

from robotica.motion_check import assess_motion

WINDOW_S = 2.5
MIN_VISUAL_VOTES = 3
SPEED_THRESHOLD = 1.0
DISTANCE_DELTA_CM = 4.0


@dataclass(frozen=True)
class ProgressStatus:
    stuck: bool | None
    reason: str


def moving_from_frames(before: Any, after: Any) -> bool | None:
    """``assess_motion(before, after).moving``; None ante fotogramas inválidos."""
    try:
        return assess_motion(before, after).moving
    except Exception:  # noqa: BLE001 - nunca hacia el bucle de control
        return None


def _finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class ProgressMonitor:
    def __init__(self, window_s: float = WINDOW_S, min_visual_votes: int = MIN_VISUAL_VOTES,
                 speed_threshold: float = SPEED_THRESHOLD, distance_delta_cm: float = DISTANCE_DELTA_CM,
                 monotonic: Callable[[], float] = time.monotonic) -> None:
        self._window = window_s
        self._min_votes = min_visual_votes
        self._speed_threshold = speed_threshold
        self._delta = distance_delta_cm
        self._monotonic = monotonic
        self._samples: deque[tuple[float, bool | None, float | None]] = deque()
        self._start: float | None = None

    def reset(self) -> None:
        """Llamar al cambiar de maniobra."""
        self._samples.clear()
        self._start = None

    def update(self, now: float | None, commanded_speed: float, moving: bool | None,
               distance_cm: float | None) -> ProgressStatus:
        try:
            return self._update(now, commanded_speed, moving, distance_cm)
        except Exception:  # noqa: BLE001
            self.reset()
            return ProgressStatus(None, "error interno")

    def _update(self, now: Any, speed: Any, moving: Any, distance: Any) -> ProgressStatus:
        now = self._monotonic() if now is None else now
        if not _finite(now) or not _finite(speed):
            return ProgressStatus(None, "entrada no válida")
        if speed <= self._speed_threshold:
            self.reset()
            return ProgressStatus(None, "sin orden de avance")
        if self._start is None:
            self._start = now
        vote = moving if isinstance(moving, bool) else None
        self._samples.append((now, vote, float(distance) if _finite(distance) else None))
        while self._samples and self._samples[0][0] < now - self._window:
            self._samples.popleft()
        if now - self._start < self._window:
            return ProgressStatus(None, "ventana incompleta")
        return self._decide()

    def _approaching(self, dists: list[float]) -> bool:
        """La distancia baja de forma neta entre el inicio y el final de la ventana (no basta con que fluctúe:
        el ruido del eco no es avance)."""
        if len(dists) < 2:
            return False
        edge = 2 if len(dists) >= 4 else 1
        return sum(dists[:edge]) / edge - sum(dists[-edge:]) / edge > self._delta

    def _decide(self) -> ProgressStatus:
        votes = [v for _, v, _ in self._samples if v is not None]
        dists = [d for _, _, d in self._samples if d is not None]
        trues, falses = votes.count(True), votes.count(False)
        if self._approaching(dists):
            return ProgressStatus(False, "distancia disminuyendo")
        if len(votes) >= self._min_votes and falses > len(votes) / 2:
            return ProgressStatus(True, "sin movimiento visual ni cambio de distancia")
        if trues >= 1 and trues >= falses:
            return ProgressStatus(False, "movimiento visual")
        return ProgressStatus(None, "información insuficiente")
