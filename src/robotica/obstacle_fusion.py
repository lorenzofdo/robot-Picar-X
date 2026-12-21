"""Ultrasonido robusto (``RangeFilter``) y fusión con cámara y precipicio (``fuse``).

Principio: nunca se declara LIBRE a ciegas, y un ultrasonido inválido nunca frena
en seco (solo reduce la velocidad; la parada real viene de precipicio, ultrasonido
válido cerca o del árbitro). Sin ultrasonido válido ni visión
concluyente el veredicto es LENTO con factor bajo, jamás LIBRE.
"""

from __future__ import annotations

import math
import statistics
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable

from robotica.vision_obstacle import VisionAssessment

QUALITY_OK = "OK"
QUALITY_HELD = "RETENIDA"
QUALITY_NONE = "SIN_DATO"

VERDICT_FREE = "LIBRE"
VERDICT_SLOW = "LENTO"
VERDICT_BLOCKED = "BLOQUEADO"

HELD_FACTOR = 0.7
MIN_SLOW_FACTOR = 0.15
BLIND_FREE_FACTOR = 0.5
BLIND_UNKNOWN_FACTOR = 0.3
VISION_ONLY_FACTOR = 0.4
BLIND_BLOCKED_FACTOR = 0.2  # cámara ve obstáculo sin ultrasonido: arrastrarse, nunca parar en seco


@dataclass(frozen=True)
class RangeEstimate:
    cm: float | None
    quality: str
    invalid_streak: int


def _is_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class RangeFilter:
    """Mediana en ventana, rechazo de inválidas y de picos sin confirmar, retención ``hold_s``."""

    def __init__(self, *, window: int = 5, max_jump_cm: float = 60.0, hold_s: float = 0.6,
                 min_cm: float = 2.0, max_cm: float = 300.0,
                 monotonic: Callable[[], float] = time.monotonic) -> None:
        if window < 1:
            raise ValueError("window debe ser >= 1")
        self._values: deque[float] = deque(maxlen=window)
        self._max_jump = max_jump_cm
        self._hold_s = hold_s
        self._min_cm = min_cm
        self._max_cm = max_cm
        self._clock = monotonic
        self._last_valid_at: float | None = None
        self._pending: float | None = None
        self._streak = 0

    def update(self, raw_cm: float | None) -> RangeEstimate:
        now = self._clock()
        if not _is_number(raw_cm) or not self._min_cm <= raw_cm <= self._max_cm:  # type: ignore[operator]
            self._streak += 1
            return self._held(now)
        value = float(raw_cm)  # type: ignore[arg-type]
        if self._is_unconfirmed_spike(value):
            self._pending = value
            self._streak = 0
            return self._held(now)
        if self._pending is not None and self._values and abs(value - statistics.median(self._values)) > self._max_jump:
            self._values.clear()  # salto confirmado por dos lecturas coherentes
            self._values.append(self._pending)
        self._pending = None
        self._values.append(value)
        self._last_valid_at = now
        self._streak = 0
        return RangeEstimate(statistics.median(self._values), QUALITY_OK, 0)

    def _is_unconfirmed_spike(self, value: float) -> bool:
        if not self._values or abs(value - statistics.median(self._values)) <= self._max_jump:
            return False
        return self._pending is None or abs(value - self._pending) > self._max_jump

    def _held(self, now: float) -> RangeEstimate:
        recent = self._last_valid_at is not None and now - self._last_valid_at <= self._hold_s
        if recent and self._values:
            return RangeEstimate(statistics.median(self._values), QUALITY_HELD, self._streak)
        self._values.clear()
        self._pending = None
        return RangeEstimate(None, QUALITY_NONE, self._streak)


@dataclass(frozen=True)
class ObstacleView:
    distance_cm: float | None
    range_quality: str
    vision: VisionAssessment | None
    cliff: str | None
    verdict: str
    speed_factor: float
    reason: str


def _from_range(cm: float, quality: str, stop_cm: float, slow_cm: float) -> tuple[str, float, str]:
    mult = HELD_FACTOR if quality == QUALITY_HELD else 1.0
    tag = f"ultrasonido {cm:.0f} cm ({quality})"
    if cm < stop_cm:
        return VERDICT_BLOCKED, 0.0, f"{tag} < {stop_cm:.0f} cm"
    if cm < slow_cm:
        ratio = (cm - stop_cm) / (slow_cm - stop_cm)
        return VERDICT_SLOW, max(MIN_SLOW_FACTOR, ratio) * mult, f"{tag} < {slow_cm:.0f} cm: lento"
    return VERDICT_FREE, mult, f"{tag}: despejado"


def _from_vision_only(vision: VisionAssessment | None) -> tuple[str, float, str]:
    if vision is not None and vision.blocked is True:
        return VERDICT_SLOW, BLIND_BLOCKED_FACTOR, "sin ultrasonido: la cámara ve obstáculo, avance mínimo"
    if vision is not None and vision.blocked is False:
        return VERDICT_SLOW, BLIND_FREE_FACTOR, "sin ultrasonido: cámara ve suelo libre"
    return VERDICT_SLOW, BLIND_UNKNOWN_FACTOR, "sin ultrasonido ni visión concluyente: avance mínimo"


def fuse(range_est: RangeEstimate, vision: VisionAssessment | None, cliff: str | None, *,
         stop_cm: float = 20.0, slow_cm: float = 45.0, vision_stop_score: float | None = None) -> ObstacleView:
    def view(verdict: str, factor: float, reason: str) -> ObstacleView:
        return ObstacleView(range_est.cm, range_est.quality, vision, cliff, verdict,
                            max(0.0, min(1.0, factor)), reason)

    if cliff is not None:
        return view(VERDICT_BLOCKED, 0.0, f"precipicio: {cliff}")
    if (vision_stop_score is not None and vision is not None and vision.blocked is True
            and vision.score >= vision_stop_score):
        # Obstáculo bajo casi llenando la imagen: el ultrasonido no lo ve, la cámara sí. Solo AÑADE parada.
        return view(VERDICT_BLOCKED, 0.0, f"la cámara ve un obstáculo muy cerca (score {vision.score:.2f})")
    if range_est.cm is None or range_est.quality == QUALITY_NONE:
        return view(*_from_vision_only(vision))
    verdict, factor, reason = _from_range(range_est.cm, range_est.quality, stop_cm, slow_cm)
    if verdict != VERDICT_BLOCKED and vision is not None and vision.blocked is True:
        verdict, factor = VERDICT_SLOW, min(factor, VISION_ONLY_FACTOR)
        reason += "; la cámara ve algo bajo"
    return view(verdict, factor, reason)
