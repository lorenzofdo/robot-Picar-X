"""Detección lógica de atasco: motores mandando avanzar sin que cambie la distancia.

Si se ordena avance y la distancia del ultrasonido no varía al menos
``min_change_cm`` durante ``window_s`` segundos, se considera atasco (choque,
rampa o rueda patinando). Solo se vigila por debajo de ``max_range_cm``: más
lejos, el ultrasonido puede leer siempre lo mismo aunque el robot avance, y eso
no es evidencia de atasco.

Es una regla lógica: la parada la ejecuta el ``StopArbiter``, no esta clase.

Robustez (opcional): ``median_n`` (impar) compara la mediana de las últimas lecturas, así
el ruido de ±1-2 cm del HC-SR04 ni rearma la ventana ni la enmascara; ``grace_s`` ignora
el primer tramo tras empezar a avanzar (arranque y aceleración).
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
import math
import statistics
import time


class StallDetector:
    def __init__(
        self,
        *,
        window_s: float,
        min_change_cm: float,
        max_range_cm: float,
        median_n: int = 1,
        grace_s: float = 0.0,
        max_gap_s: float = 0.0,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        for name, value in (
            ("window_s", window_s),
            ("min_change_cm", min_change_cm),
            ("max_range_cm", max_range_cm),
        ):
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} debe ser un número positivo")
        if isinstance(median_n, bool) or not isinstance(median_n, int) or median_n < 1 or median_n % 2 == 0:
            raise ValueError("median_n debe ser un entero impar >= 1")
        if not isinstance(grace_s, (int, float)) or not math.isfinite(grace_s) or grace_s < 0:
            raise ValueError("grace_s debe ser un número >= 0")
        if not isinstance(max_gap_s, (int, float)) or not math.isfinite(max_gap_s) or max_gap_s < 0:
            raise ValueError("max_gap_s debe ser un número >= 0")
        self._max_gap_s = float(max_gap_s)
        self._last_valid_at: float | None = None
        self._recent: deque[float] = deque(maxlen=median_n)
        self._grace_s = float(grace_s)
        self._driving_since: float | None = None
        self._window_s = float(window_s)
        self._min_change_cm = float(min_change_cm)
        self._max_range_cm = float(max_range_cm)
        self._monotonic = monotonic
        self._reference_cm: float | None = None
        self._since: float | None = None

    def reset(self) -> None:
        """Olvida la referencia: se llama al parar, al rearmar o al empezar una ronda."""
        self._reference_cm = None
        self._since = None
        self._recent.clear()

    def update(self, *, driving: bool, distance_cm: float | None) -> bool:
        """Devuelve True si hay atasco con esta nueva lectura."""
        if not driving:
            self._driving_since = None
            self.reset()
            return False
        now = self._monotonic()
        if self._driving_since is None:
            self._driving_since = now
        if now - self._driving_since < self._grace_s:
            self.reset()
            return False
        if distance_cm is None or not math.isfinite(distance_cm):
            # Sin eco: un hueco corto (<= max_gap_s) no borra la ventana; uno largo, sí.
            if self._last_valid_at is None or now - self._last_valid_at > self._max_gap_s:
                self.reset()
            return False
        if distance_cm > self._max_range_cm:
            # Fuera de alcance fiable: no hay evidencia de atasco ni de avance.
            self.reset()
            return False
        self._last_valid_at = now
        self._recent.append(float(distance_cm))
        distance_cm = statistics.median(self._recent)
        if self._reference_cm is None or abs(distance_cm - self._reference_cm) >= self._min_change_cm:
            # Primera lectura o el robot se ha movido: nueva referencia.
            self._reference_cm = distance_cm
            self._since = now
            return False
        assert self._since is not None
        return now - self._since >= self._window_s