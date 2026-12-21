"""Lado de la esquiva según el recorrido libre de cada arco (puro; lo calcula el guardián de chasis, ``search_memory``).

``arc_free_cm = (izquierda, derecha)``: cm que el chasis puede avanzar con la dirección máxima hacia ese lado sin pasar del
margen de la memoria. Por debajo de ``ARC_VETO_CM`` (= ``look_ahead_cm`` del guardián) el guardián vetaría el giro: pedirlo
solo gasta marcha atrás (presupuesto 3 s / 40 s) en esquivas que luego se quedan paradas. Solo ELIGE lado; nunca desbloquea.
"""

from __future__ import annotations

import math
from typing import Any

ARC_VETO_CM = 10.0


def open_sign(sign: float, arc_free_cm: tuple[float, float] | None) -> tuple[float, bool]:
    """(lado final, ambos_vetados). Si el lado elegido está vetado y el otro no, se cambia; sin datos válidos, igual."""
    if arc_free_cm is None or len(arc_free_cm) != 2 or not all(
            isinstance(v, (int, float)) and math.isfinite(v) for v in arc_free_cm):
        return sign, False
    left, right = arc_free_cm
    own, other = (right, left) if sign > 0 else (left, right)
    if own >= ARC_VETO_CM:
        return sign, False
    if other >= ARC_VETO_CM:
        return -sign, False
    return sign, True


class ArcFeed:
    """Calcula ``arc_free_cm`` con el guardián cada ``refresh_s`` (cacheado). Nunca lanza: sin información (None) si falla."""

    def __init__(self, guard: Any, enabled: bool = True, refresh_s: float = 0.2) -> None:
        self._guard, self._enabled, self._refresh_s = guard, enabled, refresh_s
        self._at, self._value = float("-inf"), None

    def get(self, now: float, pose: tuple[float, float, float]) -> tuple[float, float] | None:
        if not self._enabled:
            return None
        if not 0.0 <= now - self._at < self._refresh_s:
            self._at = now
            try:
                self._value = self._guard.arc_free_cm(now, pose)
            except Exception:  # noqa: BLE001 - nunca hacia el bucle de control
                self._value = None
        return self._value
