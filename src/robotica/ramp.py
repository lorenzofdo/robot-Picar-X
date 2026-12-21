"""Modo rampa: subida con más potencia, confirmada por una persona y acotada en tiempo.

Con un solo ultrasonido el robot no distingue una rampa de un obstáculo: los dos dan
una distancia que baja al acercarse, y el robot se para delante (``HOLD`` por
``OBSTACLE_STOP_DISTANCE``). Por eso aquí **no se adivina**: mientras el robot está
parado ante «algo», el panel ofrece «ES UNA RAMPA: SUBIR» y solo si una persona lo
confirma, ``RampAssist`` sube recto con la potencia de rampa (40-50 %) durante como
mucho ``max_s`` segundos. Después vuelve a la potencia normal (30 %) y a la política
de siempre.

Durante la subida sigue habiendo paradas: cualquier parada de la misión (panel,
enlace, supervisor, botón, teclado) la corta igual que siempre, y además se corta si
el ultrasonido ve algo a ``stop_cm`` o menos (en una rampa el haz apunta a la
superficie inclinada y no baja de ~h/tan(pendiente), unos 10-20 cm), o si el sensor
deja de dar lecturas válidas más de ``max_blind_s``. Al acabar el tiempo, si delante
hay más que la distancia normal de parada, el robot sigue en crucero sin pararse en
mitad de la pendiente.

Envuelve cualquier política con ``step(distance, now[, grises])`` y ``state``; no lee
sensores ni mueve motores (pura, el tiempo lo aporta quien llama).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from robotica.autonomy import DriveCommand, MotionState

RAMP_SPEEDS = (0.40, 0.45, 0.50, 0.60, 0.70)
MIN_RAMP_STOP_CM = 8.0
MAX_RAMP_S = 5.0
OFFER_REASON = "OBSTACLE_STOP_DISTANCE"

REASON_CLIMB = "RAMP_CLIMB"
REASON_CLIMB_DONE = "RAMP_DONE"
REASON_RAMP_OBSTACLE = "RAMP_OBSTACLE"
REASON_RAMP_SENSOR = "RAMP_SENSOR_INVALID"

REJECT_NOT_HELD = "RAMP_NOT_AVAILABLE"  # solo con el robot parado ante algo
REJECT_BUSY = "RAMP_ALREADY_CLIMBING"


@dataclass(frozen=True)
class RampConfig:
    speed: float = 0.40
    max_s: float = 3.0
    stop_cm: float = 10.0
    max_blind_s: float = 0.6

    def __post_init__(self) -> None:
        if self.speed not in RAMP_SPEEDS:
            raise ValueError(f"la potencia de rampa debe ser una de {RAMP_SPEEDS}")
        if not _finite(self.max_s) or not 0.5 <= self.max_s <= MAX_RAMP_S:
            raise ValueError(f"max_s debe estar entre 0,5 y {MAX_RAMP_S:g} s")
        if not _finite(self.stop_cm) or not MIN_RAMP_STOP_CM <= self.stop_cm <= 25.0:
            raise ValueError(f"stop_cm debe estar entre {MIN_RAMP_STOP_CM:g} y 25 cm")
        if not _finite(self.max_blind_s) or not 0 < self.max_blind_s <= 1.0:
            raise ValueError("max_blind_s debe estar en (0, 1]")


class RampAssist:
    """Política envoltorio: la de siempre, más la subida confirmada."""

    def __init__(self, base: Any, config: RampConfig) -> None:
        if not isinstance(config, RampConfig):
            raise ValueError("config debe ser RampConfig")
        self._base = base
        self._config = config
        self._offered = False
        self._climb_since: float | None = None
        self._last_valid: float | None = None
        self._last_distance: float | None = None
        self.climbs = 0

    @property
    def state(self) -> MotionState:
        return MotionState.RAMP if self.climbing else self._base.state

    @property
    def climbing(self) -> bool:
        return self._climb_since is not None

    @property
    def ramp_offered(self) -> bool:
        """El panel puede ofrecer «ES UNA RAMPA: SUBIR» (robot parado ante algo)."""
        return self._offered and not self.climbing

    def request_climb(self, now_s: float) -> tuple[bool, str]:
        """Confirmación humana de que lo que hay delante es la rampa."""
        if self.climbing:
            return False, REJECT_BUSY
        if not self._offered:
            return False, REJECT_NOT_HELD
        self._climb_since = float(now_s)
        self._last_valid = float(now_s)
        self._offered = False
        self.climbs += 1
        return True, "RAMP_ACCEPTED"

    def step(self, distance_cm: float | None, now_s: float, *extra: Any) -> DriveCommand:
        valid = _finite(distance_cm) and distance_cm > 0
        if valid:
            self._last_distance = float(distance_cm)
        if self.climbing:
            command = self._climb_step(distance_cm if valid else None, now_s)
            if command is not None:
                return command
        command = self._base.step(distance_cm, now_s, *extra)
        self._offered = command.state is MotionState.HOLD and command.reason == OFFER_REASON
        return command

    def _climb_step(self, distance: float | None, now_s: float) -> DriveCommand | None:
        config = self._config
        if distance is not None:
            self._last_valid = now_s
            if distance <= config.stop_cm:
                return self._end_climb(REASON_RAMP_OBSTACLE)
        elif now_s - (self._last_valid or now_s) > config.max_blind_s:
            return self._end_climb(REASON_RAMP_SENSOR)
        if now_s - (self._climb_since or now_s) >= config.max_s:
            self._climb_since = None
            # Arriba (o casi): si hay sitio, seguir en crucero sin parar en la pendiente.
            resume = getattr(self._base, "resume_cruise", None)
            if callable(resume) and self._last_distance is not None:
                resume(now_s)
            return None  # decide la política de siempre (para si hay algo cerca)
        return DriveCommand(config.speed, 0.0, MotionState.RAMP, REASON_CLIMB)

    def _end_climb(self, reason: str) -> DriveCommand:
        self._climb_since = None
        self._offered = False
        return DriveCommand(0.0, 0.0, MotionState.HOLD, reason)


def _finite(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))
