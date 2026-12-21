"""Modo SORTEAR de la misión continua: avanza recto y rodea lo que tiene delante.

Envuelve ``AutonomyPolicy`` en modo ``SORTEAR`` (gira al llegar a ``avoid_cm`` hasta ver la vía
libre y contragira para volver a la trayectoria). Si aun así queda parado delante de algo
(``stop_cm``) más de ``HOLD_BEFORE_BACKUP_S``, retrocede despacio girando hacia el lado contrario
al de esquiva durante ``BACKUP_S`` (con Ackermann el morro se abre hacia el lado de esquiva) y
vuelve a intentarlo con una política nueva. Como mucho ``MAX_BACKUPS`` veces por tramo; después
se queda esperando como en RECTO (al quitar el obstáculo sigue).

Pura: no lee sensores ni mueve motores; el tiempo lo aporta quien llama. La marcha atrás va por
``DriveCommand.reverse`` (el runner la aplica con ``drive_backward`` y respeta el árbitro).
"""

from __future__ import annotations

from dataclasses import replace
from typing import Callable

from robotica.autonomy import MIN_SPEED, AutonomyConfig, AutonomyPolicy, DriveCommand, DriveMode, MotionState

HOLD_BEFORE_BACKUP_S = 0.8  # parado ante algo este tiempo → maniobra marcha atrás
BACKUP_S = 0.8  # duración de cada retroceso (lento, a MIN_SPEED)
MAX_BACKUPS = 4  # retrocesos por tramo; después espera como RECTO
BACKUP_REASON = "AVOID_BACKUP"
STOP_REASONS = frozenset({"OBSTACLE_STOP_DISTANCE", "WAITING_OBSTACLE_REMOVAL"})
SORTEAR_MIN_AVOID_MARGIN_CM = 30.0  # la esquiva empieza al menos 30 cm antes del umbral de parada


def sortear_config(base: AutonomyConfig) -> AutonomyConfig:
    """Config de SORTEAR a partir de la de RECTO: esquiva con margen suficiente antes de la parada."""
    avoid_cm = min(300.0, max(base.avoid_cm, base.stop_cm + SORTEAR_MIN_AVOID_MARGIN_CM))
    clear_cm = min(300.0, max(base.clear_cm, avoid_cm + 15.0))
    return replace(base, mode=DriveMode.SORTEAR, avoid_cm=avoid_cm, clear_cm=clear_cm,
                   max_avoid_attempts=5, max_avoid_total_s=20.0)


class SortearDrive:
    """Política del modo SORTEAR: esquiva y, si se queda encajado, retrocede y reintenta."""

    def __init__(self, config: AutonomyConfig,
                 make_inner: Callable[[AutonomyConfig], AutonomyPolicy] = AutonomyPolicy) -> None:
        if not isinstance(config, AutonomyConfig) or config.mode is not DriveMode.SORTEAR:
            raise ValueError("SortearDrive exige AutonomyConfig en modo SORTEAR")
        self._config = config
        self._make_inner = make_inner
        self._inner = make_inner(config)
        self._held_since: float | None = None
        self._backup_since: float | None = None
        self.backups = 0

    @property
    def state(self) -> MotionState:
        return MotionState.AVOID_OUT if self._backup_since is not None else self._inner.state

    def step(self, distance_cm: float | None, now_s: float, *_extra: object) -> DriveCommand:
        if self._backup_since is not None:
            if now_s - self._backup_since < BACKUP_S:
                return self._backup_command()
            # Fin del retroceso: política nueva que arranca en crucero y esquiva al ver el obstáculo.
            self._backup_since = None
            self._inner = self._make_inner(self._config)
            self._inner.resume_cruise(now_s)
        command = self._inner.step(distance_cm, now_s)
        close = (isinstance(distance_cm, (int, float)) and not isinstance(distance_cm, bool)
                 and 0 < distance_cm <= self._config.avoid_cm)
        if command.speed > 0 or command.reason not in STOP_REASONS or not close:
            self._held_since = None
            return command
        if self._held_since is None:
            self._held_since = now_s
        if now_s - self._held_since >= HOLD_BEFORE_BACKUP_S and self.backups < MAX_BACKUPS:
            self.backups += 1
            self._held_since = None
            self._backup_since = now_s
            return self._backup_command()
        return command

    def _backup_command(self) -> DriveCommand:
        # Marcha atrás con la dirección contraria a la de esquiva: el morro queda apuntando al hueco.
        away = -1.0 if self._config.avoid_side == "LEFT" else 1.0
        steer = -away * self._config.avoid_steer_deg
        return DriveCommand(MIN_SPEED, steer, MotionState.AVOID_OUT, BACKUP_REASON, reverse=True)
