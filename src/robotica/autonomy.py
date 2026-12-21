"""Política pura de conducción autónoma con un ultrasonido frontal.

Decide, en cada ciclo, velocidad y ángulo de dirección a partir de la distancia
frontal. No lee sensores ni mueve motores: devuelve una orden que el ejecutor
aplica. Dos modos:

- ``ESPERAR`` (lo que pide el reto): avanza recto; ante un obstáculo a la
  distancia de parada se detiene y reanuda solo cuando el obstáculo se retira y
  la vía sigue despejada durante un tiempo de confirmación.
- ``SORTEAR``: al acercarse a la distancia de esquiva gira la dirección hacia el
  lado configurado hasta ver la vía libre, después contragira el mismo tiempo
  para volver a la trayectoria y sigue recto. Si se acerca a la distancia de
  parada, se detiene como en ``ESPERAR``.

Sin marcha atrás en los modos de ``AutonomyPolicy`` (esperar / sortear). La marcha atrás
opt-in del modo línea vive en ``line_drive`` (``DriveCommand.reverse``). Ante una lectura inválida repetida durante más de
``max_blind_s`` se detiene (0 = sin tolerancia: para en el mismo ciclo). Todos los umbrales son de software y no sustituyen
una distancia de frenado medida.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
from math import isfinite


class DriveMode(str, Enum):
    ESPERAR = "ESPERAR"
    SORTEAR = "SORTEAR"
    LINEA = "LINEA"  # seguimiento de línea con grises (ver line_drive.py); el obstáculo usa ESPERAR


class MotionState(str, Enum):
    CRUISE = "CRUISE"
    AVOID_OUT = "AVOID_OUT"  # girando para apartarse del obstáculo
    AVOID_BACK = "AVOID_BACK"  # contragiro para volver a la trayectoria
    HOLD = "HOLD"  # detenido por obstáculo o sensor; reanuda al ver la vía libre
    BLOCKED = "BLOCKED"  # esquiva fallida o línea perdida: parado y NO reanuda (la misión enclava la parada)
    STATION = "STATION"  # modo LINEA: llegada a la bahía; la misión para e inspecciona
    RAMP = "RAMP"  # subiendo la rampa con más potencia tras confirmarlo una persona (ver ramp.py)


MAX_STEER_DEG = 25.0
MIN_SPEED = 0.20
LINE_RESUME_MARGIN_CM = 5.0  # modo línea: tras una parada reanuda con el obstáculo a > stop_cm + esto
# Límite de la misión: 1,0 (decisión del equipo el 15-12-2026: con menos potencia no gira bien en la
# pista del H4). Por defecto se sigue usando DEFAULT_SPEED; el umbral de parada sube solo con la
# velocidad (mission_cli.stop_distance_cm).
MAX_SPEED = 1.0
DEFAULT_SPEED = 0.30


@dataclass(frozen=True)
class AutonomyConfig:
    mode: DriveMode
    stop_cm: float
    avoid_cm: float
    clear_cm: float
    cruise_speed: float = 0.30
    avoid_speed: float = 0.30
    avoid_side: str = "LEFT"
    avoid_steer_deg: float = 20.0
    clear_confirm_s: float = 2.0
    max_avoid_s: float = 4.0
    max_blind_s: float = 0.6
    max_avoid_total_s: float = 8.0
    max_avoid_attempts: int = 3
    # 16-dic: parado, reanuda con el obstáculo a > stop_cm + LINE_RESUME_MARGIN_CM (avanza hasta la distancia
    # de parada y ahí para y el panel pregunta) en vez de exigir vía libre a > clear_cm. Línea y RECTO.
    approach_to_stop: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.mode, DriveMode):
            raise ValueError("mode debe ser DriveMode")
        if not isinstance(self.approach_to_stop, bool):
            raise ValueError("approach_to_stop debe ser booleano")
        numbers = (self.stop_cm, self.avoid_cm, self.clear_cm, self.cruise_speed, self.avoid_speed,
                   self.avoid_steer_deg, self.clear_confirm_s, self.max_avoid_s)
        if not all(_positive(value) for value in numbers):
            raise ValueError("todos los umbrales deben ser números positivos y finitos")
        if not _positive(self.max_blind_s) and not (
                isinstance(self.max_blind_s, (int, float)) and not isinstance(self.max_blind_s, bool)
                and self.max_blind_s == 0):
            raise ValueError("max_blind_s debe ser 0 (sin tolerancia) o un número positivo y finito")
        if not 10 <= self.stop_cm < self.avoid_cm <= self.clear_cm <= 300:
            raise ValueError("se exige 10 <= stop_cm < avoid_cm <= clear_cm <= 300")
        for speed in (self.cruise_speed, self.avoid_speed):
            if not MIN_SPEED <= speed <= MAX_SPEED:
                raise ValueError(f"las velocidades deben estar entre {MIN_SPEED} y {MAX_SPEED}")
        if self.avoid_side not in {"LEFT", "RIGHT"}:
            raise ValueError("avoid_side debe ser LEFT o RIGHT")
        if self.avoid_steer_deg > MAX_STEER_DEG:
            raise ValueError(f"avoid_steer_deg no puede superar {MAX_STEER_DEG}")
        if self.max_blind_s > 1.0 or self.clear_confirm_s > 5.0 or self.max_avoid_s > 10.0:
            raise ValueError("max_blind_s <= 1, clear_confirm_s <= 5 y max_avoid_s <= 10")
        if not _positive(self.max_avoid_total_s) or self.max_avoid_total_s > 20.0:
            raise ValueError("max_avoid_total_s debe estar en (0, 20]")
        if (isinstance(self.max_avoid_attempts, bool) or not isinstance(self.max_avoid_attempts, int)
                or not 1 <= self.max_avoid_attempts <= 5):
            raise ValueError("max_avoid_attempts debe estar entre 1 y 5")


@dataclass(frozen=True)
class DriveCommand:
    speed: float  # 0 = parado; nunca negativa
    steer_deg: float  # positivo = derecha, negativo = izquierda
    state: MotionState
    reason: str
    reverse: bool = False  # True: marcha atrás a ``speed`` (solo la búsqueda de línea de line_drive)


@dataclass(frozen=True)
class _Memory:
    # Arranca parado: no se mueve hasta ver la vía libre durante clear_confirm_s.
    state: MotionState = MotionState.HOLD
    since_s: float = 0.0
    last_valid_s: float | None = None
    clear_since_s: float | None = None
    avoid_out_s: float = 0.0
    avoid_started_total_s: float = 0.0  # tiempo acumulado en esquiva
    avoid_attempts: int = 0


class AutonomyPolicy:
    """Máquina de estados determinista; el tiempo lo aporta quien llama."""

    def __init__(self, config: AutonomyConfig) -> None:
        if not isinstance(config, AutonomyConfig):
            raise ValueError("config debe ser AutonomyConfig")
        self._config = config
        self._memory: _Memory | None = None

    @property
    def state(self) -> MotionState:
        return self._memory.state if self._memory else MotionState.HOLD

    def step(self, distance_cm: float | None, now_s: float) -> DriveCommand:
        if self._memory is None:
            self._memory = _Memory(since_s=now_s)
        distance = distance_cm if _positive(distance_cm) else None
        memory = self._track_validity(self._memory, distance, now_s)
        command, memory = self._decide(memory, distance, now_s)
        self._memory = memory
        return command

    def resume_cruise(self, now_s: float) -> None:
        """Tras subir la rampa (ramp.py): seguir en crucero sin la espera de vía libre.

        No ordena nada por sí sola: el siguiente ``step`` aplica los umbrales de siempre
        (si hay algo a la distancia de parada, se detiene). Un bloqueo no se levanta.
        """
        memory = self._memory or _Memory(since_s=now_s)
        if memory.state is MotionState.BLOCKED:
            return
        self._memory = replace(memory, state=MotionState.CRUISE, since_s=now_s, clear_since_s=None,
                               last_valid_s=now_s)

    def _track_validity(self, memory: _Memory, distance: float | None, now_s: float) -> _Memory:
        if distance is not None:
            return replace(memory, last_valid_s=now_s)
        return memory

    def _decide(self, memory: _Memory, distance: float | None, now_s: float) -> tuple[DriveCommand, _Memory]:
        config = self._config
        if memory.state is MotionState.BLOCKED:
            return self._stop_command(memory, "AVOID_GIVE_UP"), memory
        blind_s = now_s - (memory.last_valid_s if memory.last_valid_s is not None else memory.since_s)
        if distance is None:
            if config.max_blind_s == 0 or blind_s > config.max_blind_s or memory.state is MotionState.HOLD:
                return self._hold(memory, now_s, "SENSOR_INVALID")
            return self._keep_previous(memory, "SENSOR_GAP_TOLERATED")
        if distance <= config.stop_cm:
            return self._hold(memory, now_s, "OBSTACLE_STOP_DISTANCE")
        handler = {
            MotionState.CRUISE: self._cruise,
            MotionState.AVOID_OUT: self._avoid_out,
            MotionState.AVOID_BACK: self._avoid_back,
            MotionState.HOLD: self._held,
        }[memory.state]
        return handler(memory, distance, now_s)

    def _cruise(self, memory: _Memory, distance: float, now_s: float) -> tuple[DriveCommand, _Memory]:
        config = self._config
        if config.mode is DriveMode.SORTEAR and distance <= config.avoid_cm:
            return self._begin_avoid(memory, now_s, "AVOID_START")
        return self._straight(memory, "PATH_CLEAR")

    def _begin_avoid(self, memory: _Memory, now_s: float, reason: str) -> tuple[DriveCommand, _Memory]:
        if memory.avoid_attempts >= self._config.max_avoid_attempts:
            return self._block(memory, now_s, "AVOID_TOO_MANY_ATTEMPTS")
        memory = replace(memory, state=MotionState.AVOID_OUT, since_s=now_s, clear_since_s=None,
                         avoid_attempts=memory.avoid_attempts + 1)
        return self._steer_away(memory, reason)

    def _avoid_out(self, memory: _Memory, distance: float, now_s: float) -> tuple[DriveCommand, _Memory]:
        config = self._config
        elapsed = now_s - memory.since_s
        if elapsed > config.max_avoid_s:
            return self._block(memory, now_s, "AVOID_TIMEOUT")
        if memory.avoid_started_total_s + elapsed > config.max_avoid_total_s:
            return self._block(memory, now_s, "AVOID_TOTAL_TIME_EXCEEDED")
        if distance > config.clear_cm:
            clear_since = memory.clear_since_s if memory.clear_since_s is not None else now_s
            if now_s - clear_since >= config.clear_confirm_s / 4:
                memory = replace(memory, state=MotionState.AVOID_BACK, since_s=now_s, avoid_out_s=elapsed,
                                 clear_since_s=None, avoid_started_total_s=memory.avoid_started_total_s + elapsed)
                return self._steer_back(memory, "AVOID_RETURN")
            memory = replace(memory, clear_since_s=clear_since)
        else:
            memory = replace(memory, clear_since_s=None)
        return self._steer_away(memory, "AVOIDING")

    def _avoid_back(self, memory: _Memory, distance: float, now_s: float) -> tuple[DriveCommand, _Memory]:
        if self._config.mode is DriveMode.SORTEAR and distance <= self._config.avoid_cm:
            return self._begin_avoid(memory, now_s, "AVOID_RESTART")
        if now_s - memory.since_s >= memory.avoid_out_s:
            memory = replace(memory, state=MotionState.CRUISE, since_s=now_s)
            return self._straight(memory, "AVOID_DONE")
        return self._steer_back(memory, "AVOID_RETURNING")

    def _held(self, memory: _Memory, distance: float, now_s: float) -> tuple[DriveCommand, _Memory]:
        config = self._config
        # Modo línea (16-dic): algo lejos no lo deja parado sin preguntar; avanza hasta la distancia de
        # parada (ahí se para y el panel pregunta). Fuera de línea, la vía libre de siempre (clear_cm).
        resume_cm = (min(config.clear_cm, config.stop_cm + LINE_RESUME_MARGIN_CM)
                     if config.approach_to_stop or config.mode is DriveMode.LINEA else config.clear_cm)
        if distance <= resume_cm:
            memory = replace(memory, clear_since_s=None)
            return self._stop_command(memory, "WAITING_OBSTACLE_REMOVAL"), memory
        clear_since = memory.clear_since_s if memory.clear_since_s is not None else now_s
        memory = replace(memory, clear_since_s=clear_since)
        if now_s - clear_since < config.clear_confirm_s:
            return self._stop_command(memory, "CONFIRMING_PATH_CLEAR"), memory
        memory = replace(memory, state=MotionState.CRUISE, since_s=now_s, clear_since_s=None)
        return self._straight(memory, "RESUME_PATH_CLEAR")

    # --- órdenes -----------------------------------------------------------
    def _block(self, memory: _Memory, now_s: float, reason: str) -> tuple[DriveCommand, _Memory]:
        memory = replace(memory, state=MotionState.BLOCKED, since_s=now_s, clear_since_s=None)
        return self._stop_command(memory, reason), memory

    def _hold(self, memory: _Memory, now_s: float, reason: str) -> tuple[DriveCommand, _Memory]:
        if memory.state is not MotionState.HOLD:
            memory = replace(memory, state=MotionState.HOLD, since_s=now_s, clear_since_s=None)
        else:
            memory = replace(memory, clear_since_s=None)
        return self._stop_command(memory, reason), memory

    def _keep_previous(self, memory: _Memory, reason: str) -> tuple[DriveCommand, _Memory]:
        if memory.state is MotionState.AVOID_OUT:
            return self._steer_away(memory, reason)
        if memory.state is MotionState.AVOID_BACK:
            return self._steer_back(memory, reason)
        return self._straight(memory, reason)

    def _straight(self, memory: _Memory, reason: str) -> tuple[DriveCommand, _Memory]:
        return DriveCommand(self._config.cruise_speed, 0.0, memory.state, reason), memory

    def _steer_away(self, memory: _Memory, reason: str) -> tuple[DriveCommand, _Memory]:
        return DriveCommand(self._config.avoid_speed, self._away_deg(), memory.state, reason), memory

    def _steer_back(self, memory: _Memory, reason: str) -> tuple[DriveCommand, _Memory]:
        return DriveCommand(self._config.avoid_speed, -self._away_deg(), memory.state, reason), memory

    def _stop_command(self, memory: _Memory, reason: str) -> DriveCommand:
        return DriveCommand(0.0, 0.0, memory.state, reason)

    def _away_deg(self) -> float:
        sign = -1.0 if self._config.avoid_side == "LEFT" else 1.0
        return sign * self._config.avoid_steer_deg


def _positive(value: object) -> bool:
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and isfinite(float(value)) and float(value) > 0)
