"""Política pura de exploración direccional para H3, sin sensores ni motores.

Las lecturas izquierda/frente/derecha representan una futura exploración de un
único ultrasonido frontal tras giros limitados, o sensores equivalentes. Este
módulo no asume que ese escaneo exista en el robot actual y nunca ordena giro.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timedelta
from enum import Enum
import math

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.sensor_ids import ULTRASONIC_FRONT


class AvoidanceAction(str, Enum):
    ADVANCE = "ADVANCE"
    TURN_LEFT = "TURN_LEFT"
    TURN_RIGHT = "TURN_RIGHT"
    STOP = "STOP"


@dataclass(frozen=True)
class AvoidanceDecision:
    action: AvoidanceAction
    reason: str


def _distance(observation: SensorObservation, *, now: datetime, max_age: timedelta) -> float | None:
    if not isinstance(observation, SensorObservation):
        return None
    if observation.sensor_id != ULTRASONIC_FRONT or observation.unit != "cm":
        return None
    if observation.quality is not ObservationQuality.VALID or observation.value is None:
        return None
    if not observation.is_fresh(max_age=max_age, now=now):
        return None
    if isinstance(observation.value, bool) or not isinstance(observation.value, (int, float)):
        return None
    value = float(observation.value)
    return value if math.isfinite(value) and value > 0 else None


def decide_direction(
    *,
    front: SensorObservation,
    left: SensorObservation,
    right: SensorObservation,
    now: datetime,
    minimum_clearance_cm: float,
    max_age: timedelta,
    minimum_turn_advantage_cm: float,
) -> AvoidanceDecision:
    """Devuelve una propuesta lógica; ante duda, devuelve ``STOP``.

    No ejecuta la acción devuelta ni permite reanudar tras una parada. La capa
    física futura debe volver a comprobar su entorno antes de cada pulso.
    """
    if (not isinstance(now, datetime) or now.tzinfo is None or now.utcoffset() is None or
            not isinstance(max_age, timedelta) or max_age <= timedelta(0)):
        raise ValueError("now y max_age deben ser tiempos válidos")
    for value in (minimum_clearance_cm, minimum_turn_advantage_cm):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)) or value < 0:
            raise ValueError("los umbrales deben ser números finitos no negativos")
    if minimum_clearance_cm <= 0:
        raise ValueError("minimum_clearance_cm debe ser mayor que 0")

    readings = (front, left, right)
    sequences = [item.sequence for item in readings if isinstance(item, SensorObservation)]
    if (len(sequences) != 3 or any(isinstance(value, bool) or not isinstance(value, int) or value <= 0 for value in sequences)
            or len(set(sequences)) != 3):
        return AvoidanceDecision(AvoidanceAction.STOP, "SCAN_SEQUENCE_INVALID")
    distances = [_distance(item, now=now, max_age=max_age) for item in readings]
    if any(item is None for item in distances):
        return AvoidanceDecision(AvoidanceAction.STOP, "SCAN_INVALID")
    front_cm, left_cm, right_cm = distances
    if front_cm > minimum_clearance_cm:
        return AvoidanceDecision(AvoidanceAction.ADVANCE, "FRONT_CLEAR")
    left_clear, right_clear = left_cm > minimum_clearance_cm, right_cm > minimum_clearance_cm
    if not left_clear and not right_clear:
        return AvoidanceDecision(AvoidanceAction.STOP, "NO_CLEAR_DIRECTION")
    if left_clear and not right_clear:
        return AvoidanceDecision(AvoidanceAction.TURN_LEFT, "LEFT_ONLY_CLEAR")
    if right_clear and not left_clear:
        return AvoidanceDecision(AvoidanceAction.TURN_RIGHT, "RIGHT_ONLY_CLEAR")
    if abs(left_cm - right_cm) <= minimum_turn_advantage_cm:
        return AvoidanceDecision(AvoidanceAction.STOP, "AMBIGUOUS_DIRECTION")
    return AvoidanceDecision(
        AvoidanceAction.TURN_LEFT if left_cm > right_cm else AvoidanceAction.TURN_RIGHT,
        "MORE_CLEARANCE_LEFT" if left_cm > right_cm else "MORE_CLEARANCE_RIGHT",
    )
