"""Regla mínima, independiente del hardware, que prioriza la parada.

El sistema necesita además un mecanismo físico independiente para cortar la
actuación. Esta función solo evalúa una regla lógica y se puede probar sin Pi;
un adaptador software no sustituye ese mecanismo.

No es un mecanismo de seguridad suficiente: no detiene una orden en curso, no
enclava la parada, no corta energía y no verifica que el robot esté quieto.
"""

from __future__ import annotations

from datetime import datetime, timedelta
import math

from robotica.contracts import SensorObservation


def _finite_number(value: object) -> float | None:
    """Devuelve el valor como float finito, o None si no es un número válido."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if math.isfinite(number) else None


def _require_positive_finite(name: str, value: object) -> float:
    number = _finite_number(value)
    if number is None or number <= 0:
        raise ValueError(f"{name} debe ser un número finito mayor que 0")
    return number


def ultrasonic_inputs_from_observation(
    observation: SensorObservation,
    *,
    now: datetime,
    max_age: timedelta,
    previous_sequence: int | None = None,
) -> tuple[float | None, float | None]:
    """Convierte una observación de ultrasonido en entradas conservadoras.

    Solo una lectura válida, reciente, en centímetros y positiva llega a
    ``movement_allowed``. Si se facilita la secuencia anterior del mismo
    sensor, una secuencia repetida o menor también se bloquea: es una señal de
    flujo congelado, no una afirmación sobre el estado físico del sensor. El
    par ``(None, None)`` obliga a bloquear la orden lógica; no acredita ningún
    hecho físico ni autoriza movimiento por sí solo.
    """
    if observation.sensor_id != "ultrasonic_front" or observation.unit != "cm":
        return None, None
    if previous_sequence is not None:
        if isinstance(previous_sequence, bool) or not isinstance(previous_sequence, int):
            raise ValueError("previous_sequence debe ser un entero no negativo o None")
        if previous_sequence < 0:
            raise ValueError("previous_sequence debe ser un entero no negativo o None")
        if observation.sequence <= previous_sequence:
            return None, None
    if not observation.is_fresh(max_age=max_age, now=now):
        return None, None
    value = _finite_number(observation.value)
    if value is None or value <= 0:
        return None, None
    return value, (now - observation.observed_at).total_seconds()


def movement_allowed(
    *,
    emergency_stop: bool,
    network_connected: bool,
    obstacle_cm: float | None,
    obstacle_age_s: float | None,
    minimum_obstacle_cm: float,
    max_obstacle_age_s: float,
) -> bool:
    """Deniega movimiento si falta información fiable o hay un riesgo declarado.

    Un resultado ``True`` solo significa que esta regla no bloquea la orden:
    no acredita autorización humana, condiciones físicas ni puertas de seguridad.
    No debe conectarse a actuadores como autorización suficiente. La futura
    integración debe tratar cualquier excepción (por ejemplo, ValueError por un
    umbral sin medir) como bloqueo, nunca como permiso.

    Los indicadores deben ser exactamente ``True`` o ``False``; cualquier otro
    valor no autoriza. Una distancia no finita (infinita o NaN), no positiva o
    sin antigüedad conocida, o una lectura más vieja que ``max_obstacle_age_s``,
    tampoco autoriza. Los umbrales inválidos son un error de configuración y
    lanzan ValueError.
    """
    minimum_cm = _require_positive_finite("minimum_obstacle_cm", minimum_obstacle_cm)
    max_age_s = _require_positive_finite("max_obstacle_age_s", max_obstacle_age_s)
    if emergency_stop is not False or network_connected is not True:
        return False
    distance_cm = _finite_number(obstacle_cm)
    if distance_cm is None or distance_cm <= 0:
        return False
    age_s = _finite_number(obstacle_age_s)
    if age_s is None or age_s < 0 or age_s > max_age_s:
        return False
    return distance_cm > minimum_cm
