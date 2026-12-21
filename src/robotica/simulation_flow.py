"""Unión explícita de sensores, regla lógica y controlador simulado.

Es un adaptador de pruebas H2: no accede a hardware ni convierte una lectura
favorable en permiso para mover el robot. El resultado ``accepted=True`` solo
indica que la cadena lógica no bloqueó una solicitud simulada.
"""

from __future__ import annotations

from datetime import datetime, timedelta

from robotica.contracts import CommandOperation, CommandResult, RoundController, RoundRequest, SensorReader
from robotica.safety import movement_allowed, ultrasonic_inputs_from_observation


def request_round_if_not_blocked(
    *,
    reader: SensorReader,
    controller: RoundController,
    request: RoundRequest,
    now: datetime,
    max_observation_age: timedelta,
    previous_ultrasonic_sequence: int | None,
    emergency_stop: bool,
    network_connected: bool,
    minimum_obstacle_cm: float,
    max_obstacle_age_s: float,
) -> CommandResult:
    """Solicita una ronda simulada solo si la regla lógica no la bloquea.

    Una lectura ausente, antigua, no positiva, de unidad errónea o repetida
    genera ``SAFETY_BLOCKED`` y no invoca al controlador. Cualquier error al
    leer el sensor o al aplicar la regla (por ejemplo, un umbral todavía
    ``POR_MEDIR``) genera ``SAFETY_BLOCKED_ERROR``: un error nunca se trata como
    permiso. Esta barrera sigue siendo puramente lógica y no sustituye ninguna
    puerta ni parada física.
    """
    try:
        observation = reader.read("ultrasonic_front")
        obstacle_cm, obstacle_age_s = ultrasonic_inputs_from_observation(
            observation,
            now=now,
            max_age=max_observation_age,
            previous_sequence=previous_ultrasonic_sequence,
        )
        allowed = movement_allowed(
            emergency_stop=emergency_stop,
            network_connected=network_connected,
            obstacle_cm=obstacle_cm,
            obstacle_age_s=obstacle_age_s,
            minimum_obstacle_cm=minimum_obstacle_cm,
            max_obstacle_age_s=max_obstacle_age_s,
        )
    except Exception:  # Cualquier fallo de la cadena lógica bloquea la solicitud.
        return _blocked(request, now, "SAFETY_BLOCKED_ERROR")
    if not allowed:
        return _blocked(request, now, "SAFETY_BLOCKED")
    return controller.request_round(request)


def _blocked(request: RoundRequest, now: datetime, reason: str) -> CommandResult:
    return CommandResult(CommandOperation.REQUEST_ROUND, request.request_id, False, reason, now)
