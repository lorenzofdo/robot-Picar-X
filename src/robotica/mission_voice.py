"""Voz de la misión de línea (H4): traduce los eventos de la misión a frases de `voice.PHRASES`.

`MissionVoice` se engancha en `MissionHooks.on_event`. Solo encola (Voice.say no bloquea) y
nunca lanza: la voz no puede parar ni retrasar el control.
"""

from __future__ import annotations

import logging
from typing import Any

logger = logging.getLogger(__name__)

# Coincidencia exacta del evento completo.
_EXACT: dict[str, str] = {
    "OBSTACLE_HOLD": "OBSTACULO_PARO",
    "RESUMED": "SIGO",
    "STATION_REACHED": "BAHIA",
    "STATION_BY_OBSTACLE": "BAHIA",
    "STALL_DETECTED": "ATASCADO_PARO",
    "LINK_LOST_PAUSED": "ENLACE_PAUSA",
    "LOCAL_DECISION:OK": "ZONA_LIMPIA",
    "LOCAL_DECISION:INCIDENCIA": "INCIDENCIA",
    "SAFE_STOPPED:MISSION_COMPLETE": "FIN_MISION",
    "STOPPED:MISSION_COMPLETE": "FIN_MISION",  # así lo guarda el historial (_record)
    "AWAITING_START": "ESPERANDO_INICIO",
    "INTERNET_LOST": "SIN_INTERNET",
    "INTERNET_RECOVERED": "INTERNET_VUELVE",
    "AVOID_DONE": "SORTEO_HECHO",
    "BLOCKED:AVOID_BLOCKED": "SORTEO_BLOQUEO",
    "BLOCKED:AVOID_LINE_NOT_FOUND": "SORTEO_FALLA",
}

# Motivo de rechazo del INICIO (START_REJECTED:<id>:<motivo>) por prefijo del motivo.
_REJECT: tuple[tuple[str, str], ...] = (
    ("SUPERVISOR_NOT_READY", "NO_ARRANCO_SUPERVISOR"),
    ("LINK_NOT_ALIVE", "NO_ARRANCO_ENLACE"),
    ("LINK_NOT_STABLE", "ENLACE_ESPERA"),
    ("BATTERY_LOW", "NO_ARRANCO_BATERIA"),
    ("INCIDENT_NOT_ACKNOWLEDGED", "NO_ARRANCO_INCIDENCIA"),
    ("NO_LINE_UNDER_ROBOT", "NO_ARRANCO_LINEA"),
)

# Por prefijo, en orden (el primero que coincide gana).
_PREFIX: tuple[tuple[str, str], ...] = (
    ("START_ACCEPTED:", "MISION_EN_MARCHA"),
    ("COMMAND_ACCEPTED:TERMINAR:", "MISION_TERMINADA"),
    ("LINK_RESUMED:", "ENLACE_REANUDA"),
    ("PAUSE_RESUMED:", "REANUDA"),
    ("PAUSED:", "PAUSA"),
    ("EXAM_STARTED:", "EXAMINO"),
    ("VIEWS_STARTED:", "VISTAS_INICIO"),
    ("VIEWS_FINISHED:", "VISTAS_FIN"),
    ("OBSTACLE_ASK:", "OBSTACULO_PREGUNTA"),
    ("AVOID_STARTED:", "SORTEO"),
    ("REARM_NEEDED", "REARMAR_PANEL"),
    ("HOLD:SENSOR_INVALID", "SENSOR_DISTANCIA"),
    ("BLOCKED:LINE_", "LINEA_PERDIDA"),  # LINE_NOT_SEEN_TIMEOUT, LINE_LOST_TIMEOUT, LINE_RECOVERY_...
    ("BLOCKED:ALL_LINE_TIMEOUT", "SIN_SUELO"),
    ("BLOCKED:STALL", "ATASCADO_PARO"),
    ("BLOCKED:EARLY_STATION_MARK", "MARCA_ANTICIPADA"),
    ("STOPPED:LINK_LOST", "PARADA_ENLACE"),
    ("SAFE_STOPPED:STOPPED:LINK_LOST", "PARADA_ENLACE"),
    ("SAFE_STOPPED:LINK_LOST", "PARADA_ENLACE"),
    ("BLOCKED:", "PARADA"),
    ("SAFE_STOPPED:", "PARADA"),
    ("STOPPED:", "PARADA"),
)


def voice_event_for(event: object) -> str | None:
    """Evento de voz para un evento de la misión, o None si no se dice nada."""
    if not isinstance(event, str) or not event:
        return None
    exact = _EXACT.get(event)
    if exact is not None:
        return exact
    if event.startswith("EXAM_RESULT:"):
        return "EXAMEN_LIMPIO" if event.endswith(":OK") else "EXAMEN_INCIDENCIA"
    if event.startswith("START_REJECTED:"):
        reason = event.split(":", 2)[2] if event.count(":") >= 2 else ""
        return next((v for r, v in _REJECT if reason.startswith(r)), "NO_ARRANCO")
    for prefix, voice_event in _PREFIX:
        if event.startswith(prefix):
            return voice_event
    return None


class MissionVoice:
    """Callable para `MissionHooks.on_event`: dice la frase del evento si la hay."""

    def __init__(self, voice: Any) -> None:
        self._voice = voice

    def __call__(self, event: str) -> None:
        voice_event = voice_event_for(event)
        if voice_event is None:
            return
        try:
            self._voice.say(voice_event)
        except Exception as error:  # noqa: BLE001 - la voz nunca para el control
            logger.warning("voz %s falló (%s)", voice_event, type(error).__name__)
