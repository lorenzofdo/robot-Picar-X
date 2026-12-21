"""Puerta pura para preparar evidencia de una inspección lógicamente detenida.

No captura, no abre red y no confirma inmovilidad física. Solo evita que el
constructor de informe describa como detenido un estado lógico ACTIVE o IDLE.
"""

from __future__ import annotations

from datetime import datetime, timedelta
from os import PathLike

from robotica.contracts import SensorObservation
from robotica.external_report import RequestBuildResult, build_report_request
from robotica.mission_state import MissionPhase, MissionStatus


def prepare_stopped_inspection_report(
    image_path: str | PathLike[str],
    *,
    mission: MissionStatus,
    distance: SensorObservation,
    local_decision: str,
    local_confidence: float,
    station_id: str,
    now: datetime,
    max_distance_age: timedelta,
    local_category: str | None = None,
) -> RequestBuildResult:
    """Construye un informe solo si la misión está lógicamente detenida.

    El resultado conserva el contrato ``RequestBuildResult`` del constructor
    de informes. ``SAFE_STOPPED`` no prueba inmovilidad, corte físico ni que
    la foto se haya tomado sin riesgo; esas condiciones son externas.
    """
    if not isinstance(mission, MissionStatus):
        raise ValueError("mission debe ser MissionStatus")
    if mission.phase is not MissionPhase.SAFE_STOPPED:
        return RequestBuildResult(ok=False, reason="MISSION_NOT_LOGICALLY_STOPPED")
    return build_report_request(
        image_path,
        distance=distance,
        mission_state=mission.phase.value,
        local_decision=local_decision,
        local_confidence=local_confidence,
        station_id=station_id,
        now=now,
        max_distance_age=max_distance_age,
        local_category=local_category,
    )
