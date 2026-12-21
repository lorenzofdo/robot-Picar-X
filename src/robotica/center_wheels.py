"""Centrar el servo de dirección a 0° lógico y dejar la tracción a 0.

Utilidad manual: no mueve la cámara, no usa odometría y no engancha la misión.
Toda orden pasa por los backends de tracción y dirección (y el ``StopArbiter``);
nunca se importa ``picarx`` ni se escribe al servo en crudo. El ``0°`` lógico
aplica el ``offset_deg`` (e inversión) del backend de dirección ya existente.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any

from robotica.stop_arbiter import StopArbiter, StopSource


@dataclass(frozen=True)
class CenterWheelsResult:
    outcome: str  # CENTERED | STOP_LATCHED | HARDWARE_ERROR
    reason: str | None
    channel: str | None
    offset_deg: float | None
    invert: bool | None
    logical_deg: float | None
    traction_stopped: bool
    simulated: bool

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def center_wheels(
    *,
    drive: Any,
    steering: Any,
    arbiter: StopArbiter,
    channel: str | None = None,
    offset_deg: float | None = None,
    invert: bool | None = None,
    simulated: bool = False,
) -> CenterWheelsResult:
    """Para motores y centra la dirección si no hay parada enclavada.

    Si ``arbiter`` ya está enclavado no se energiza el servo: solo se intenta
    ``drive.stop()``. En cualquier fallo de hardware se pide ``INTERNAL_ERROR``
    y se deja la tracción a 0 en el ``finally``.
    """
    outcome = "HARDWARE_ERROR"
    reason: str | None = "UNKNOWN"
    logical_deg: float | None = None
    try:
        if arbiter():
            latched = arbiter.latched
            outcome = "STOP_LATCHED"
            reason = (f"{latched.source.value}:{latched.reason}" if latched is not None
                      else "STOP_LATCHED")
        else:
            if not _safe_stop(drive):
                arbiter.request(StopSource.INTERNAL_ERROR, "STOP_FAILED")
                reason = "STOP_FAILED"
            else:
                steering.center()
                logical = getattr(steering, "last_angle_deg", 0.0)
                if isinstance(logical, bool) or not isinstance(logical, (int, float)):
                    logical = 0.0
                outcome = "CENTERED"
                reason = None
                logical_deg = float(logical)
    except Exception as error:  # noqa: BLE001 - SDK/HAT: informar y parar
        arbiter.request(StopSource.INTERNAL_ERROR, type(error).__name__)
        outcome = "HARDWARE_ERROR"
        reason = type(error).__name__
        logical_deg = None
    finally:
        traction_stopped = _safe_stop(drive)

    return CenterWheelsResult(
        outcome=outcome, reason=reason, channel=channel, offset_deg=offset_deg,
        invert=invert, logical_deg=logical_deg, traction_stopped=traction_stopped,
        simulated=simulated,
    )


def _safe_stop(drive: Any) -> bool:
    try:
        drive.stop()
        return True
    except Exception:  # noqa: BLE001
        return False
