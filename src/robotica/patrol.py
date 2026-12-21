"""Patrulla de varias bahías: lógica pura de seguimiento y resumen (sin hardware).

``PatrolTracker`` acumula el resultado de cada bahía inspeccionada y produce un
``PatrolSummary`` (EN_CURSO / COMPLETA / INTERRUMPIDA) serializable a JSON y
legible en consola. El runner decide cuándo avanzar; aquí solo se registra.

La inspección se lee de forma tolerante con ``getattr``: sirve tanto el
``StationInspection`` (decision "OK"/"INCIDENCIA", ``photos`` tupla) como el
``_Inspection`` del runner (decision ``LocalDecision``, ``photos`` entero).
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from dataclasses import dataclass
from math import isfinite
from typing import Any

from robotica.waste_classes import CLEAN_CLASS

MAX_BAYS = 9
MIN_GAP_RANGE_S = (0.5, 30.0)
MAX_TOTAL_RANGE_S = (30.0, 1800.0)
MAX_PREFIX_LEN = 32
RESUME_DELAY_RANGE_S = (0.0, 30.0)

STATE_RUNNING = "EN_CURSO"
STATE_COMPLETE = "COMPLETA"
STATE_INTERRUPTED = "INTERRUMPIDA"

DECISION_OK = "OK"
DECISION_INCIDENT = "INCIDENCIA"
DECISION_UNKNOWN = "DESCONOCIDA"

_DECISION_LABEL = {DECISION_OK: "LIMPIA", DECISION_INCIDENT: "INCIDENCIA", DECISION_UNKNOWN: "DESCONOCIDA"}
_LABEL_WIDTH = 10


def _is_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(value)


def _in_range(value: object, bounds: tuple[float, float]) -> bool:
    return _is_number(value) and bounds[0] <= value <= bounds[1]  # type: ignore[operator]


@dataclass(frozen=True)
class PatrolConfig:
    """Parámetros de la patrulla (validados al crearla)."""

    bays: int
    return_to_exit: bool = False
    min_gap_s: float = 2.0
    max_total_s: float = 300.0
    wait_ack_on_incident: bool = False
    station_prefix: str = "BAHIA"
    # Pausa mínima, con el robot parado y cuenta atrás visible, antes de reanudar tras una bahía.
    resume_delay_s: float = 3.0

    def __post_init__(self) -> None:
        if isinstance(self.bays, bool) or not isinstance(self.bays, int) or not 1 <= self.bays <= MAX_BAYS:
            raise ValueError(f"bays debe ser un entero en [1, {MAX_BAYS}]")
        for name in ("return_to_exit", "wait_ack_on_incident"):
            if not isinstance(getattr(self, name), bool):
                raise ValueError(f"{name} debe ser bool")
        if not _in_range(self.min_gap_s, MIN_GAP_RANGE_S):
            raise ValueError("min_gap_s debe estar en [0.5, 30]")
        if not _in_range(self.max_total_s, MAX_TOTAL_RANGE_S):
            raise ValueError("max_total_s debe estar en [30, 1800]")
        if not _in_range(self.resume_delay_s, RESUME_DELAY_RANGE_S):
            raise ValueError("resume_delay_s debe estar en [0, 30]")
        prefix = self.station_prefix
        if not isinstance(prefix, str) or not prefix.strip() or len(prefix) > MAX_PREFIX_LEN:
            raise ValueError("station_prefix debe ser un texto no vacío")


@dataclass(frozen=True)
class BayResult:
    n: int
    station_id: str
    decision: str  # "OK" | "INCIDENCIA" | "DESCONOCIDA"
    category: str | None
    confidence: float | None
    photos: int
    incident_logged: bool | None
    reason: str | None
    leg_s: float
    inspect_s: float
    total_s: float
    # Odometría ESTIMADA al llegar a la bahía (None sin odometría); la deriva crece con el recorrido.
    distance_cm: float | None = None
    pos_cm: tuple[float, float] | None = None

    def to_dict(self) -> dict[str, Any]:
        data: dict[str, Any] = {
            "n": self.n, "id": self.station_id, "decision": self.decision, "categoria": self.category,
            "confianza": self.confidence, "fotos": self.photos,
            "incidencia_registrada": self.incident_logged, "trayecto_s": self.leg_s,
            "inspeccion_s": self.inspect_s, "total_s": self.total_s, "motivo": self.reason,
        }
        if self.distance_cm is not None:
            data["distancia_cm"] = self.distance_cm
            data["pos_cm"] = None if self.pos_cm is None else list(self.pos_cm)
        return data


@dataclass(frozen=True)
class PatrolSummary:
    estado: str = STATE_RUNNING
    motivo: str | None = None
    planned: int = 0
    bays: tuple[BayResult, ...] = ()
    return_to_exit: bool | None = None
    exit_reached: bool = False
    total_s: float = 0.0
    exit_leg_s: float | None = None  # trayecto de vuelta a la salida (None si no se hizo)

    @property
    def reviewed(self) -> int:
        return len(self.bays)

    @property
    def clean(self) -> int:
        return sum(1 for bay in self.bays if bay.decision == DECISION_OK)

    @property
    def incidents(self) -> int:
        return sum(1 for bay in self.bays if bay.decision == DECISION_INCIDENT)

    @property
    def wastes(self) -> tuple[str, ...]:
        return tuple(bay.category for bay in self.bays
                     if bay.decision == DECISION_INCIDENT and bay.category and bay.category != CLEAN_CLASS)

    def to_dict(self) -> dict[str, Any]:
        return {
            "estado": self.estado, "motivo": self.motivo, "bahias_previstas": self.planned,
            "bahias_revisadas": self.reviewed, "limpias": self.clean, "incidencias": self.incidents,
            "residuos": list(self.wastes), "volver_salida": self.return_to_exit,
            "salida_alcanzada": self.exit_reached, "salida_trayecto_s": self.exit_leg_s,
            "total_s": self.total_s,
            "bahias": [bay.to_dict() for bay in self.bays],
        }


def _decision_of(inspection: object) -> str:
    raw = getattr(inspection, "decision", None)
    text = str(getattr(raw, "value", raw)).strip().upper()
    if text == DECISION_OK:
        return DECISION_OK
    if text == DECISION_INCIDENT:
        return DECISION_INCIDENT
    return DECISION_UNKNOWN


def _photos_of(inspection: object) -> int:
    photos = getattr(inspection, "photos", 0)
    if isinstance(photos, (tuple, list)):
        return len(photos)
    return photos if isinstance(photos, int) and not isinstance(photos, bool) and photos >= 0 else 0


def _text_or_none(value: object) -> str | None:
    return value if isinstance(value, str) and value else None


def _bool_or_none(value: object) -> bool | None:
    return value if isinstance(value, bool) else None


def _check_seconds(name: str, value: object) -> float:
    if not _is_number(value) or value < 0:  # type: ignore[operator]
        raise ValueError(f"{name} debe ser un número >= 0")
    return float(value)  # type: ignore[arg-type]


class PatrolTracker:
    """Acumula resultados por bahía. Seguro entre hilos (el panel lee ``summary()``)."""

    def __init__(self, config: PatrolConfig, monotonic: Callable[[], float]) -> None:
        if not isinstance(config, PatrolConfig):
            raise ValueError("config debe ser PatrolConfig")
        self._config = config
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._reset_state()

    def _reset_state(self) -> None:
        self._started_s: float | None = None
        self._bays: tuple[BayResult, ...] = ()
        self._exit_reached = False
        self._exit_leg_s: float | None = None
        self._final: PatrolSummary | None = None

    def begin(self) -> None:
        with self._lock:
            self._reset_state()
            self._started_s = self._monotonic()

    def station_id(self, n: int) -> str:
        if isinstance(n, bool) or not isinstance(n, int) or not 1 <= n <= self._config.bays:
            raise ValueError(f"n debe ser un entero en [1, {self._config.bays}]")
        return f"{self._config.station_prefix}-{n}"

    def leg_started(self) -> float:
        """Instante monotónico de salida de un tramo (para medir su duración)."""
        return self._monotonic()

    def bay_done(self, n: int, inspection: object, leg_s: float, inspect_s: float, *,
                 distance_cm: float | None = None, pos_cm: tuple[float, float] | None = None) -> BayResult:
        station_id = self.station_id(n)
        leg, inspect = _check_seconds("leg_s", leg_s), _check_seconds("inspect_s", inspect_s)
        confidence = getattr(inspection, "confidence", None)
        result = BayResult(
            n=n, station_id=station_id, decision=_decision_of(inspection),
            category=_text_or_none(getattr(inspection, "category", None)),
            confidence=float(confidence) if _is_number(confidence) else None,
            photos=_photos_of(inspection),
            incident_logged=_bool_or_none(getattr(inspection, "incident_logged", None)),
            reason=_text_or_none(getattr(inspection, "reason", None)),
            leg_s=leg, inspect_s=inspect, total_s=leg + inspect,
            distance_cm=float(distance_cm) if _is_number(distance_cm) else None,
            pos_cm=pos_cm if distance_cm is not None else None,
        )
        with self._lock:
            if any(bay.n == n for bay in self._bays):
                raise ValueError(f"la bahía {n} ya está registrada")
            self._bays = self._bays + (result,)
        return result

    def exit_reached(self, leg_s: float) -> None:
        leg = _check_seconds("leg_s", leg_s)
        with self._lock:
            self._exit_reached = True
            self._exit_leg_s = leg

    def finish(self, outcome: object) -> PatrolSummary:
        """Cierra la patrulla. ``"COMPLETA"`` solo se acepta si se cumplió todo lo previsto."""
        text = str(getattr(outcome, "value", outcome) or "").strip()
        with self._lock:
            done = self._is_done_locked()
            if text == STATE_COMPLETE and done:
                estado, motivo = STATE_COMPLETE, None
            else:
                reason = "PATROL_INCOMPLETE" if text == STATE_COMPLETE else (text or "UNKNOWN")
                estado, motivo = STATE_INTERRUPTED, reason
            self._final = self._build_locked(estado, motivo)
            return self._final

    def summary(self) -> PatrolSummary:
        with self._lock:
            return self._final if self._final is not None else self._build_locked(STATE_RUNNING, None)

    def _is_done_locked(self) -> bool:
        return len(self._bays) == self._config.bays and (self._exit_reached or not self._config.return_to_exit)

    def _build_locked(self, estado: str, motivo: str | None) -> PatrolSummary:
        elapsed = 0.0 if self._started_s is None else max(0.0, self._monotonic() - self._started_s)
        return PatrolSummary(
            estado=estado, motivo=motivo, planned=self._config.bays, bays=self._bays,
            return_to_exit=self._config.return_to_exit, exit_reached=self._exit_reached,
            total_s=elapsed, exit_leg_s=self._exit_leg_s,
        )


def _secs(value: float) -> str:
    return f"{value:.1f}".replace(".", ",") + " s"


def _header(summary: PatrolSummary) -> str:
    title = f"PATRULLA {summary.estado}"
    if summary.estado == STATE_INTERRUPTED and summary.motivo:
        title += f" ({summary.motivo})"
    noun = "bahía" if summary.planned == 1 else "bahías"
    parts = [f"{summary.reviewed}/{summary.planned} {noun}", f"{summary.incidents} con residuos"]
    if summary.return_to_exit:
        parts.append("salida alcanzada" if summary.exit_reached else "salida no alcanzada")
    parts.append(_secs(summary.total_s))
    return f"{title}: " + " · ".join(parts)


def _bay_line(bay: BayResult, id_width: int) -> str:
    label = _DECISION_LABEL.get(bay.decision, bay.decision).ljust(_LABEL_WIDTH)
    detail = ""
    if bay.decision == DECISION_INCIDENT:
        detail = bay.category or "sin categoría"
        if bay.confidence is not None:
            detail += f" ({bay.confidence:.2f})".replace(".", ",")
        detail += "  "
    elif bay.decision == DECISION_UNKNOWN and bay.reason:
        detail = f"{bay.reason}  "
    distance = "" if bay.distance_cm is None else f"   ~{bay.distance_cm:.0f} cm (estimada)"
    return (f"  {bay.station_id.ljust(id_width)}{label}  {detail}"
            f"trayecto {_secs(bay.leg_s)}   inspección {_secs(bay.inspect_s)}{distance}")


def _exit_line(summary: PatrolSummary, id_width: int) -> str:
    head = f"  {'SALIDA'.ljust(id_width)}"
    if not summary.exit_reached:
        return f"{head}no alcanzada"
    leg = "" if summary.exit_leg_s is None else f"  trayecto {_secs(summary.exit_leg_s)}"
    return f"{head}{'alcanzada'.ljust(_LABEL_WIDTH)}{leg}"


def format_patrol_summary(summary: PatrolSummary) -> str:
    """Texto de consola en español (cabecera + una línea por bahía + salida)."""
    id_width = max([len("SALIDA")] + [len(bay.station_id) for bay in summary.bays]) + 2
    lines = [_header(summary)]
    lines.extend(_bay_line(bay, id_width) for bay in summary.bays)
    if summary.return_to_exit:
        lines.append(_exit_line(summary, id_width))
    return "\n".join(lines)
