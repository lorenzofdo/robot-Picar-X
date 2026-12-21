"""Trazabilidad de la misión: datos del modelo local y muestra de línea para telemetría e informe.

Solo construye diccionarios simples a partir de lo ya medido; nunca toca motores ni sensores.
"""

from __future__ import annotations

from math import isfinite
from typing import Any


def _number_or_none(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(float(value)):
        return None
    return float(value)


def line_sample(gray: object, command: Any) -> dict[str, Any]:
    """Última muestra del modo línea: grises leídos (3, ``None`` si no válidos), estado y motivo del mando."""
    values = list(gray) if isinstance(gray, (tuple, list)) and len(gray) == 3 else [None, None, None]
    state = getattr(getattr(command, "state", None), "value", None)
    reason = getattr(command, "reason", None)
    return {"gray": [_number_or_none(v) for v in values],
            "state": str(state) if state is not None else None,
            "reason": str(reason) if reason is not None else None}


def line_snapshot_fields(sample: dict[str, Any] | None) -> dict[str, Any]:
    """Campos del snapshot: ``linea`` y ``gray`` (el formato que lee ``tools/analizar_linea.py``)."""
    if sample is None:
        return {}
    return {"linea": dict(sample), "gray": list(sample["gray"])}


def model_fields(sha256: object, version: object, threshold: object) -> dict[str, Any]:
    """SHA-256 del modelo local, versión y umbral de confianza con que se decidió."""
    return {"model_sha256": sha256 if isinstance(sha256, str) and sha256 else None,
            "model_version": str(version)[:64] if version else None,
            "min_confidence": _number_or_none(threshold)}
