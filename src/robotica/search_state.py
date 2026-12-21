"""Estado publicado del modo búsqueda: pose en convención de MAPA y ``robot_estado.json``.

Convención del mapa (la de la app de incidencias, que dibuja en SVG con y hacia abajo):
x hacia delante al arrancar, y POSITIVA A LA DERECHA del robot al arrancar y rumbo en
grados que crece en sentido HORARIO (0 = +x). La odometría (``OdometryTracker``) usa la
convención matemática (y a la izquierda, theta antihorario), así que se convierte aquí
y solo aquí: ``y_map = -y_odo`` y ``rumbo = -theta``.
"""

from __future__ import annotations

import json
import logging
import math
import os
import tempfile
import time
from collections.abc import Callable
from datetime import datetime, timezone
from pathlib import Path

from robotica.incident_app import MAX_STATE_BYTES

LOGGER = logging.getLogger(__name__)
STATE_FILE_NAME = "robot_estado.json"
PUBLISH_INTERVAL_S = 1.0
STATE_FILE_MODE = 0o644
MAP_FILE_NAME = "robot_mapa.json"  # el mapa va aparte: robot_estado.json está limitado a MAX_STATE_BYTES (4 KiB) por la app
MAP_MAX_BYTES = 65536


def _finite_payload(payload: dict) -> bool:
    return all(math.isfinite(v) for v in payload.values() if isinstance(v, float))


def normalize_deg(angle: float) -> float:
    """Ángulo en (-180, 180]."""
    wrapped = (angle + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


def map_pose(x_odo: float, y_odo: float, theta_deg: float) -> tuple[float, float, float]:
    """(x, y, rumbo) de la odometría (matemática) a la convención del mapa de la app."""
    return round(x_odo, 1) + 0.0, round(-y_odo, 1) + 0.0, round(normalize_deg(-theta_deg), 1) + 0.0


class RobotStateWriter:
    """Publica ``robot_estado.json`` con escritura atómica, como mucho cada ``interval_s``."""

    def __init__(self, path: Path, *, interval_s: float = PUBLISH_INTERVAL_S,
                 monotonic: Callable[[], float] = time.monotonic,
                 wall_clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc)) -> None:
        self._path = Path(path)
        self._interval = interval_s
        self._monotonic = monotonic
        self._wall = wall_clock
        self._last: float | None = None
        self._failed = False

    @property
    def path(self) -> Path:
        return self._path

    def publish(self, pose: tuple[float, float, float], state: str, pending: str | None,
                *, force: bool = False, extra: dict | None = None) -> bool:
        now = self._monotonic()
        if not force and self._last is not None and now - self._last < self._interval:
            return False
        if not all(math.isfinite(v) for v in pose):
            return False
        self._last = now
        payload = {"x_cm": pose[0], "y_cm": pose[1], "rumbo_deg": pose[2], "estado": str(state)[:40],
                   "hora": self._wall().isoformat(), "incidencia_pendiente": pending}
        if extra and _finite_payload(extra):  # telemetría de navegación; nunca pisa los campos base
            payload = {**{key: value for key, value in extra.items() if key not in payload}, **payload}
        return self._write(json.dumps(payload, ensure_ascii=False))

    def publish_map(self, grid: dict, *, max_bytes: int = MAP_MAX_BYTES) -> bool:
        """Escribe el mapa (``SearchMap.to_json``) junto al estado; falla en silencio si no cabe o no es serializable."""
        try:
            text = json.dumps(grid, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        except (TypeError, ValueError):
            return False
        return self._write(text, self._path.with_name(MAP_FILE_NAME), max_bytes=max_bytes)

    def _write(self, text: str, path: Path | None = None, *, max_bytes: int = MAX_STATE_BYTES) -> bool:
        path = self._path if path is None else path
        if len(text.encode("utf-8")) > max_bytes:
            return False
        tmp_name = None
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            fd, tmp_name = tempfile.mkstemp(prefix=".robot_estado-", suffix=".tmp", dir=path.parent)
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(text)
                handle.flush()
                os.fsync(handle.fileno())
            os.chmod(tmp_name, STATE_FILE_MODE)  # mkstemp crea 0600: la app (otro usuario) debe poder leerlo
            os.replace(tmp_name, path)
            return True
        except OSError as error:
            if not self._failed:
                self._failed = True
                LOGGER.warning("no se pudo publicar %s: %s", path.name, type(error).__name__)
            if tmp_name is not None:
                Path(tmp_name).unlink(missing_ok=True)
            return False
