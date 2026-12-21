"""Posición ESTIMADA del robot durante la misión (odometría sin encoders).

Envuelve ``odometry.Odometry`` (sin cambiar su API) con un modelo de bicicleta:
en cada ciclo de conducción recibe la velocidad y el ángulo de dirección MANDADOS
y si los motores están armados. La velocidad real no se mide: se obtiene de una
calibración (cm/s a una velocidad de referencia, con escalado lineal) y por eso
todo lo que sale de aquí es una ESTIMACIÓN cuya deriva crece con el recorrido.
No hay correcciones en bahía (no se conocen sus posiciones): ``correct_at_station``
no se usa.

Convenciones: ``speed`` es la fracción de velocidad (0..1) del ``DriveCommand``;
dirección positiva = derecha (como ``autonomy``/``steering_backend``); el rumbo
``theta`` de ``Odometry`` crece en sentido antihorario, así que girar a la derecha
lo reduce: ``w = -v * tan(steer) / distancia_entre_ejes``.
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from robotica.odometry import Odometry

WHEELBASE_CM = 9.5  # PiCar-X: distancia entre ejes (la misma que usa simulation.py)
# ESTIMACIÓN conservadora sin medir: 6 cm/s al 30 % (el simulador usa 7,5). Medir con
# scripts/calibrar_velocidad.sh (escribe velocidad_robot.txt, cm/s al 30 %).
DEFAULT_REFERENCE_CM_S = 6.0
DEFAULT_REFERENCE_SPEED = 0.3
MAX_STEER_DEG = 45.0  # la tangente se dispara cerca de 90 grados; el servo real no llega
MAX_DT_S = 1.0  # un ciclo más largo (pausa, fallo) no se integra de golpe
MIN_CALIBRATION_CM_S = 0.5
MAX_CALIBRATION_CM_S = 100.0
SOURCE_ESTIMATED = "estimada"

SpeedModel = Callable[[float], float]


@dataclass(frozen=True)
class LinearCalibration:
    """cm/s proporcional a la velocidad mandada: ``reference_cm_s`` a ``at_speed``."""

    reference_cm_s: float = DEFAULT_REFERENCE_CM_S
    at_speed: float = DEFAULT_REFERENCE_SPEED

    def __post_init__(self) -> None:
        if not _finite(self.reference_cm_s) or not MIN_CALIBRATION_CM_S <= self.reference_cm_s <= MAX_CALIBRATION_CM_S:
            raise ValueError(f"reference_cm_s debe estar en [{MIN_CALIBRATION_CM_S}, {MAX_CALIBRATION_CM_S}]")
        if not _finite(self.at_speed) or not 0.0 < self.at_speed <= 1.0:
            raise ValueError("at_speed debe estar en (0, 1]")

    def __call__(self, speed: float) -> float:
        return self.reference_cm_s * max(0.0, speed) / self.at_speed


def read_calibration_file(path: Path) -> float:
    """cm/s medidos (primera línea de ``velocidad_robot.txt``); ValueError si no es válido."""
    try:
        text = Path(path).read_text(encoding="utf-8").strip().splitlines()[0]
        value = float(text.replace(",", "."))
    except (OSError, IndexError, ValueError) as error:
        raise ValueError(f"calibración ilegible en {path}") from error
    if not _finite(value) or not MIN_CALIBRATION_CM_S <= value <= MAX_CALIBRATION_CM_S:
        raise ValueError(f"velocidad fuera de rango en {path}: {value}")
    return value


@dataclass(frozen=True)
class OdometrySnapshot:
    """Estado estimado inmutable (cm, grados)."""

    x: float
    y: float
    theta_deg: float
    distancia_cm: float
    fuente: str = SOURCE_ESTIMATED

    @property
    def pos_cm(self) -> tuple[float, float]:
        return (round(self.x, 1), round(self.y, 1))

    def to_dict(self) -> dict[str, Any]:
        return {"x": round(self.x, 1), "y": round(self.y, 1), "theta_deg": round(self.theta_deg, 1),
                "distancia_cm": round(self.distancia_cm, 1), "fuente": self.fuente}


class OdometryTracker:
    """Integra (velocidad, dirección, armado) en una pose estimada; seguro entre hilos."""

    def __init__(self, *, cm_per_s_at_speed: SpeedModel | None = None, wheelbase_cm: float = WHEELBASE_CM,
                 monotonic: Callable[[], float] = time.monotonic) -> None:
        if not _finite(wheelbase_cm) or wheelbase_cm <= 0:
            raise ValueError("wheelbase_cm debe ser positivo")
        self._model: SpeedModel = cm_per_s_at_speed or LinearCalibration()
        self._wheelbase_cm = float(wheelbase_cm)
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._odometry = Odometry()
        self._distance_cm = 0.0
        self._last_at: float | None = None
        self._cm_s = 0.0  # velocidad lineal del ciclo anterior (la que se integra)
        self._steer_deg = 0.0

    def update(self, speed: float, steer_deg: float, armed: bool, *, reverse: bool = False) -> OdometrySnapshot:
        """Integra el ciclo ANTERIOR hasta ahora y memoriza el comando nuevo.

        ``speed`` sigue siendo una fracción >= 0; ``reverse=True`` indica marcha atrás (velocidad con signo
        negativo internamente: el avance y el giro se integran al revés). Por defecto, como siempre, solo adelante.
        """
        now = self._monotonic()
        with self._lock:
            self._integrate(now)
            cm_s = self._speed_cm_s(speed) if armed else 0.0
            self._cm_s = -cm_s if reverse else cm_s
            self._steer_deg = _clamp_steer(steer_deg)
            return self._snapshot_locked()

    def reset(self) -> None:
        with self._lock:
            self._odometry.reset()
            self._distance_cm = 0.0
            self._last_at, self._cm_s, self._steer_deg = None, 0.0, 0.0

    def snapshot(self) -> OdometrySnapshot:
        with self._lock:
            return self._snapshot_locked()

    def _speed_cm_s(self, speed: float) -> float:
        if not _finite(speed) or speed <= 0:
            return 0.0
        value = self._model(float(speed))
        return float(value) if _finite(value) and value > 0 else 0.0

    def _integrate(self, now: float) -> None:
        last, self._last_at = self._last_at, now
        if last is None or self._cm_s == 0.0:
            return
        dt = min(max(0.0, now - last), MAX_DT_S)
        if dt <= 0.0:
            return
        omega = -self._cm_s * math.tan(math.radians(self._steer_deg)) / self._wheelbase_cm
        self._odometry.update(self._cm_s, omega, dt)
        self._distance_cm += abs(self._cm_s) * dt

    def _snapshot_locked(self) -> OdometrySnapshot:
        pose = self._odometry.get_pose()
        return OdometrySnapshot(x=pose.x, y=pose.y, theta_deg=math.degrees(pose.theta),
                                distancia_cm=self._distance_cm)


def _clamp_steer(steer_deg: float) -> float:
    if not _finite(steer_deg):
        return 0.0
    return max(-MAX_STEER_DEG, min(MAX_STEER_DEG, float(steer_deg)))


def _finite(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
