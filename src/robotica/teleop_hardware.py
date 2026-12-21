"""Fábricas del controlador MANDO: simulado (sin SDK) y real (Robot HAT V4).

La real cablea lo mismo que la misión real (``mission_cli``): ultrasonido frontal,
dirección, servos de cámara, precipicio por grises opcional, latido y armado del
supervisor, y exige supervisor salvo autorización nominal. Los imports del SDK y
de los backends son perezosos: nada se mueve ni se carga al construir.
"""

from __future__ import annotations

from collections.abc import Callable
from datetime import datetime, timezone
import logging
from pathlib import Path
import threading
import time
from typing import Any

from robotica.stop_arbiter import StopArbiter
from robotica.teleop import TeleopController, TeleopLimits

LOGGER = logging.getLogger(__name__)
SIM_WALL_CM = 250.0
SIM_CM_PER_S = 50.0  # velocidad simulada a fracción 1.0
SIM_MIN_DISTANCE_CM = 3.0
SIM_MAX_DISTANCE_CM = 395.0  # alcance del ultrasonido
DEFAULT_CALIBRATION = Path("calibracion_grises.json")
DEFAULT_GRAY_CHANNELS = ("A0", "A1", "A2")


class SimulatedMandoWorld:
    """Pared al frente: la distancia baja al avanzar y sube al retroceder (integración perezosa)."""

    def __init__(self, *, wall_cm: float = SIM_WALL_CM, cm_per_s: float = SIM_CM_PER_S,
                 monotonic: Callable[[], float] = time.monotonic) -> None:
        self._wall_cm, self._cm_per_s, self._monotonic = wall_cm, cm_per_s, monotonic
        self._lock = threading.Lock()
        self._travelled = 0.0
        self._velocity = 0.0  # fracción con signo
        self._last = monotonic()
        self.steering_deg = 0.0

    def drive_forward(self, speed_fraction: float) -> None:
        self._set_velocity(abs(speed_fraction))

    def drive_backward(self, speed_fraction: float) -> None:
        self._set_velocity(-abs(speed_fraction))

    def stop(self) -> None:
        self._set_velocity(0.0)

    def set_steering(self, angle_deg: float) -> None:
        self.steering_deg = float(angle_deg)

    def center(self) -> None:
        self.steering_deg = 0.0

    def read_distance(self) -> float:
        with self._lock:
            self._integrate()
            return self._wall_cm - self._travelled

    def _set_velocity(self, fraction: float) -> None:
        with self._lock:
            self._integrate()
            self._velocity = fraction

    def _integrate(self) -> None:
        now = self._monotonic()
        moved = self._velocity * self._cm_per_s * max(now - self._last, 0.0)
        self._last = now
        low, high = self._wall_cm - SIM_MAX_DISTANCE_CM, self._wall_cm - SIM_MIN_DISTANCE_CM
        self._travelled = max(low, min(high, self._travelled + moved))


class NullServo:
    """Cámara simulada: acepta todo y no mueve nada."""

    def set_pan(self, deg: float) -> None:
        pass

    def set_tilt(self, deg: float) -> None:
        pass

    def park(self) -> None:
        pass


def build_simulated_controller(*, limits: TeleopLimits = TeleopLimits(),
                               monotonic: Callable[[], float] = time.monotonic) -> TeleopController:
    """Controlador sobre un mundo simulado (sin SDK, supervisor ni latidos)."""
    world = SimulatedMandoWorld(monotonic=monotonic)
    return TeleopController(
        motion=world, steering=world, camera_servo=NullServo(), arbiter=StopArbiter(monotonic=monotonic),
        read_distance=world.read_distance, limits=limits, monotonic=monotonic)


def build_hardware_controller(*, ultrasonido: tuple[str, str], servo_direccion: str, offset_direccion: float,
                              pan_channel: str | None, tilt_channel: str | None, run_dir: Path,
                              sin_supervisor_autorizado_por: str | None, limits: TeleopLimits,
                              cliff: bool, calibracion_grises: Path = DEFAULT_CALIBRATION,
                              grises: tuple[str, str, str] = DEFAULT_GRAY_CHANNELS,
                              invertir_direccion: bool = False, invertir_pan: bool = False,
                              invertir_tilt: bool = False,
                              musica: str | None = None) -> tuple[TeleopController, Callable[[], None]]:
    """Controlador real y función ``cerrar``. Lanza RuntimeError si no puede armar o calibrar."""
    from robotica.heartbeat import HeartbeatWriter
    from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend
    from robotica.steering_backend import RobotHatV4SteeringBackend

    authorized = sin_supervisor_autorizado_por is not None
    cliff_check = _cliff_checker(calibracion_grises, grises) if cliff else None
    control = HeartbeatWriter("control", run_dir=run_dir, mode="mando")
    steering = RobotHatV4SteeringBackend(channel=servo_direccion, offset_deg=offset_direccion,
                                         invert=invertir_direccion)
    controller = TeleopController(
        motion=RobotHatV4MotionBackend(on_motion=_music_hook(musica)), steering=steering,
        camera_servo=_camera_servo(pan_channel, tilt_channel, servo_direccion, limits,
                                   invert_pan=invertir_pan, invert_tilt=invertir_tilt),
        arbiter=StopArbiter(), read_distance=_distance_reader(ultrasonido), cliff_check=cliff_check,
        supervisor_ready=None if authorized else _supervisor_check(run_dir), beat=control.beat, limits=limits)
    if not control.arm():
        if not authorized:
            controller.close()
            raise RuntimeError("ARM_FAILED")  # sin 'armed' el supervisor no vigilaría la marcha
        LOGGER.warning("no se pudo armar (directorio de latidos)")
    return controller, _closer(controller, control)


def _music_hook(path: str | None) -> Callable[[bool], None] | None:
    from robotica.motion_music import build_motion_music

    music = build_motion_music(path)
    return music.set_moving if music else None


def _closer(controller: TeleopController, control: Any) -> Callable[[], None]:
    def close() -> None:
        controller.close()  # idempotente: para motores, centra y aparca
        if not control.disarm():
            LOGGER.warning("no se pudo desarmar (directorio de latidos)")
    return close


def _supervisor_check(run_dir: Path) -> Callable[[], tuple[bool, str]]:
    from robotica.supervisor_link import check_supervisor

    def ready() -> tuple[bool, str]:
        state = check_supervisor(run_dir)
        return state.ready, state.reason
    return ready


def _camera_servo(pan: str | None, tilt: str | None, steering_channel: str, limits: TeleopLimits,
                  *, invert_pan: bool = False, invert_tilt: bool = False) -> Any:
    from robotica.camera_servo import NullCameraServo, RobotHatCameraServo

    if pan is None or tilt is None:
        return NullCameraServo()
    return RobotHatCameraServo(pan, tilt, steering_channel=steering_channel,
                               pan_limits=limits.pan_limits_deg, tilt_limits=limits.tilt_limits_deg,
                               invert_pan=invert_pan, invert_tilt=invert_tilt)


def _distance_reader(pins: tuple[str, str]) -> Callable[[], float | None]:
    from robotica.contracts import ObservationQuality
    from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
    from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, ultrasonic_key
    from robotica.sensor_ids import ULTRASONIC_FRONT

    reader = ReadOnlyHardwareSensorReader(
        RobotHatV4ReadOnlyBackend(), [SensorBinding(ULTRASONIC_FRONT, ultrasonic_key(*pins), "cm", True)],
        clock=lambda: datetime.now(timezone.utc))

    def read() -> float | None:
        observation = reader.read(ULTRASONIC_FRONT)
        valid = observation.quality is ObservationQuality.VALID and observation.value is not None
        return float(observation.value) if valid else None
    return read


def _cliff_checker(calibration_path: Path, channels: tuple[str, str, str]) -> Callable[[], str | None]:
    """Devuelve el motivo si los tres grises dicen que no hay suelo; falla fuerte si no hay calibración."""
    from robotica.floor_hazard import HazardLevel
    from robotica.grayscale_calibration import load_calibration
    from robotica.mission_floor import make_cliff_detector

    try:
        calibration = load_calibration(calibration_path)
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError(f"CLIFF_CALIBRATION_INVALID:{type(exc).__name__}") from exc
    detector, message = make_cliff_detector(calibration)
    if detector is None:
        raise RuntimeError(f"CLIFF_CALIBRATION_INVALID:{message}")
    LOGGER.info(message)
    read_grays = _gray_reader(channels)
    state = {"detector": detector}

    def check() -> str | None:
        state["detector"], verdict = state["detector"].update(read_grays())
        return verdict.reason if verdict.level is HazardLevel.STOP else None
    return check


def _gray_reader(channels: tuple[str, str, str]) -> Callable[[], tuple[float | None, ...]]:
    from robotica.contracts import ObservationQuality
    from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
    from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, adc_key
    from robotica.sensor_ids import GRAYSCALE_CENTER, GRAYSCALE_LEFT, GRAYSCALE_RIGHT

    ids = (GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT)
    reader = ReadOnlyHardwareSensorReader(
        RobotHatV4ReadOnlyBackend(),
        [SensorBinding(sid, adc_key(channel), "adc_raw", True) for sid, channel in zip(ids, channels)],
        clock=lambda: datetime.now(timezone.utc))

    def read() -> tuple[float | None, ...]:
        values: list[float | None] = []
        for sensor_id in ids:
            observation = reader.read(sensor_id)
            ok = observation.quality is ObservationQuality.VALID and observation.value is not None
            values.append(float(observation.value) if ok else None)
        return tuple(values)
    return read
