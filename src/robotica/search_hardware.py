"""Cableado del hardware REAL para el modo búsqueda (se importa solo en el robot, nunca en el simulador).

Reutiliza los adaptadores ya verificados: ultrasonido de solo lectura, motores de la Robot HAT V4
(``drive_forward``, ``drive_backward`` y ``stop``), servo de dirección, cámara persistente, servos de
cámara con la verificación en banco, grises + ``CliffDetector`` y el latido del supervisor. Todo el
``robot_hat`` se carga de forma perezosa. Los servos de la cámara se mueven en un hilo propio porque su
rampa duerme entre pasos y bloquearía el bucle de control.
"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from robotica.teleop_safety import HardwareBusy, HardwareGate


class GatedDrive:
    """Motores tras el cerrojo de E/S de la HAT (``HardwareGate`` de la teleoperación). Siempre urgente: un
    movimiento o una parada no se abandonan por una HAT ocupada, solo esperan el tiempo del cerrojo."""

    def __init__(self, drive: Any, gate: HardwareGate) -> None:
        self._drive, self._gate = drive, gate

    def drive_forward(self, speed: float) -> Any:
        return self._gate.call(lambda: self._drive.drive_forward(speed), urgent=True)

    def drive_backward(self, speed: float) -> Any:
        return self._gate.call(lambda: self._drive.drive_backward(speed), urgent=True)

    def stop(self) -> Any:
        return self._gate.call(self._drive.stop, urgent=True)


class GatedSteering:
    def __init__(self, steering: Any, gate: HardwareGate) -> None:
        self._steering, self._gate = steering, gate

    def set_steering(self, angle: float) -> Any:
        return self._gate.call(lambda: self._steering.set_steering(angle), urgent=True)

    def center(self) -> Any:
        return self._gate.call(self._steering.center, urgent=True)


class GatedServo:
    """Servos de la cámara: no urgentes (si la HAT está ocupada, ``HardwareBusy`` y se reintenta luego)."""

    def __init__(self, servo: Any, gate: HardwareGate) -> None:
        self._servo, self._gate = servo, gate

    def set_pan(self, deg: float) -> Any:
        return self._gate.call(lambda: self._servo.set_pan(deg))

    def set_tilt(self, deg: float) -> Any:
        return self._gate.call(lambda: self._servo.set_tilt(deg))

    def park(self) -> Any:
        return self._gate.call(self._servo.park, urgent=True)


def gated_reader(read: Callable[[], Any], gate: HardwareGate) -> Callable[[], Any]:
    """Lectura (ultrasonido, ADC de grises) tras el cerrojo; ocupada = excepción que el runner ya tolera."""
    return lambda: gate.call(read)


class CameraAimer:
    """Apunta la cámara en segundo plano con el último objetivo pedido; si el servo falla, se desactiva."""

    def __init__(self, servo: Any, log: Callable[[str], None]) -> None:
        self._servo, self._log = servo, log
        self._target: tuple[float, float] | None = None
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="busqueda-camara", daemon=True)
        self._thread.start()

    def aim(self, pan: float, tilt: float) -> None:
        with self._lock:
            self._target = (pan, tilt)
        self._wake.set()

    def _run(self) -> None:
        while not self._stop.is_set():
            self._wake.wait(0.5)
            self._wake.clear()
            with self._lock:
                target, self._target = self._target, None
            if target is None or self._stop.is_set():
                continue
            try:
                self._servo.set_pan(target[0])
                self._servo.set_tilt(target[1])
            except HardwareBusy:  # la HAT estaba ocupada: se reintenta con el último objetivo pedido
                with self._lock:
                    self._target = self._target or target
                self._wake.set()
                self._stop.wait(0.05)
            except Exception as error:  # noqa: BLE001 - sin servo, la búsqueda sigue con la cámara fija
                self._log(f"AVISO: el servo de la cámara falla ({type(error).__name__}); se queda fija")
                return

    def close(self) -> None:
        self._stop.set()
        self._wake.set()
        self._thread.join(2.0)
        try:
            self._servo.park()
        except Exception as error:  # noqa: BLE001
            self._log(f"aviso: no se pudo aparcar la cámara ({type(error).__name__})")


def distance_cm_reader(args: Any) -> Callable[[], float | None]:
    """Lector del ultrasonido que devuelve cm o None (lectura inválida); no lanza por un eco malo."""
    from robotica import mission_cli
    from robotica.contracts import ObservationQuality

    read = mission_cli._distance_reader(args)  # noqa: SLF001 - mismo lector verificado de la misión

    def reader() -> float | None:
        observation = read()
        valid = observation.quality is ObservationQuality.VALID and observation.value is not None
        return float(observation.value) if valid and observation.value > 0 else None
    return reader


def build_cliff(args: Any, log: Callable[[str], None]) -> tuple[Any, Callable[[], Any] | None]:
    """(detector, lector de grises) con --calibracion-grises; sin ella solo con autorización con nombre."""
    if args.calibracion_grises is None:
        who = (args.sin_precipicio_autorizado_por or "").strip()
        log(f"AVISO: sin protección de precipicio (autorizado por {who or 'NADIE'}): solo ultrasonido y cámara")
        return None, None
    from robotica import mission_cli
    from robotica.grayscale_calibration import load_calibration
    from robotica.mission_floor import make_cliff_detector

    detector, message = make_cliff_detector(load_calibration(args.calibracion_grises))
    if detector is None:
        raise ValueError(f"CLIFF_UNAVAILABLE: {message[:120]}")
    log(message)
    return detector, mission_cli._gray_reader(args)  # noqa: SLF001


def build_camera(args: Any, log: Callable[[str], None], gate: HardwareGate | None = None) -> dict[str, Any]:
    """Cámara persistente, clasificador de fotogramas, guardado de fotos y servos (si se indicaron)."""
    from robotica.camera_grabber import PersistentCamera
    from robotica.floor_classifier import encode_jpeg, frame_classifier
    from robotica.local_inference import classify_photo

    camera = PersistentCamera()
    parts: dict[str, Any] = {
        "grab": camera.grab, "close": [camera.close], "save_photo": encode_jpeg,
        "classify_frame": frame_classifier(args.modelo_dir),
        "classify_photo": lambda photo: classify_photo(args.modelo_dir, photo, min_confidence=args.confianza_minima,
                                                      dark_threshold=args.umbral_oscuridad),
        "aim": None}
    if args.pan_pin and args.tilt_pin:
        try:
            aimer = CameraAimer(GatedServo(_servo(args, log), gate or HardwareGate()), log)
        except Exception:
            camera.close()  # el montaje falló: no dejar la cámara abierta
            raise
        parts["aim"] = aimer.aim
        parts["close"].append(aimer.close)
    return parts


def _servo(args: Any, log: Callable[[str], None]) -> Any:
    from robotica.camera_servo import RobotHatCameraServo
    from robotica.camera_verification import load_camera_verification

    measured = load_camera_verification(args.verificacion_camara, args.pan_pin, args.tilt_pin)
    log(f"cámara: límites medidos pan {measured.pan.limits} tilt {measured.tilt.limits} (según {args.verificacion_camara})")
    return RobotHatCameraServo(
        args.pan_pin, args.tilt_pin, steering_channel=args.servo_direccion, invert_pan=measured.pan.invert,
        invert_tilt=measured.tilt.invert, pan_limits=measured.pan.limits, tilt_limits=measured.tilt.limits)


def build_supervisor(args: Any, log: Callable[[str], None]) -> dict[str, Any]:
    """Latido de control, armado y comprobación del supervisor externo (igual que la misión)."""
    from robotica.heartbeat import HeartbeatWriter, default_run_dir
    from robotica.supervisor_link import check_supervisor

    run_dir = Path(args.run_dir) if args.run_dir else default_run_dir()
    control = HeartbeatWriter("control", run_dir=run_dir, mode="busqueda")
    unsupervised = args.sin_supervisor_autorizado_por is not None
    if unsupervised:
        from robotica.mission_cli import is_valid_authorizer_name

        if not is_valid_authorizer_name(args.sin_supervisor_autorizado_por):
            raise ValueError("INVALID_AUTHORIZER_NAME")  # nunca se desactiva el supervisor con un nombre vacío
        log(f"AVISO: sin supervisor externo (autorizado por {args.sin_supervisor_autorizado_por.strip()}): "
            "la parada depende solo de este proceso y del interruptor de la HAT")

    def ready() -> tuple[bool, str]:
        if unsupervised:
            return True, "sin supervisor autorizado"
        state = check_supervisor(run_dir)
        return state.ready, state.reason

    def set_armed(armed: bool) -> None:
        if (control.arm if armed else control.disarm)():
            return
        if armed and not unsupervised:
            raise RuntimeError("ARM_FAILED")  # sin «armed» el supervisor no vigila la marcha: no se arranca
        log(f"aviso: no se pudo {'armar' if armed else 'desarmar'} (directorio de latidos)")
    return {"supervisor_ready": ready, "beat_control": control.beat, "set_armed": set_armed}


# --- Batería -------------------------------------------------------------------------------------
BATTERY_MIN_INTERVAL_S = 2.0  # el ADC de la HAT no se lee en cada ciclo de control
SIM_BATTERY_START_V = 8.2
SIM_BATTERY_DRAIN_V_PER_MIN = 0.05


def battery_voltage_reader(gate: HardwareGate | None = None) -> Callable[[], float | None]:
    """Voltaje del pack por ``robot_hat.get_battery_voltage``; cualquier fallo (o HAT ocupada) = None."""
    from robotica.battery_watch import _robot_hat_reader  # noqa: SLF001 - el lector perezoso documentado

    read = _robot_hat_reader()
    if gate is None:
        return read

    def gated() -> float | None:
        try:
            return gate.call(read)
        except Exception:  # noqa: BLE001 - HardwareBusy u otro: sin dato, no excepción
            return None
    return gated


class SimulatedBattery:
    """Lector falso que descarga linealmente con el tiempo (acelerable con la simulación)."""

    def __init__(self, *, start_v: float = SIM_BATTERY_START_V, drain_v_per_min: float = SIM_BATTERY_DRAIN_V_PER_MIN,
                 accelerate: float = 1.0, clock: Callable[[], float] | None = None) -> None:
        import time

        self._clock = clock or time.monotonic
        self._start_v, self._drain_per_s = start_v, drain_v_per_min * accelerate / 60.0
        self._t0 = self._clock()

    def __call__(self) -> float:
        return self._start_v - self._drain_per_s * (self._clock() - self._t0)


def battery_state_provider(read_voltage: Callable[[], float | None], *, watch: Any = None,
                           clock: Callable[[], float] | None = None,
                           min_interval_s: float = BATTERY_MIN_INTERVAL_S) -> Callable[[], Any]:
    """Fábrica de ``battery_state()`` -> ``BatteryState`` (media móvil) o None si el lector lanza.

    Limita las lecturas a una cada ``min_interval_s``; entre lecturas devuelve el último estado."""
    import time

    from robotica.battery_watch import BatteryWatch

    watch = watch or BatteryWatch()
    now = clock or time.monotonic
    cache: dict[str, Any] = {"at": None, "state": None}

    def battery_state() -> Any:
        moment = now()
        if cache["at"] is not None and moment - cache["at"] < min_interval_s:
            return cache["state"]
        cache["at"] = moment
        try:
            cache["state"] = watch.update(read_voltage())
        except Exception:  # noqa: BLE001 - sin lectura no hay estado; el runner decide qué hacer con None
            cache["state"] = None
        return cache["state"]
    return battery_state


CAMERA_WARMUP_S = 1.5  # la cámara recién abierta tarda en entregar el primer fotograma
CAMERA_RETRY_S = 0.1


# --- Lecturas para el preflight ---------------------------------------------------------------------
def preflight_readers(args: Any, *, grab: Callable[[], Any], read_distance: Callable[[], float | None],
                      read_gray: Callable[[], Any] | None, read_battery: Callable[[], float | None],
                      api_configured: bool, sleep: Callable[[float], None] = time.sleep,
                      monotonic: Callable[[], float] = time.monotonic) -> Any:
    """``PreflightReaders`` con las lecturas reales del kit (solo lectura; nada se mueve)."""
    from robotica import preflight_autonomia as pf

    def camera() -> tuple[bytes, int, int] | None:
        deadline = monotonic() + CAMERA_WARMUP_S
        while True:
            frame = grab()
            if frame is not None:
                return frame.rgb, frame.width, frame.height
            if monotonic() >= deadline:
                return None
            sleep(CAMERA_RETRY_S)

    def grayscale() -> tuple | None:
        values = read_gray() if read_gray is not None else None
        return tuple(values) if values is not None and all(v is not None for v in values) else None

    return pf.PreflightReaders(
        camera=camera, ultrasonic=read_distance, grayscale=grayscale,
        calibration=lambda: args.calibracion_grises is not None, battery=read_battery,
        disk_free=pf._disk_free, temperature=pf._temperature,  # noqa: SLF001
        api_configured=lambda: api_configured, app_alive=pf._app_alive)  # noqa: SLF001
