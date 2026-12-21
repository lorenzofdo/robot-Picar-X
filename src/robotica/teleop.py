"""Controlador del modo MANDO: conducción remota con hombre muerto y límites de seguridad.

Un único bucle (``tick``) es quien toca motores y dirección. Las órdenes que llegan
(``submit_drive``) solo fijan una intención con marca de tiempo: si no se renueva en
``command_ttl_s`` los motores se paran. Además aplica, en este orden de prioridad:
parada enclavada (``StopArbiter``), supervisor externo, precipicio y ultrasonido
(solo hacia delante), tope de velocidad y rampa de aceleración (frenar es inmediato).
Un fallo de cualquier backend para todo y enclava la parada.

Robustez de la parada: ``_sent`` es None cuando no se sabe qué recibió el motor (p. ej. un
``stop()`` que falló); mientras sea None cada tick reenvía ``stop()``, y con velocidad objetivo 0
se reenvía además cada ``STOP_RESEND_S``. Un vigilante (``submit_drive``/``snapshot``) enclava la
parada si el hilo de control muere o deja de dar ticks. Toda la E/S de la HAT pasa por un único
``HardwareGate`` distinto del lock de estado: la parada nunca espera a la cámara ni a un tick.

Solo biblioteca estándar. Es seguro entre hilos: el servidor HTTP llama desde varios.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
import logging
from math import copysign
import threading
import time
from typing import Any

from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.teleop_safety import (DistanceTracker, HardwareBusy, HardwareGate, LatestReading, TeleopLimits,
                                    TeleopReply, clamp, guarded, in_range, is_number, read_cliff,
                                    read_distance_cm, read_supervisor)

LOGGER = logging.getLogger(__name__)
MIN_SPEED = 0.01  # por debajo se considera parado
LIFT_DEADZONE = 0.05  # empujes menores no activan la potencia mínima (cliente de la API o deslizador a 0)
MAX_TICK_DT_S = 1.0  # un tick retrasado no da un salto de rampa enorme
JOIN_TIMEOUT_S = 2.0
REASON_MAX_CHARS = 120
STOP_RESEND_S = 0.5  # con velocidad objetivo 0 se reenvía stop() cada tanto
STATE_LOCK_TIMEOUT_S = 0.5
CLOSE_LOCK_TIMEOUT_S = 0.2
CAMERA_GATE_TIMEOUT_S = 1.0
CLOSE_STOP_ATTEMPTS = 3
CLOSE_RETRY_PAUSE_S = 0.02
WATCHDOG_PERIODS = 3
WATCHDOG_MIN_S = 0.3  # suelo: un tick lento (sensores) no debe contar como hilo colgado
CLIFF_MAX_AGE_S = 0.5  # una lectura de grises más vieja no garantiza suelo: no se avanza
SENSOR_PERIOD_S = 0.05
MAX_TRACKED_CLIENTS = 16
MAX_SEQ = 2 ** 53
LOCAL_REARM_SOURCES = (StopSource.INTERNAL_ERROR, StopSource.SUPERVISOR)


@dataclass(frozen=True)
class _Order:
    throttle: float
    steering: float
    speed: float


@dataclass(frozen=True)
class _Sample:
    supervisor: tuple[bool, str]
    distance: float | None
    cliff: str | None
    distance_at: float | None = None  # hora de la lectura de distancia (None = la del tick)


def _drive_values_ok(throttle: object, steering: object, speed: object) -> bool:
    return in_range(throttle, -1, 1) and in_range(steering, -1, 1) and in_range(speed, 0, 1)


def _seq_ok(seq: object) -> bool:
    return seq is None or (isinstance(seq, int) and not isinstance(seq, bool) and 0 <= seq <= MAX_SEQ)


class TeleopController:
    def __init__(self, *, motion: Any, steering: Any, camera_servo: Any, arbiter: StopArbiter,
                 read_distance: Callable[[], float | None],
                 cliff_check: Callable[[], str | None] | None = None,
                 supervisor_ready: Callable[[], tuple[bool, str]] | None = None,
                 beat: Callable[[], None] | None = None,
                 limits: TeleopLimits = TeleopLimits(),
                 monotonic: Callable[[], float] = time.monotonic) -> None:
        self._motion, self._steering, self._camera = motion, steering, camera_servo
        self._arbiter, self._read_distance = arbiter, read_distance
        self._cliff_check, self._supervisor_ready, self._beat = cliff_check, supervisor_ready, beat
        self._limits, self._monotonic = limits, monotonic
        self._lock = threading.RLock()  # estado; la E/S de la HAT va por self._gate
        self._gate = HardwareGate()
        self._tracker = DistanceTracker(limits.distance_hold_s, limits.blind_limit_s)
        # Sensores lentos (ultrasonido sin eco: 0,2-0,7 s) en hilos propios, solo con el bucle en marcha;
        # sin ellos (tests, uso síncrono) el tick lee directamente.
        self._distance_reader = LatestReading(lambda: read_distance_cm(read_distance), period_s=SENSOR_PERIOD_S,
                                              name="teleop-distancia", monotonic=monotonic)
        self._cliff_reader = None if cliff_check is None else LatestReading(
            lambda: read_cliff(cliff_check), period_s=SENSOR_PERIOD_S, name="teleop-precipicio",
            monotonic=monotonic)
        self._halt = threading.Event()
        self._thread: threading.Thread | None = None
        self._closed = False
        self._internal_error = False  # un fallo interno solo se rearma en local
        self._hung = False
        self._watchdog_s = max(WATCHDOG_PERIODS / limits.loop_hz, WATCHDOG_MIN_S)
        self._order: _Order | None = None
        self._order_at = 0.0
        self._driver: tuple[str, float] | None = None
        self._seqs: dict[str, int] = {}
        self._speed = 0.0  # con signo, lo último ordenado a los motores
        self._sent: float | None = 0.0  # lo último enviado a los motores; None = desconocido
        self._last_stop_at = self._monotonic()
        self._steer_sent: float | None = None
        self._pan = self._tilt = 0.0
        self._distance: float | None = None
        self._blind_expired = False
        self._cliff: str | None = None
        self._supervisor: tuple[bool, str] = (True, "OK")
        self._last_tick = self._last_ok_tick = self._monotonic()

    @contextmanager
    def _state(self, timeout: float = STATE_LOCK_TIMEOUT_S) -> Iterator[bool]:
        got = self._lock.acquire(timeout=timeout)
        try:
            yield got
        finally:
            if got:
                self._lock.release()

    # ---- órdenes externas -------------------------------------------------
    def submit_drive(self, throttle: float, steering: float, speed: float, *, client_id: str,
                     seq: int | None = None) -> TeleopReply:
        valid = (_drive_values_ok(throttle, steering, speed) and isinstance(client_id, str)
                 and bool(client_id.strip()) and _seq_ok(seq))
        if not valid:
            return TeleopReply(False, "VALOR_INVALIDO")
        if self._check_watchdog():
            return TeleopReply(False, "CONTROL_COLGADO")
        now = self._monotonic()
        with self._state() as got:
            if not got:
                return TeleopReply(False, "CONTROL_OCUPADO")
            if self._closed:
                return TeleopReply(False, "CERRADO")
            if self._arbiter():
                return TeleopReply(False, "PARADA_ENCLAVADA")
            ready, why = self._read_supervisor()
            if not ready:
                return TeleopReply(False, f"SUPERVISOR: {why}")
            if self._driver_lease(now) not in (None, client_id):
                return TeleopReply(False, "OTRO_CONDUCTOR")
            if seq is not None and seq <= self._seqs.get(client_id, -1):
                return TeleopReply(False, "ORDEN_ANTIGUA")
            self._remember_seq(client_id, seq)
            self._driver = (client_id, now)
            self._order, self._order_at = _Order(float(throttle), float(steering), float(speed)), now
            return TeleopReply(True, "OK")

    def _remember_seq(self, client_id: str, seq: int | None) -> None:
        if seq is None:
            return
        self._seqs.pop(client_id, None)
        self._seqs[client_id] = seq
        while len(self._seqs) > MAX_TRACKED_CLIENTS:
            self._seqs.pop(next(iter(self._seqs)))

    def submit_camera(self, pan_deg: float, tilt_deg: float) -> TeleopReply:
        if not (is_number(pan_deg) and is_number(tilt_deg)):
            return TeleopReply(False, "VALOR_INVALIDO")
        pan = clamp(float(pan_deg), self._limits.pan_limits_deg)
        tilt = clamp(float(tilt_deg), self._limits.tilt_limits_deg)
        with self._state() as got:
            if not got:
                return TeleopReply(False, "CONTROL_OCUPADO")
            if self._closed:
                return TeleopReply(False, "CERRADO")
        try:  # el servo mueve con rampa lenta: ni el lock de estado ni la parada esperan por él
            self._gate.call(lambda: self._camera.set_pan(pan), timeout=CAMERA_GATE_TIMEOUT_S)
            self._pan = pan
            self._gate.call(lambda: self._camera.set_tilt(tilt), timeout=CAMERA_GATE_TIMEOUT_S)
            self._tilt = tilt
        except HardwareBusy:
            return TeleopReply(False, "CAMARA: ocupada")
        except Exception as exc:  # noqa: BLE001 - CameraServoError, ValueError o fallo del SDK
            LOGGER.warning("cámara: %s", exc)
            return TeleopReply(False, f"CAMARA: {str(exc)[:REASON_MAX_CHARS]}")
        return TeleopReply(True, "OK")

    def request_stop(self, reason: str) -> TeleopReply:
        """Enclava el árbitro y para YA (antes de tomar el lock); funciona siempre."""
        self._arbiter.request(StopSource.PANEL, reason)
        error = self._raw_stop()
        with self._state() as got:
            if got:
                error = self._stop_locked()  # segunda parada ya con el estado: confirma y fija _sent
        if error is not None:
            return TeleopReply(True, f"OK (fallo al parar: {type(error).__name__})")
        return TeleopReply(True, "OK")

    def rearm(self, *, confirmed_by: str) -> TeleopReply:
        with self._state() as got:
            if not got:
                return TeleopReply(False, "CONTROL_OCUPADO")
            latched = self._arbiter.latched
            if self._internal_error or (latched is not None and latched.source in LOCAL_REARM_SOURCES):
                return TeleopReply(False, "REARME_LOCAL_REQUERIDO")
            if not self._arbiter.rearm(confirmed_by=confirmed_by):
                return TeleopReply(False, "VALOR_INVALIDO")
            self._order, self._driver = None, None  # nada arranca solo tras rearmar
            return TeleopReply(True, "OK")

    # ---- bucle de control -------------------------------------------------
    def tick(self) -> None:
        if self._closed:
            return
        sample = self._sample()  # E/S de sensores fuera del lock de estado
        now = self._monotonic()
        with self._lock:
            if self._closed:
                return
            try:
                self._control_cycle(now, sample)
            except Exception as exc:  # noqa: BLE001 - cualquier fallo del backend: parar y enclavar
                self._fail_safe(f"TELEOP_BACKEND:{type(exc).__name__}: {str(exc)[:80]}")
        self._last_ok_tick = self._monotonic()
        self._send_beat()

    def _sample(self) -> _Sample:
        if not self._distance_reader.running:
            return _Sample(self._read_supervisor(), read_distance_cm(self._read_distance),
                           read_cliff(self._cliff_check))
        distance, at = None, None
        latest = self._distance_reader.latest()
        if latest is not None:
            distance, at = latest
            if self._monotonic() - at > self._limits.distance_hold_s:
                distance, at = None, None  # lectura vieja: sin distancia (ciego)
        return _Sample(self._read_supervisor(), distance, self._latest_cliff(), at)

    def _latest_cliff(self) -> str | None:
        reader = self._cliff_reader
        if reader is None:
            return None
        latest = reader.latest()
        if latest is None:
            return "ERROR_PRECIPICIO:SIN_LECTURA"
        if self._monotonic() - latest[1] > CLIFF_MAX_AGE_S:
            return "ERROR_PRECIPICIO:LECTURA_CADUCADA"
        return latest[0]

    def _control_cycle(self, now: float, sample: _Sample) -> None:
        dt = min(max(now - self._last_tick, 0.0), MAX_TICK_DT_S)
        self._last_tick = now
        self._supervisor, self._cliff = sample.supervisor, sample.cliff
        stamp = now if sample.distance_at is None else sample.distance_at
        self._distance = self._tracker.update(sample.distance, stamp if sample.distance is not None else now)
        self._blind_expired = self._tracker.blind_expired(now)
        order = self._fresh_order(now)
        if self._arbiter() or not self._supervisor[0]:
            order = None
        try:
            self._apply_steering(order.steering * self._limits.max_steering_deg if order else 0.0)
        except HardwareBusy:
            LOGGER.debug("HAT ocupada: se omite la dirección en este ciclo")
        try:
            self._apply_motion(self._ramp(self._target_speed(order), dt), now)
        except HardwareBusy:
            LOGGER.debug("HAT ocupada: se omite la orden de avance en este ciclo")

    def _target_speed(self, order: _Order | None) -> float:
        if order is None:
            return 0.0
        limits = self._limits
        base = self._lift(abs(order.throttle) * order.speed)
        if order.throttle < 0:
            return -min(base * limits.max_speed, limits.max_reverse_speed)
        forward = min(base * limits.max_speed, limits.max_speed)
        if self._cliff is not None:
            return 0.0
        distance = self._distance
        if distance is None:
            return min(forward, limits.blind_expired_speed if self._blind_expired else limits.blind_speed)
        if distance <= limits.obstacle_stop_cm:
            return 0.0
        if distance < limits.obstacle_slow_cm:
            span = limits.obstacle_slow_cm - limits.obstacle_stop_cm
            return forward * (distance - limits.obstacle_stop_cm) / span
        return forward

    def _lift(self, fraction: float) -> float:
        """Reparte el recorrido del joystick entre la potencia mínima útil y el tope."""
        if fraction < LIFT_DEADZONE or self._limits.min_moving_speed <= 0:
            return fraction
        floor = self._limits.min_moving_speed / self._limits.max_speed
        return floor + (1.0 - floor) * min(fraction, 1.0)

    def _ramp(self, target: float, dt: float) -> float:
        current = self._speed
        if target == 0 or target * current < 0:
            return 0.0  # frenar o invertir el sentido es inmediato (pasa por parado)
        if abs(target) <= abs(current):
            return target
        return copysign(min(abs(target), abs(current) + self._limits.accel_per_s * dt), target)

    def _apply_motion(self, speed: float, now: float) -> None:
        if self._closed or self._arbiter():  # una parada llegada durante el tick anula el avance
            speed = 0.0
        speed = 0.0 if abs(speed) < MIN_SPEED else speed
        if speed == 0:
            self._speed = 0.0
            if self._sent != 0.0 or now - self._last_stop_at >= STOP_RESEND_S:
                self._resend_stop(now)
            return
        if speed == self._sent:
            self._speed = speed
            return
        self._sent = None  # si la orden falla no se sabe qué hace el motor
        if speed > 0:
            self._gate.call(lambda: self._motion.drive_forward(speed))
        else:
            self._gate.call(lambda: self._motion.drive_backward(-speed))
        self._sent = self._speed = speed

    def _resend_stop(self, now: float) -> None:
        self._sent = None
        try:
            self._gate.call(self._motion.stop, urgent=True)
        except Exception:
            if not self._arbiter():
                raise  # sin parada enclavada: el fallo la enclava (fail-safe)
            LOGGER.debug("stop() sigue fallando; se reintenta en el siguiente tick")
            return
        self._sent, self._last_stop_at = 0.0, now

    def _apply_steering(self, degrees: float) -> None:
        if self._steer_sent is None or abs(degrees - self._steer_sent) > 1e-6:
            self._gate.call(lambda: self._steering.set_steering(degrees))
            self._steer_sent = degrees

    def _raw_stop(self) -> Exception | None:
        """motion.stop() sin lock de estado; la HAT se intenta aunque otro la tenga."""
        try:
            self._gate.call(self._motion.stop, urgent=True)
        except Exception as exc:  # noqa: BLE001
            LOGGER.error("fallo al parar los motores: %s", exc)
            return exc
        return None

    def _stop_locked(self) -> Exception | None:
        """Con el lock de estado: borra la intención y para; _sent queda None si stop() falla."""
        self._order, self._driver, self._speed, self._sent = None, None, 0.0, None
        error = self._raw_stop()
        if error is None:
            self._sent, self._last_stop_at = 0.0, self._monotonic()
        return error

    def _fail_safe(self, reason: str) -> None:
        if not self._internal_error:
            LOGGER.error("MANDO: %s; parada enclavada", reason)
        self._internal_error = True
        if not self._arbiter():
            self._arbiter.request(StopSource.INTERNAL_ERROR, reason)
        with self._state() as got:
            if got:
                self._stop_locked()
        if not got:
            self._raw_stop()

    def _check_watchdog(self) -> bool:
        """True si el hilo de control murió o dejó de dar ticks: enclava y para sin usar el lock."""
        thread = self._thread
        if thread is None or self._closed:
            return False
        stale = self._monotonic() - self._last_ok_tick > self._watchdog_s
        if thread.is_alive() and not stale:
            return False
        if not self._hung:
            self._hung = self._internal_error = True
            LOGGER.error("MANDO: hilo de control colgado o muerto; parada enclavada")
            self._arbiter.request(StopSource.INTERNAL_ERROR, "CONTROL_COLGADO")
        self._raw_stop()
        return True

    # ---- lecturas protegidas ---------------------------------------------
    def _read_supervisor(self) -> tuple[bool, str]:
        return read_supervisor(self._supervisor_ready)

    def _send_beat(self) -> None:
        if self._beat is None:
            return
        try:
            self._beat()
        except Exception as exc:  # noqa: BLE001 - el latido no debe tumbar el bucle
            LOGGER.warning("latido fallido: %s", exc)

    def _fresh_order(self, now: float) -> _Order | None:
        if self._order is None or now - self._order_at > self._limits.command_ttl_s:
            return None
        return self._order

    def _driver_lease(self, now: float) -> str | None:
        if self._driver is None or now - self._driver[1] >= self._limits.driver_lease_s:
            return None
        return self._driver[0]

    # ---- ciclo de vida ----------------------------------------------------
    def start(self) -> None:
        with self._state() as got:
            if not got or self._closed or (self._thread is not None and self._thread.is_alive()):
                return
            self._last_ok_tick = self._monotonic()
            self._start_sensors()
            self._thread = threading.Thread(target=self._run, name="teleop-control", daemon=True)
            self._thread.start()

    def _start_sensors(self) -> None:
        self._distance_reader.start()
        if self._cliff_reader is not None:
            self._cliff_reader.start()

    def _stop_sensors(self) -> None:
        self._distance_reader.stop()
        if self._cliff_reader is not None:
            self._cliff_reader.stop()

    def _run(self) -> None:
        period = 1.0 / self._limits.loop_hz
        try:
            while not self._halt.wait(period):
                self.tick()
        except BaseException as exc:  # noqa: BLE001 - el hilo no puede morir sin parar y enclavar
            self._fail_safe(f"TELEOP_HILO:{type(exc).__name__}")

    def close(self) -> None:
        """Para primero (sin lock), luego detiene el hilo; los locks se piden con tiempo máximo."""
        with self._state(CLOSE_LOCK_TIMEOUT_S):
            already, self._closed = self._closed, True
        if already:
            return
        self._raw_stop()  # antes del join: el hilo podría estar colgado
        self._halt.set()
        self._stop_sensors()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(JOIN_TIMEOUT_S)
        error = self._raw_stop()
        for _ in range(CLOSE_STOP_ATTEMPTS):
            if error is None:
                break
            time.sleep(CLOSE_RETRY_PAUSE_S)
            error = self._raw_stop()
        with self._state(CLOSE_LOCK_TIMEOUT_S) as got:
            if got:
                self._order, self._speed, self._sent = None, 0.0, 0.0 if error is None else None
        guarded(lambda: self._gate.call(self._steering.center, urgent=True), "centrar dirección")
        guarded(lambda: self._gate.call(self._camera.park, urgent=True, timeout=CAMERA_GATE_TIMEOUT_S),
                "aparcar cámara")

    # ---- estado -----------------------------------------------------------
    def snapshot(self) -> dict[str, Any]:
        self._check_watchdog()
        now = self._monotonic()
        with self._state() as got:
            data = self._snapshot_data(now)
        if not got:  # el hilo de control retiene el lock: no se afirma que se pueda conducir
            data = {**data, "conducible": False, "bloqueo": "CONTROL_OCUPADO"}
        return data

    def _snapshot_data(self, now: float) -> dict[str, Any]:
        latched = self._arbiter.latched
        ready, why = self._supervisor
        order = None if latched else self._fresh_order(now)
        age = None if self._order is None else round(max(now - self._order_at, 0.0), 3)
        return {
            "modo": "MANDO", "conducible": latched is None and ready and not self._hung,
            "bloqueo": self._block_label(order, ready), "parada": latched.reason if latched else None,
            "velocidad": round(self._speed, 3), "acelerador": order.throttle if order else 0.0,
            "direccion_deg": round(self._steer_sent or 0.0, 2), "tope_velocidad": self._limits.max_speed,
            "camara": {"pan": self._pan, "tilt": self._tilt},
            "distancia_cm": None if self._distance is None else round(self._distance, 1),
            "precipicio": self._cliff, "supervisor": "OK" if ready else why, "edad_orden_s": age,
            "conductor": self._driver_lease(now),
        }

    def _block_label(self, order: _Order | None, supervisor_ok: bool) -> str | None:
        if self._hung:
            return "CONTROL_COLGADO"
        if not supervisor_ok:
            return "SUPERVISOR"
        if self._cliff is not None:
            return "PRECIPICIO"
        if self._distance is not None and self._distance <= self._limits.obstacle_stop_cm:
            return "OBSTACULO"
        if self._distance is None and self._steer_sent is not None:  # ya hubo un tick
            return "SIN_DISTANCIA"
        return None if order is not None else "SIN_ORDEN"
