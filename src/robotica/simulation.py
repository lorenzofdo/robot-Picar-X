"""Mundo simulado de la misión H3 para ensayar sin robot (portátil, sin robot_hat).

Un mundo 2D sencillo y determinista (semilla) en el que el robot se mueve a partir
de las órdenes REALES que da la misión (``drive_forward``, ``drive_backward``, ``stop``,
``set_steering``, ``center``): no se salta ninguna política. Incluye:

* Cinemática de bicicleta (distancia entre ejes 9,5 cm, servo de primer orden):
  velocidad real = fracción de velocidad x ``cm_s`` (25 cm/s a 1,0; ~7,5 cm/s al 30 %)
  x ``accelerate``.
* Ultrasonido frontal: rayo contra la caja y la pared (planos perpendiculares al eje
  de salida), ruido de +-0,5 cm e INVALID si pasa de 400 cm. La caja puede
  desaparecer ``remove_box_s`` segundos después de que el robot se pare ante ella.
* Tres sensores de grises sobre una pista (recta, curva suave de 60 cm de radio y
  banda de bahía al final) con los valores ADC reales observados (suelo ~1200/1300/400,
  línea ~400/450/1300; el canal derecho con polaridad invertida) y ruido gaussiano.
* Cámara (JPEG válido y decodificable, sin bibliotecas externas), clasificador
  simulado con latencia y batería que baja despacio desde 8,1 V.

No simula: deslizamiento, inercia de los motores, luz, ruido del eco real ni la
cámara real. Es un ensayo de LÓGICA y de flujo, no una prueba física.
"""

from __future__ import annotations

import math
import random
import shutil
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

from robotica.autonomy import MAX_STEER_DEG
from robotica.camera_grabber import Frame
from robotica.contracts import ObservationQuality, SensorObservation
from robotica.grayscale_calibration import (
    ChannelCalibration, GrayscaleCalibration, SurfaceStats, save_calibration,
)
from robotica.floor_watch import Classification
from robotica.local_inference import LocalInferenceResult
from robotica.sensor_ids import ULTRASONIC_FRONT
from robotica.waste_classes import CLEAN_CLASS, WASTE_CLASSES

WHEELBASE_CM = 9.5
SENSOR_AHEAD_CM = 12.0  # sensores delante del eje trasero; el origen del mundo es el sensor
SENSOR_SPACING_CM = 2.0
LINE_HALF_WIDTH_CM = 0.95
SENSOR_BLUR_CM = 0.3
SERVO_TAU_S = 0.08
MAX_SUBSTEP_S = 0.02
MAX_ADVANCE_S = 120.0
ULTRASONIC_NOISE_CM = 0.5
ULTRASONIC_MIN_CM = 2.0
ULTRASONIC_MAX_CM = 400.0
BOX_HALF_WIDTH_CM = 15.0
WALL_HALF_WIDTH_CM = 500.0
BOX_NEAR_CM = 40.0  # «parado ante la caja»
MIN_RAY_COS = 0.05
ADC_NOISE_STD = 25.0
ADC_MAX = 4095.0
BATTERY_START_V = 8.1
BATTERY_DROP_V_PER_S = 0.002
BATTERY_MIN_V = 6.0
MAX_ORDERS_KEPT = 2000
SIM_SENSOR_REASON = "OUT_OF_RANGE"
# Rampa simulada: el haz del ultrasonido (a ~5 cm del suelo) toca la superficie inclinada
# unos RAMP_BEAM_CM más allá del pie; por debajo de RAMP_MIN_SPEED las ruedas patinan.
RAMP_BEAM_CM = 18.0
RAMP_MIN_SPEED = 0.40

# Valores ADC observados en el robot (izquierdo, central, derecho); la marca es inventada.
GRAY_FLOOR = (1200.0, 1300.0, 400.0)
GRAY_LINE = (400.0, 450.0, 1300.0)
GRAY_MARK = (2400.0, 2500.0, 2400.0)
CALIBRATION_STD = ADC_NOISE_STD
CALIBRATION_SAMPLES = 20

MAX_PATROL_BAYS = 9
MIN_PATROL_SPACING_CM = 30.0
PATROL_TAIL_AFTER_LAST_CM = 40.0

# Hueco simulado: los tres grises ven ~30 cuentas (sin reflejo); cámara del suelo sintética.
HOLE_LEVEL = 30.0
RESIDUE_WINDOW_CM = 20.0  # el residuo en la ruta se «ve» a esta distancia del punto indicado
FLOOR_FRAME_SIZE = (64, 48)
FLOOR_LUMA = 190
RESIDUE_LUMA = 40
RESIDUE_DARK_FRACTION = 0.08
SIM_RESIDUE_CATEGORY = "plastico"

IA_MODES =("ok", "incidencia", "alterna", "oscura")


@dataclass(frozen=True)
class SimConfig:
    cm_s: float = 25.0  # cm/s a velocidad 1,0
    box_cm: float = 100.0  # 0 = sin caja
    wall_cm: float = 250.0  # 0 = sin pared
    remove_box_s: float | None = None
    accelerate: float = 1.0
    seed: int = 1
    # Opcionales para ajustar el seguimiento de línea (los valores por defecto no cambian nada):
    start_lateral_cm: float = 0.0  # desvío inicial del eje trasero (+: izquierda de la línea)
    start_heading_deg: float = 0.0  # ángulo inicial (+: hacia la izquierda)
    adc_noise_std: float = ADC_NOISE_STD  # ruido gaussiano de los grises (0 = sin ruido)
    ramp_cm: float = 0.0  # pie de la rampa desde la salida (0 = sin rampa)
    ramp_len_cm: float = 40.0
    # Vigilancia del suelo: huecos y residuos en la ruta (cm recorridos desde la salida) y fallo de cámara.
    hole_at_cm: tuple[float, ...] = ()
    hole_len_cm: float = 15.0
    route_residue_at_cm: tuple[float, ...] = ()
    camera_fail_at_s: float | None = None

    def __post_init__(self) -> None:
        if not (math.isfinite(self.cm_s) and self.cm_s > 0):
            raise ValueError("cm_s debe ser positivo")
        if not (math.isfinite(self.start_lateral_cm) and abs(self.start_lateral_cm) <= 20.0):
            raise ValueError("start_lateral_cm debe estar entre -20 y 20")
        if not (math.isfinite(self.start_heading_deg) and abs(self.start_heading_deg) <= 45.0):
            raise ValueError("start_heading_deg debe estar entre -45 y 45")
        if not (math.isfinite(self.adc_noise_std) and 0.0 <= self.adc_noise_std <= 500.0):
            raise ValueError("adc_noise_std debe estar entre 0 y 500")
        if not (math.isfinite(self.accelerate) and 1.0 <= self.accelerate <= 10.0):
            raise ValueError("accelerate debe estar entre 1 y 10")
        if not (math.isfinite(self.ramp_cm) and 0.0 <= self.ramp_cm <= 400.0):
            raise ValueError("ramp_cm debe estar entre 0 y 400")
        if not (math.isfinite(self.ramp_len_cm) and 5.0 <= self.ramp_len_cm <= 200.0):
            raise ValueError("ramp_len_cm debe estar entre 5 y 200")
        for name in ("hole_at_cm", "route_residue_at_cm"):
            positions = getattr(self, name)
            if not isinstance(positions, tuple) or not all(
                    isinstance(p, (int, float)) and math.isfinite(p) and 0.0 <= p <= 1000.0 for p in positions):
                raise ValueError(f"{name} debe ser una tupla de distancias entre 0 y 1000 cm")
        if not (math.isfinite(self.hole_len_cm) and 1.0 <= self.hole_len_cm <= 100.0):
            raise ValueError("hole_len_cm debe estar entre 1 y 100")
        if self.camera_fail_at_s is not None and not (
                math.isfinite(self.camera_fail_at_s) and self.camera_fail_at_s >= 0):
            raise ValueError("camera_fail_at_s debe ser >= 0")
        if self.box_cm < 0 or self.wall_cm < 0:
            raise ValueError("las distancias no pueden ser negativas")
        if self.remove_box_s is not None and not (math.isfinite(self.remove_box_s) and self.remove_box_s >= 0):
            raise ValueError("remove_box_s debe ser >= 0")


@dataclass(frozen=True)
class SimOrder:
    at_s: float
    kind: str  # DRIVE, STOP, STEER
    value: float | None


@dataclass(frozen=True)
class Track:
    """Línea en el suelo: recta, arco a la izquierda y recta final con la banda de bahía."""

    lead_cm: float = 60.0
    radius_cm: float = 60.0
    arc_deg: float = 60.0
    tail_cm: float = 50.0
    band_depth_cm: float = 12.0
    band_half_width_cm: float = 15.0
    # Patrulla multi-bahía: posición (cm, a lo largo de la recta final desde el fin del arco)
    # del centro de cada marca. Vacío = una sola banda al final (comportamiento original).
    mark_along_cm: tuple[float, ...] = ()
    mark_half_depth_cm: float = 6.0
    # Bahía en «cruce»: la banda es cinta NEGRA (los tres sensores leen LÍNEA), no una marca clara.
    band_dark: bool = False

    @classmethod
    def cross_band(cls, width_cm: float = 2.0) -> Track:
        """Pista de siempre con la bahía como banda negra transversal de ``width_cm`` (≈ cinta de 2 cm)."""
        if not (math.isfinite(width_cm) and 0 < width_cm <= 30):
            raise ValueError("width_cm debe estar en (0, 30]")
        return cls(band_depth_cm=width_cm / 2.0, band_dark=True)

    @classmethod
    def patrol(cls, bays: int, *, with_exit: bool = False, spacing_cm: float = 80.0,
               first_mark_cm: float = 40.0) -> Track:
        """Pista con ``bays`` marcas (+1 si ``with_exit``) separadas por línea normal."""
        if isinstance(bays, bool) or not isinstance(bays, int) or not 1 <= bays <= MAX_PATROL_BAYS:
            raise ValueError(f"bays debe ser un entero entre 1 y {MAX_PATROL_BAYS}")
        if not (math.isfinite(spacing_cm) and spacing_cm >= MIN_PATROL_SPACING_CM):
            raise ValueError(f"spacing_cm debe ser >= {MIN_PATROL_SPACING_CM}")
        if not (math.isfinite(first_mark_cm) and first_mark_cm >= 0):
            raise ValueError("first_mark_cm debe ser >= 0")
        count = bays + (1 if with_exit else 0)
        marks = tuple(first_mark_cm + i * spacing_cm for i in range(count))
        return cls(tail_cm=marks[-1] + PATROL_TAIL_AFTER_LAST_CM, mark_along_cm=marks)

    @property
    def _arc(self) -> float:
        return math.radians(self.arc_deg)

    @property
    def end_xy(self) -> tuple[float, float]:
        return (self.lead_cm + self.radius_cm * math.sin(self._arc),
                self.radius_cm * (1.0 - math.cos(self._arc)))

    def distance(self, x: float, y: float) -> float:
        """Distancia (cm) del punto al eje de la línea."""
        end_x, end_y = self.end_xy
        tail = (math.cos(self._arc), math.sin(self._arc))
        centre_x, centre_y = self.lead_cm, self.radius_cm
        angle = math.atan2(y - centre_y, x - centre_x)
        angle = min(-math.pi / 2 + self._arc, max(-math.pi / 2, angle))
        arc_point = (centre_x + self.radius_cm * math.cos(angle), centre_y + self.radius_cm * math.sin(angle))
        return min(
            _segment_distance(x, y, 0.0, 0.0, self.lead_cm, 0.0),
            math.hypot(x - arc_point[0], y - arc_point[1]),
            _segment_distance(x, y, end_x, end_y, end_x + self.tail_cm * tail[0], end_y + self.tail_cm * tail[1]),
        )

    def in_bay(self, x: float, y: float) -> bool:
        """True sobre la banda transversal de la bahía (los tres sensores ven la marca)."""
        end_x, end_y = self.end_xy
        ux, uy = math.cos(self._arc), math.sin(self._arc)
        along = (x - end_x) * ux + (y - end_y) * uy
        across = (x - end_x) * uy - (y - end_y) * ux
        if abs(across) > self.band_half_width_cm:
            return False
        if self.mark_along_cm:
            return any(abs(along - mark) <= self.mark_half_depth_cm for mark in self.mark_along_cm)
        return self.tail_cm - self.band_depth_cm <= along <= self.tail_cm + self.band_depth_cm


def _segment_distance(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


class SimWorld:
    """Robot, caja, pared y pista; sirve a la vez de ``drive``, ``steering`` y de sensores.

    El tiempo se integra de forma perezosa en cada lectura u orden, con el reloj
    inyectado (``clock``), así que las pruebas con reloj falso son deterministas.
    """

    def __init__(self, config: SimConfig | None = None, *, clock: Callable[[], float] = time.monotonic,
                 wall_clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
                 track: Track | None = None) -> None:
        self.config = config or SimConfig()
        self._clock = clock
        self._wall_clock = wall_clock
        self.track = track or Track()
        self._lock = threading.RLock()
        self._orders: deque[SimOrder] = deque(maxlen=MAX_ORDERS_KEPT)
        self._sequence = 0
        self._started = clock()
        self.reset()

    def reset(self) -> None:
        """Robot de nuevo en la salida, caja repuesta, órdenes en reposo (nueva ronda o prueba)."""
        with self._lock:
            self._ultra_rng = random.Random(self.config.seed)
            self._adc_rng = random.Random(self.config.seed + 1)
            self._rear_x, self._rear_y = -SENSOR_AHEAD_CM, self.config.start_lateral_cm
            self._theta = math.radians(self.config.start_heading_deg)
            self._speed_cmd = 0.0
            self._steer_cmd = 0.0
            self._steer_actual = 0.0
            self._time = self._clock()
            self._box_present = self.config.box_cm > 0
            self._box_stopped_since: float | None = None
            self.travelled_cm = 0.0

    # --- órdenes (mismo contrato que RobotHatV4MotionBackend / steering) -------
    def drive_forward(self, speed_fraction: float) -> None:
        self._set_speed("DRIVE", speed_fraction, 1.0)

    def drive_backward(self, speed_fraction: float) -> None:
        """Marcha atrás: misma fracción positiva; la cinemática usa velocidad con signo."""
        self._set_speed("BACK", speed_fraction, -1.0)

    def _set_speed(self, kind: str, speed_fraction: float, sign: float) -> None:
        if (isinstance(speed_fraction, bool) or not isinstance(speed_fraction, (int, float))
                or not math.isfinite(speed_fraction) or not 0 < speed_fraction <= 1):
            raise ValueError("speed_fraction debe estar en (0, 1]")
        with self._lock:
            self.update()
            self._speed_cmd = sign * float(speed_fraction)
            self._log(kind, float(speed_fraction))

    def stop(self) -> None:
        with self._lock:
            self.update()
            self._speed_cmd = 0.0
            self._log("STOP", None)

    def set_steering(self, angle_deg: float) -> None:
        if isinstance(angle_deg, bool) or not isinstance(angle_deg, (int, float)) or not math.isfinite(angle_deg):
            raise ValueError("angle_deg debe ser finito")
        with self._lock:
            self.update()
            self._steer_cmd = max(-MAX_STEER_DEG, min(MAX_STEER_DEG, float(angle_deg)))
            self._log("STEER", self._steer_cmd)

    def center(self) -> None:
        self.set_steering(0.0)

    def _log(self, kind: str, value: float | None) -> None:
        self._orders.append(SimOrder(self._time - self._started, kind, value))

    @property
    def orders(self) -> tuple[SimOrder, ...]:
        with self._lock:
            return tuple(self._orders)

    # --- estado ------------------------------------------------------------
    @property
    def speed_cm_s(self) -> float:
        return self._speed_cmd * self.config.cm_s * self.config.accelerate

    @property
    def box_present(self) -> bool:
        with self._lock:
            self.update()
            return self._box_present

    @property
    def heading_deg(self) -> float:
        with self._lock:
            self.update()
            return math.degrees(self._theta)

    def sensor_xy(self) -> tuple[float, float]:
        """Posición (cm) del conjunto de sensores; en la salida es (0, 0)."""
        with self._lock:
            self.update()
            return self._sensor_point(0.0)

    def update(self) -> None:
        """Integra el movimiento hasta ahora con las órdenes vigentes."""
        with self._lock:
            now = self._clock()
            elapsed = min(max(0.0, now - self._time), MAX_ADVANCE_S)
            self._time = now
            if elapsed > 0:
                steps = max(1, math.ceil(elapsed / MAX_SUBSTEP_S))
                for _ in range(steps):
                    self._step(elapsed / steps)
            self._update_box(now)

    def _step(self, dt: float) -> None:
        self._steer_actual += (1.0 - math.exp(-dt / SERVO_TAU_S)) * (self._steer_cmd - self._steer_actual)
        speed = self.speed_cm_s
        if speed == 0:
            return
        before_x = self._sensor_point(0.0)[0]
        self._theta -= speed / WHEELBASE_CM * math.tan(math.radians(self._steer_actual)) * dt
        self._rear_x += speed * math.cos(self._theta) * dt
        self._rear_y += speed * math.sin(self._theta) * dt
        foot = self.config.ramp_cm
        after_x = self._sensor_point(0.0)[0]
        # El pie de rampa solo aplica en avance: en marcha atrás no se bloquea el eje.
        if foot > 0 and speed > 0 and self._speed_cmd < RAMP_MIN_SPEED and before_x <= foot < after_x:
            # Sin potencia suficiente las ruedas patinan al pie de la rampa.
            self._rear_x -= after_x - foot
            return
        self.travelled_cm += abs(speed) * dt

    @property
    def distance_travelled_cm(self) -> float:
        """Distancia recorrida desde la salida (odómetro del mundo simulado)."""
        with self._lock:
            self.update()
            return self.travelled_cm

    def over_hole(self) -> bool:
        """True si el sensor de grises está sobre un hueco simulado."""
        travelled = self.distance_travelled_cm
        return any(start <= travelled < start + self.config.hole_len_cm for start in self.config.hole_at_cm)

    def near_route_residue(self) -> bool:
        """True si hay un residuo en la ruta a la vista de la cámara del suelo."""
        travelled = self.distance_travelled_cm
        return any(abs(travelled - at) <= RESIDUE_WINDOW_CM for at in self.config.route_residue_at_cm)

    def on_ramp(self) -> bool:
        """El robot ya ha pasado el pie de la rampa."""
        with self._lock:
            foot = self.config.ramp_cm
            return foot > 0 and self._sensor_point(0.0)[0] > foot

    def _sensor_point(self, lateral_cm: float) -> tuple[float, float]:
        """Punto de un sensor (lateral +: izquierda del robot)."""
        cos_t, sin_t = math.cos(self._theta), math.sin(self._theta)
        return (self._rear_x + SENSOR_AHEAD_CM * cos_t - lateral_cm * sin_t,
                self._rear_y + SENSOR_AHEAD_CM * sin_t + lateral_cm * cos_t)

    # --- ultrasonido -------------------------------------------------------
    def _obstacles(self) -> list[tuple[float, float]]:
        found = []
        if self._box_present:
            found.append((self.config.box_cm, BOX_HALF_WIDTH_CM))
        if self.config.wall_cm > 0:
            found.append((self.config.wall_cm, WALL_HALF_WIDTH_CM))
        foot = self.config.ramp_cm
        if foot > 0 and self._sensor_point(0.0)[0] <= foot:
            found.append((foot + RAMP_BEAM_CM, WALL_HALF_WIDTH_CM))  # la superficie inclinada
        return found

    def _ray_distance(self, planes: list[tuple[float, float]]) -> float | None:
        cos_t, sin_t = math.cos(self._theta), math.sin(self._theta)
        if cos_t <= MIN_RAY_COS:
            return None
        sx, sy = self._sensor_point(0.0)
        hits = []
        for plane_x, half_width in planes:
            distance = (plane_x - sx) / cos_t
            if distance >= 0 and abs(sy + distance * sin_t) <= half_width:
                hits.append(distance)
        return min(hits) if hits else None

    def _update_box(self, now: float) -> None:
        if not self._box_present or self.config.remove_box_s is None:
            return
        box_distance = self._ray_distance([(self.config.box_cm, BOX_HALF_WIDTH_CM)])
        if self._speed_cmd != 0 or box_distance is None or box_distance > BOX_NEAR_CM:
            self._box_stopped_since = None
            return
        if self._box_stopped_since is None:
            self._box_stopped_since = now
        elif now - self._box_stopped_since >= self.config.remove_box_s:
            self._box_present = False
            self._box_stopped_since = None

    def read_distance(self) -> SensorObservation:
        with self._lock:
            self.update()
            self._sequence += 1
            true_distance = self._ray_distance(self._obstacles())
            value = None if true_distance is None else true_distance + self._ultra_rng.uniform(
                -ULTRASONIC_NOISE_CM, ULTRASONIC_NOISE_CM)
            observed_at = self._wall_clock()
            if value is None or value > ULTRASONIC_MAX_CM:
                return SensorObservation(ULTRASONIC_FRONT, None, "cm", observed_at,
                                         ObservationQuality.INVALID, SIM_SENSOR_REASON, self._sequence)
            return SensorObservation(ULTRASONIC_FRONT, round(max(ULTRASONIC_MIN_CM, value), 1), "cm",
                                     observed_at, ObservationQuality.VALID, None, self._sequence)

    # --- grises ------------------------------------------------------------
    def read_grayscale(self) -> tuple[float, float, float]:
        """(izquierdo, central, derecho) en cuentas ADC, función de la posición sobre la pista."""
        with self._lock:
            self.update()
            values = []
            hole = self.over_hole()
            for index, lateral in enumerate((SENSOR_SPACING_CM, 0.0, -SENSOR_SPACING_CM)):
                x, y = self._sensor_point(lateral)
                if hole:
                    base = HOLE_LEVEL
                elif self.track.in_bay(x, y):
                    base = GRAY_LINE[index] if self.track.band_dark else GRAY_MARK[index]
                else:
                    z = (self.track.distance(x, y) - LINE_HALF_WIDTH_CM) / SENSOR_BLUR_CM
                    coverage = 0.0 if z > 40 else 1.0 / (1.0 + math.exp(z))
                    base = GRAY_FLOOR[index] + coverage * (GRAY_LINE[index] - GRAY_FLOOR[index])
                noisy = base + self._adc_rng.gauss(0.0, self.config.adc_noise_std)
                values.append(round(min(ADC_MAX, max(0.0, noisy)), 1))
            return values[0], values[1], values[2]

    def read_battery(self) -> float:
        with self._lock:
            return round(max(BATTERY_MIN_V, BATTERY_START_V - BATTERY_DROP_V_PER_S * (self._clock() - self._started)), 2)


def write_sim_calibration(path: Path, channels: tuple[str, str, str] = ("A0", "A1", "A2")) -> GrayscaleCalibration:
    """Escribe una calibración de grises coherente con ``SimWorld`` (con marca de bahía)."""
    def stats(mean: float) -> SurfaceStats:
        spread = 2.5 * CALIBRATION_STD
        # Rango acotado al ADC: con la cinta cubriendo el sensor (~6 cuentas) el mínimo saldría
        # negativo y load_calibration rechazaría el fichero.
        return SurfaceStats(mean, CALIBRATION_STD, max(0.0, mean - spread), min(ADC_MAX, mean + spread),
                            CALIBRATION_SAMPLES)

    items = [ChannelCalibration(channels[i], stats(GRAY_FLOOR[i]), stats(GRAY_LINE[i]), stats(GRAY_MARK[i]))
             for i in range(3)]
    calibration = GrayscaleCalibration(*items)
    calibration.require_valid()
    save_calibration(path, calibration)
    return calibration


# --- cámara ------------------------------------------------------------------

_PHOTO_WIDTH, _PHOTO_HEIGHT = 128, 96
_MIN_PHOTO_BYTES = 1500
_JPEG_SUFFIXES = (".jpg", ".jpeg")


class _BitWriter:
    def __init__(self) -> None:
        self.data = bytearray()
        self._acc, self._bits = 0, 0

    def put(self, value: int, count: int) -> None:
        for shift in range(count - 1, -1, -1):
            self._acc = (self._acc << 1) | ((value >> shift) & 1)
            self._bits += 1
            if self._bits == 8:
                self._flush_byte()

    def _flush_byte(self) -> None:
        self.data.append(self._acc)
        if self._acc == 0xFF:
            self.data.append(0x00)  # byte stuffing
        self._acc, self._bits = 0, 0

    def finish(self) -> bytes:
        if self._bits:
            self.put((1 << (8 - self._bits)) - 1, 8 - self._bits)  # relleno con unos
        return bytes(self.data)


def _segment(marker: int, payload: bytes) -> bytes:
    return b"\xff" + bytes([marker]) + struct.pack(">H", len(payload) + 2) + payload


def build_sim_jpeg(residue: bool, variant: int = 0, *, dark: bool = False) -> bytes:
    """JPEG en escala de grises de 128x96 (decodificable) con la biblioteca estándar.

    Bloques 8x8 de color plano: solo hay coeficiente DC, con tablas de Huffman propias
    (categorías DC de 4 bits y un único símbolo AC, el de fin de bloque). La imagen
    es un suelo claro con borde y, si ``residue``, una mancha oscura (desplazada con
    ``variant``). Con ``dark`` es casi negra (luz apagada). Se rellena con un
    comentario hasta superar el tamaño mínimo.
    """
    blocks_x, blocks_y = _PHOTO_WIDTH // 8, _PHOTO_HEIGHT // 8
    spot_x, spot_y = 5 + variant % 4, 3 + (variant // 4) % 3
    writer = _BitWriter()
    previous = 0
    for by in range(blocks_y):
        for bx in range(blocks_x):
            level = 200 + 20 * ((bx + by) % 2 == 0) - 20 * (bx in (0, blocks_x - 1) or by in (0, blocks_y - 1))
            if residue and spot_x <= bx < spot_x + 4 and spot_y <= by < spot_y + 3:
                level = 50
            if dark:
                level = 8 + 4 * ((bx + by) % 2 == 0)
            diff = (level - 128) - previous
            previous = level - 128
            size = abs(diff).bit_length()
            writer.put(size, 4)
            if size:
                writer.put(diff if diff >= 0 else diff + (1 << size) - 1, size)
            writer.put(0, 1)  # fin de bloque
    scan = writer.finish()
    dqt = _segment(0xDB, b"\x00" + bytes([8]) * 64)
    sof = _segment(0xC0, bytes([8]) + struct.pack(">HH", _PHOTO_HEIGHT, _PHOTO_WIDTH) + bytes([1, 1, 0x11, 0]))
    dht_dc = _segment(0xC4, b"\x00" + bytes([0, 0, 0, 12] + [0] * 12) + bytes(range(12)))
    dht_ac = _segment(0xC4, b"\x10" + bytes([1] + [0] * 15) + b"\x00")
    sos = _segment(0xDA, bytes([1, 1, 0x00, 0, 63, 0]))
    body = dqt + sof + dht_dc + dht_ac + sos + scan
    padding = max(0, _MIN_PHOTO_BYTES - len(body) - 4 - 2 - 2)
    comment = _segment(0xFE, b"SIMULACION " + b"." * max(0, padding - 11))
    return b"\xff\xd8" + comment + body + b"\xff\xd9"


class SimCamera:
    """Escribe una foto por captura; el nombre dice qué «se ve» (limpio o residuo_<clase>).

    ``mode`` (ok/incidencia/alterna) decide si la foto de cada ronda de inspección
    (``photos_per_round`` fotos) muestra residuo. Con ``samples_dir`` que contenga
    subcarpetas ``limpio/`` y ``residuo/`` con JPEG, se copia una de ellas (para
    probar el modelo real); si no, se genera la imagen sintética.
    """

    def __init__(self, folder: Path, *, mode: str = "ok", photos_per_round: int = 3,
                 samples_dir: Path | None = None, seed: int = 1,
                 clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc)) -> None:
        if mode not in IA_MODES:
            raise ValueError(f"mode debe ser uno de {IA_MODES}")
        if photos_per_round < 1:
            raise ValueError("photos_per_round debe ser >= 1")
        self._folder, self._mode, self._per_round = Path(folder), mode, photos_per_round
        self._samples = Path(samples_dir) if samples_dir else None
        self._rng = random.Random(seed)
        self._clock = clock
        self._count = 0
        self._lock = threading.Lock()

    def shows_residue(self, round_index: int) -> bool:
        return self._mode == "incidencia" or (self._mode == "alterna" and round_index % 2 == 1)

    def check_light(self) -> str | None:
        """Comprobación de luz simulada: solo el modo ``oscura`` está a oscuras."""
        if self._mode != "oscura":
            return None
        from robotica.image_brightness import DEFAULT_DARK_THRESHOLD, BrightnessCheck
        return BrightnessCheck(4.0, DEFAULT_DARK_THRESHOLD).warning()

    def capture(self) -> Path:
        with self._lock:
            index = self._count
            self._count += 1
        round_index = index // self._per_round
        residue = self.shows_residue(round_index)
        kind = "oscura" if self._mode == "oscura" else (
            f"residuo-{_waste_for_round(round_index)}" if residue else "limpio")
        self._folder.mkdir(parents=True, exist_ok=True)
        target = self._folder / f"mision-sim-{self._clock():%Y%m%dT%H%M%S}-{index:03d}-{kind}.jpg"
        sample = None if self._mode == "oscura" else self._pick_sample("residuo" if residue else "limpio")
        if self._mode == "oscura":
            target.write_bytes(build_sim_jpeg(False, index, dark=True))
        elif sample is not None:
            shutil.copyfile(sample, target)
        else:
            target.write_bytes(build_sim_jpeg(residue, index))
        return target

    def _pick_sample(self, subfolder: str) -> Path | None:
        if self._samples is None:
            return None
        folder = self._samples / subfolder
        try:
            files = sorted(p for p in folder.iterdir() if p.is_file() and p.suffix.lower() in _JPEG_SUFFIXES)
        except OSError:
            return None
        return self._rng.choice(files) if files else None


def _waste_for_round(round_index: int) -> str:
    wastes = [name for name in WASTE_CLASSES if name != CLEAN_CLASS]
    return wastes[(round_index // 2) % len(wastes)]


class SimClassifier:
    """IA simulada: lee en el nombre de la foto qué mostraba la cámara y tarda un poco."""

    def __init__(self, *, seed: int = 1, sleep: Callable[[float], None] = time.sleep,
                 min_latency_s: float = 0.08, max_latency_s: float = 0.2) -> None:
        self._rng = random.Random(seed)
        self._sleep = sleep
        self._latency = (min_latency_s, max_latency_s)
        self._lock = threading.Lock()

    def __call__(self, photo: Path) -> LocalInferenceResult:
        with self._lock:
            latency_s = self._rng.uniform(*self._latency)
            confidence = round(self._rng.uniform(0.88, 0.97), 3)
        self._sleep(latency_s)
        stem = Path(photo).stem
        latency_ms = round(latency_s * 1000.0, 1)
        if stem.endswith("-oscura"):
            # Igual que la IA real: a oscuras no se ejecuta el modelo.
            return LocalInferenceResult("INCIDENCIA", 0.0, 0.0, "IMAGEN_OSCURA", {}, "SIMULADO",
                                        brightness=4.0)
        if "-residuo-" in stem:
            category = stem.rsplit("-residuo-", 1)[1]
            if category not in WASTE_CLASSES or category == CLEAN_CLASS:
                category = "otros_residuos"
            scores = {CLEAN_CLASS: round(1 - confidence, 3), category: confidence}
            return LocalInferenceResult("INCIDENCIA", confidence, latency_ms, "WASTE_DETECTED", scores,
                                        "SIMULADO", category, True)
        other = "otros_residuos"
        scores = {CLEAN_CLASS: confidence, other: round(1 - confidence, 3)}
        return LocalInferenceResult("OK", confidence, latency_ms, "CLASSIFIED", scores,
                                    "SIMULADO", CLEAN_CLASS, True)


# --- cámara del suelo (vigilancia en marcha) --------------------------------

def build_floor_frame(residue: bool) -> Frame:
    """Fotograma RGB sintético: suelo claro y, con ``residue``, una mancha oscura en el centro."""
    width, height = FLOOR_FRAME_SIZE
    data = bytearray([FLOOR_LUMA]) * (width * height * 3)
    if residue:
        for row in range(height // 3, 2 * height // 3):
            start = (row * width + width // 3) * 3
            data[start:start + (width // 3) * 3] = bytes([RESIDUE_LUMA]) * ((width // 3) * 3)
    return Frame(width, height, bytes(data))


class SimFloorGrabber:
    """Cámara del suelo simulada: ve residuo cerca de ``route_residue_at_cm`` y falla tras ``camera_fail_at_s``."""

    def __init__(self, world: SimWorld, *, clock: Callable[[], float] = time.monotonic) -> None:
        self._world = world
        self._clock = clock
        self._started: float | None = None  # el reloj del fallo corre desde la primera captura
        self.closed = 0

    def grab(self) -> Frame | None:
        now = self._clock()
        if self._started is None:
            self._started = now
        fail_at = self._world.config.camera_fail_at_s
        if fail_at is not None and now - self._started >= fail_at:
            return None
        return replace(build_floor_frame(self._world.near_route_residue()), captured_at=now)

    def close(self) -> None:
        self.closed += 1


def sim_floor_classify(frame: Frame) -> Classification:
    """Clasificador simulado de fotogramas del suelo: mancha oscura = residuo."""
    dark = sum(1 for offset in range(0, len(frame.rgb), 3) if frame.rgb[offset] < 100)
    if dark / (frame.width * frame.height) >= RESIDUE_DARK_FRACTION:
        return Classification(SIM_RESIDUE_CATEGORY, 0.9)
    return Classification(CLEAN_CLASS, 0.93)
