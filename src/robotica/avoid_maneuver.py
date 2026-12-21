"""Maniobra de SORTEO de un obstáculo en el modo línea (H4+): política pura y sin marcha atrás.

El PiCar-X tiene dirección Ackermann y NO tiene sensor trasero: no puede dar marcha atrás ni girar
sobre sí mismo. La maniobra es un recorrido con tres fases temporizadas (reloj monótono del bucle):

0. ``ATRAS`` (17-dic): si empieza demasiado pegado (más cerca que ``stop_cm`` - ``BACKUP_MARGIN_CM``), marcha atrás
   RECTA hasta que el ultrasonido (delantero: ve el obstáculo alejarse) marque ``stop_cm``, como mucho ``backup_s``
   (1 s). Si no está tan pegado, no retrocede y la maniobra es la de siempre. El robot levantado la para igual.
1. ``SALIDA``: arco hacia el lado elegido (``steer = ±giro``) a velocidad lenta. Dura al menos ``exit_s`` y
   sigue mientras el ultrasonido vea el obstáculo delante (17-dic): termina con ``CLEAR_READINGS`` lecturas
   seguidas por encima de ``stop_cm + CLEAR_MARGIN_CM`` (sin eco cuenta como libre con --sin-eco-es-libre),
   o al llegar a ``EXIT_MAX_S``. Si ya está libre en ``exit_s``, los tiempos son los de siempre.
2. ``PARALELO``: recto, pasando junto al obstáculo.
3. ``VUELTA``: arco contrario (hacia la línea) buscando la LÍNEA con los grises: el canal central, o
   cualquiera, en ``LINE`` durante >= ``LINE_CONFIRM_READINGS`` lecturas seguidas. Al verla, éxito.

Misma interfaz que ``LineDrivePolicy``: ``step(distance_cm, now_s, gray) -> DriveCommand``. Es lógica
pura: no lee sensores ni mueve motores. El bucle de conducción existente (armado, latidos, watchdog,
StopArbiter, PARADA, PAUSA y pérdida de enlace) sigue mandando; esta política solo propone órdenes.

Paradas seguras (``BLOCKED``, motores a 0, la misión termina como un BLOCKED de línea):

* ``AVOID_BLOCKED``: en SALIDA, distancia < max(entrada - ``ENTRY_MARGIN_CM``, 10 cm) con entrada =
  min(mediana de las 3 primeras lecturas válidas, ``stop_cm``); en PARALELO y VUELTA, distancia < ``stop_cm``
  (sin margen); o inválido de forma sostenida (> ``INVALID_MAX_S``).
* ``AVOID_LINE_NOT_FOUND``: se agotó ``VUELTA`` (o el presupuesto total) sin ver la línea.
* ``ALL_LINE_TIMEOUT``: los tres grises en ``LINE`` durante varias lecturas (robot levantado), como en línea.

Velocidad: ``max(MIN_SPEED, min(avoid_speed, MAX_AVOID_SPEED))``; nunca negativa ni por encima de la
configurada. Todos los tiempos y el giro se CALIBRAN en el previo con el bloque real.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from math import isfinite
from statistics import median

from robotica.autonomy import MIN_SPEED, DriveCommand, MotionState
from robotica.line_follow import ALL_LINE_REASON

GrayReadings = tuple[float | None, float | None, float | None]

SIDE_LEFT = "IZQUIERDA"
SIDE_RIGHT = "DERECHA"
SIDES = (SIDE_LEFT, SIDE_RIGHT)
MAX_AVOID_SPEED = 0.45
# 16-dic: a 0,25 con la dirección girada solo giraba una rueda (la otra se clavaba): mínimo 0,4.
AVOID_MIN_POWER = 0.4
DEFAULT_STEER_DEG = 25.0
STEER_RANGE_DEG = (10.0, 35.0)  # el servo real recorta a MAX_STEER_DEG (25): ver steering_backend
DEFAULT_TIMES_S = (1.0, 1.2, 3.0)  # SALIDA, PARALELO, VUELTA_MAX
EXIT_RANGE_S = (0.3, 3.0)
PARALLEL_RANGE_S = (0.0, 4.0)
RETURN_RANGE_S = (0.5, 6.0)
MAX_TOTAL_S = 8.0  # presupuesto total de la maniobra (sin contar la marcha atrás inicial)
DEFAULT_BACKUP_S = 1.0  # 17-dic: tope de la marcha atrás antes de salir (0 = sin ella)
BACKUP_MARGIN_CM = 5.0  # retrocede si empieza a menos de stop_cm - 5 (20 cm), hasta stop_cm (25 cm)
BACKUP_RANGE_S = (0.0, 2.0)
INVALID_MAX_S = 0.3
# ENTRY_MARGIN_CM y MAX_AVOID_SPEED dependen de la velocidad REAL a 0,25: medirla en banco con
# tools/medir_velocidad.py antes de fiarse (7 cm es una estimación, NO un valor medido).
ENTRY_MARGIN_CM = 7.0  # cuánto puede acercarse al obstáculo SOLO durante la SALIDA
ENTRY_READINGS = 3  # mediana de las primeras lecturas válidas
MIN_ABSOLUTE_CM = 10.0  # suelo absoluto de la guarda relajada de la SALIDA
LINE_CONFIRM_READINGS = 2
# 17-dic: la SALIDA no acaba mientras el ultrasonido vea el obstáculo (como mucho EXIT_MAX_S).
CLEAR_MARGIN_CM = 20.0  # libre = distancia > stop_cm + 20 (45 cm con stop_cm 25)
CLEAR_READINGS = 2  # lecturas libres seguidas para darlo por rebasado
EXIT_MAX_S = EXIT_RANGE_S[1]  # tope de la SALIDA alargada (3 s): después sigue como antes
ALL_LINE_READINGS = 2
AVOID_BLOCKED = "AVOID_BLOCKED"
AVOID_LINE_NOT_FOUND = "AVOID_LINE_NOT_FOUND"
AVOID_DONE_REASON = "AVOID_DONE"


class AvoidPhase(str, Enum):
    ATRAS = "ATRAS"
    SALIDA = "SALIDA"
    PARALELO = "PARALELO"
    VUELTA = "VUELTA"


@dataclass(frozen=True)
class AvoidConfig:
    side: str = SIDE_LEFT
    steer_deg: float = DEFAULT_STEER_DEG
    exit_s: float = DEFAULT_TIMES_S[0]
    parallel_s: float = DEFAULT_TIMES_S[1]
    return_max_s: float = DEFAULT_TIMES_S[2]
    backup_s: float = DEFAULT_BACKUP_S

    def __post_init__(self) -> None:
        if self.side not in SIDES:
            raise ValueError(f"side debe ser {SIDE_LEFT} o {SIDE_RIGHT}")
        for name, value, (low, high) in (("steer_deg", self.steer_deg, STEER_RANGE_DEG),
                                         ("exit_s", self.exit_s, EXIT_RANGE_S),
                                         ("parallel_s", self.parallel_s, PARALLEL_RANGE_S),
                                         ("return_max_s", self.return_max_s, RETURN_RANGE_S),
                                         ("backup_s", self.backup_s, BACKUP_RANGE_S)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value) \
                    or not low <= value <= high:
                raise ValueError(f"{name} debe estar entre {low:g} y {high:g}")
        if self.exit_s + self.parallel_s + self.return_max_s > MAX_TOTAL_S:
            raise ValueError(f"SALIDA+PARALELO+VUELTA no puede superar {MAX_TOTAL_S:g} s")

    @property
    def sign(self) -> float:
        """-1 = izquierda (steer negativo), +1 = derecha."""
        return -1.0 if self.side == SIDE_LEFT else 1.0


class AvoidManeuverPolicy:
    def __init__(self, config: AvoidConfig, *, stop_cm: float, avoid_speed: float,
                 classify_gray: Callable[[GrayReadings | None], tuple[str, str, str] | None]) -> None:
        if not isinstance(config, AvoidConfig):
            raise ValueError("config debe ser AvoidConfig")
        if not callable(classify_gray):
            raise ValueError("classify_gray debe ser invocable")
        if isinstance(stop_cm, bool) or not isinstance(stop_cm, (int, float)) or not isfinite(stop_cm) or stop_cm <= 0:
            raise ValueError("stop_cm debe ser positivo y finito")
        if (isinstance(avoid_speed, bool) or not isinstance(avoid_speed, (int, float))
                or not isfinite(avoid_speed) or avoid_speed < MIN_SPEED):
            raise ValueError(f"avoid_speed debe ser >= {MIN_SPEED}")
        self._config = config
        self._stop_cm = float(stop_cm)
        self._classify = classify_gray
        self._speed = max(AVOID_MIN_POWER, min(float(avoid_speed), MAX_AVOID_SPEED))
        self._t0: float | None = None
        self._entry_readings: list[float] = []
        self._invalid_since_s: float | None = None
        self._line_streak = 0
        self._all_line_streak = 0
        self._blocked: str | None = None
        self._clear_streak = 0
        self._clear_at_s: float | None = None
        self._exit_end_s: float | None = None
        self._backup_end_s: float | None = None
        self._backing: bool | None = None  # se decide con la primera lectura
        self.finished = False
        self.maneuver_phase = AvoidPhase.SALIDA.value
        self.speed_reason = "PARADO"

    @property
    def speed(self) -> float:
        return self._speed

    @property
    def side(self) -> str:
        return self._config.side

    def classify_gray(self, gray: GrayReadings | None) -> tuple[str, str, str] | None:
        return self._classify(gray)

    # --- interfaz de política ------------------------------------------------
    def step(self, distance_cm: float | None, now_s: float, gray: GrayReadings | None = None) -> DriveCommand:
        command = self._step(distance_cm, now_s, gray)
        self.speed_reason = "PARADO" if command.speed <= 0 else "CRUCERO"
        return command

    def _step(self, distance_cm: float | None, now_s: float, gray: GrayReadings | None) -> DriveCommand:
        if self._blocked is not None:
            return self._stop(MotionState.BLOCKED, self._blocked)
        if self.finished:
            return self._stop(MotionState.HOLD, AVOID_DONE_REASON)
        if isinstance(now_s, bool) or not isinstance(now_s, (int, float)) or not isfinite(now_s):
            return self._block(AVOID_BLOCKED)
        if self._t0 is None:
            self._t0 = float(now_s)
        elapsed = float(now_s) - self._t0
        classes = self._classify(gray)
        if self._all_line(classes):
            return self._block(ALL_LINE_REASON)
        if self._backup_end_s is None:
            if self._backing is None:
                self._backing = self._closer_than(distance_cm, self._stop_cm - BACKUP_MARGIN_CM)
            if self._backing and elapsed < self._config.backup_s and self._closer_than(distance_cm, self._stop_cm):
                self.maneuver_phase = AvoidPhase.ATRAS.value
                return DriveCommand(self._speed, 0.0, MotionState.CRUISE, f"AVOID_{AvoidPhase.ATRAS.value}",
                                    reverse=True)
            self._backup_end_s = elapsed
        elapsed -= self._backup_end_s  # el resto de la maniobra, igual que antes, cuenta desde aquí
        self._update_clear(distance_cm, elapsed)
        phase = self._phase(elapsed)
        if self._obstacle_too_close(distance_cm, elapsed, phase):
            return self._block(AVOID_BLOCKED)
        if phase is None or elapsed > MAX_TOTAL_S:
            return self._block(AVOID_LINE_NOT_FOUND)
        self.maneuver_phase = phase.value
        if phase is AvoidPhase.VUELTA and self._line_found(classes):
            self.finished = True
            return self._stop(MotionState.HOLD, AVOID_DONE_REASON)
        steer = {AvoidPhase.SALIDA: self._config.sign * self._config.steer_deg,
                 AvoidPhase.PARALELO: 0.0,
                 AvoidPhase.VUELTA: -self._config.sign * self._config.steer_deg}[phase]
        return DriveCommand(self._speed, steer, MotionState.CRUISE, f"AVOID_{phase.value}")

    def _phase(self, elapsed: float) -> AvoidPhase | None:
        config = self._config
        if self._exit_end_s is None:
            if elapsed < config.exit_s:
                return AvoidPhase.SALIDA
            cap = max(config.exit_s, EXIT_MAX_S)
            if self._clear_at_s is not None:  # ya no lo ve: la SALIDA acaba al cumplirse exit_s o al verlo libre
                self._exit_end_s = max(config.exit_s, self._clear_at_s)
            elif elapsed < cap:
                return AvoidPhase.SALIDA  # aún lo tiene delante: sigue girando
            else:
                self._exit_end_s = cap  # tope: sigue como antes (las guardas de distancia siguen activas)
        since_exit = elapsed - self._exit_end_s
        if since_exit < config.parallel_s:
            return AvoidPhase.PARALELO
        if since_exit < config.parallel_s + config.return_max_s:
            return AvoidPhase.VUELTA
        return None  # VUELTA agotada sin línea

    @staticmethod
    def _closer_than(distance_cm: float | None, limit_cm: float) -> bool:
        """Lectura válida por debajo de ``limit_cm`` (sin eco o inválida = lejos)."""
        valid = (isinstance(distance_cm, (int, float)) and not isinstance(distance_cm, bool)
                 and isfinite(distance_cm) and distance_cm > 0)
        return valid and float(distance_cm) < limit_cm

    def _update_clear(self, distance_cm: float | None, elapsed: float) -> None:
        """Cuenta lecturas seguidas sin el obstáculo delante (solo importa durante la SALIDA)."""
        if self._exit_end_s is not None:
            return
        clear = (isinstance(distance_cm, (int, float)) and not isinstance(distance_cm, bool)
                 and isfinite(distance_cm) and distance_cm > self._stop_cm + CLEAR_MARGIN_CM)
        if not clear:
            self._clear_streak = 0  # una vez visto libre, se mantiene: como mucho, la maniobra de siempre
            return
        self._clear_streak += 1
        if self._clear_streak >= CLEAR_READINGS and self._clear_at_s is None:
            self._clear_at_s = elapsed

    # --- guardas -------------------------------------------------------------
    def _obstacle_too_close(self, distance_cm: float | None, elapsed: float, phase: AvoidPhase | None) -> bool:
        valid = (isinstance(distance_cm, (int, float)) and not isinstance(distance_cm, bool)
                 and isfinite(distance_cm) and distance_cm > 0)
        if not valid:
            if self._invalid_since_s is None:
                self._invalid_since_s = elapsed
            return elapsed - self._invalid_since_s > INVALID_MAX_S
        self._invalid_since_s = None
        distance = float(distance_cm)
        if len(self._entry_readings) < ENTRY_READINGS:
            self._entry_readings.append(distance)
        entry = min(median(self._entry_readings), self._stop_cm)  # nunca por encima de stop_cm
        if phase is AvoidPhase.SALIDA:
            # Solo en la SALIDA se tolera acercarse un poco (el arco avanza ~6 cm/s), con suelo absoluto.
            return distance < max(entry - ENTRY_MARGIN_CM, MIN_ABSOLUTE_CM)
        return distance < self._stop_cm  # PARALELO y VUELTA: sin margen

    def _all_line(self, classes: tuple[str, str, str] | None) -> bool:
        if classes is not None and all(item == "LINE" for item in classes):
            self._all_line_streak += 1
        else:
            self._all_line_streak = 0
        return self._all_line_streak >= ALL_LINE_READINGS

    def _line_found(self, classes: tuple[str, str, str] | None) -> bool:
        if classes is not None and any(item == "LINE" for item in classes):
            self._line_streak += 1
        else:
            self._line_streak = 0
        return self._line_streak >= LINE_CONFIRM_READINGS

    def _block(self, reason: str) -> DriveCommand:
        self._blocked = reason
        return self._stop(MotionState.BLOCKED, reason)

    @staticmethod
    def _stop(state: MotionState, reason: str) -> DriveCommand:
        return DriveCommand(0.0, 0.0, state, reason)
