"""Política pura de seguimiento de línea con tres sensores de escala de grises.

No lee sensores ni mueve motores: recibe las tres lecturas ADC (izquierdo,
central, derecho) y la hora, y devuelve una orden ``LineCommand``. Convenciones
iguales a ``autonomy``/``steering_backend``: dirección positiva = derecha,
limitada a ±``MAX_STEER_DEG``; sin marcha atrás (``speed_factor`` en 0..1, el
ejecutor lo multiplica por la velocidad de crucero).

Modelo:

1. Cada lectura se normaliza a "posición sobre la línea" 0..1 con la
   calibración y la polaridad DE ESE CANAL (un canal invertido funciona igual).
2. Error lateral = media ponderada por esa posición de los pesos
   izquierda=-1, centro=0, derecha=+1 (error<0: la línea queda a la izquierda).
3. Dirección = kp*error + kd*d(error)/dt (derivada filtrada), saturada a
   ±``max_steer_deg``. Positivo = derecha: línea a la derecha -> gira a la derecha.
4. ``speed_factor`` baja linealmente de 1.0 (recto) a ``min_speed_factor`` (0.7)
   según |dirección|/máximo.

Estados (``LineState``):

- ``FOLLOWING``: al menos un sensor ve la LÍNEA (un canal en MARCA nunca cuenta como
  línea: se toma como suelo; revisión del 10 dic, una mancha clara de la moqueta en
  un lateral hacía girar al robot en círculos sin llegar a ``LINE_LOST``).
- ``LINE_LOST``: ningún sensor la ve. Mantiene la última dirección como mucho
  ``max_lost_s``; pasado ese tiempo para y se ENCLAVA (no busca girando). Solo
  ``reset()`` lo libera.
- ``STATION``: llegada a la bahía, enclavada (``reset()`` para rearmar). Se
  decide con ``station_mode``:
  ``MARK`` (por defecto) los tres sensores ven la MARCA calibrada, o dos y el tercero
  no parece suelo (el papel sobre la cinta oscurece el central), durante
  ``station_confirm_s`` (recto y despacio mientras tanto); exige calibración con
  ``--con-marca``. MARCA exige alejarse del suelo >= 2·s_suelo (ver ``classify``).
  ``CROSS``: los tres ven línea (cruce perpendicular) durante
  ``station_confirm_s``; sirve si la bahía se marca con una banda transversal,
  pero una línea muy ancha o un cruce intermedio también lo dispararían.
  En CROSS la bahía solo cuenta tras ver alguna lectura válida que NO sea «tres en
  línea» (``cross_armed``): si el robot arranca encima de la banda no la da por
  alcanzada al salir. Mientras no está armado sigue activo el tope ``ALL_LINE_TIMEOUT``.
  ``OFF``: nunca se declara estación.
- ``SENSOR_INVALID``: lectura ausente, no finita, fuera de 0..4095 o tiempo que
  retrocede -> parada inmediata (recupera cuando vuelven lecturas válidas).

Cualquier duda -> ``speed_factor`` 0 con una razón explícita.

AVISO: ``kp`` y ``kd`` por defecto se ajustaron en una simulación cinemática
sencilla (tests/test_line_follow.py). En el robot hay que reajustarlos: dependen
de la velocidad real, el retardo de la dirección, la altura de los sensores y el
ancho de la línea.

Barrido del 29 nov 2026 (tools/ajustar_linea_sim.py: kp 12-34, kd 0-3, velocidad
0,20-0,30; curvas de radio 40/60/100 cm, pistas de 2-2,5 m, con y sin ruido, salida
centrada o desviada): kp>=22 llega a la bahía en el 100 % de las pistas y kp=12 falla
en ~2/3; kp=34 baja el error medio solo un ~22 % (0,29 frente a 0,37 cm) a costa de
saturar la dirección, y kd apenas influye. Mejora insuficiente: se conservan
kp=22 y kd=1,5. Pendiente de validar en pista real.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from math import isfinite

from robotica.autonomy import MAX_STEER_DEG
from robotica.grayscale_calibration import (
    ADC_MAX,
    SURFACE_FLOOR,
    SURFACE_LINE,
    SURFACE_MARK,
    GrayscaleCalibration,
)

_WEIGHTS = (-1.0, 0.0, 1.0)
_MAX_DERIVATIVE_DT_S = 0.5  # huecos mayores: no se deriva
GATE_STUCK_REASON = "STATION_GATE_STUCK"
GATE_BLIND_REASON = "STATION_GATE_BLIND"  # recto «a ciegas»: tres MARK con la compuerta cerrada
EARLY_STATION_REASON = "EARLY_STATION_MARK"
DEFAULT_MAX_MARK_S = 1.5
ALL_LINE_REASON = "ALL_LINE_TIMEOUT"
DEFAULT_MAX_ALL_LINE_S = 2.0
MAX_ALL_LINE_LIMIT_S = 10.0
MAX_MARK_S_LIMIT = 10.0
STATION_GAP_S = 0.25  # lecturas inválidas toleradas sin reiniciar la confirmación de la bahía


class LineState(str, Enum):
    FOLLOWING = "FOLLOWING"
    LINE_LOST = "LINE_LOST"
    STATION = "STATION"
    SENSOR_INVALID = "SENSOR_INVALID"


class StationMode(str, Enum):
    MARK = "MARK"
    CROSS = "CROSS"
    OFF = "OFF"


LOST_SWEEP_REASON = "LINE_LOST_SWEEP"
SWEEP_OTHER_SIDE_FROM = 0.45  # fracción de max_lost_s: primero el lado de la última línea
SWEEP_BACK_FROM = 0.85  # y al final otra vez hacia ese lado


GUIDE_NEAR_FRACTION = 0.25  # central y lateral en negro: corrección pequeña
GUIDE_SIDE_START = 0.5  # solo lateral: empieza a medio giro...
GUIDE_RAMP_S = 0.4  # ...y llega a tope si sigue fuera este tiempo (curva)


@dataclass(frozen=True)
class LineFollowConfig:
    """Parámetros del seguimiento (todos validados).

    kp_deg: grados de dirección por unidad de error (error en [-1, 1]).
    kd_deg_s: grados por (unidad de error / s). 0 desactiva la derivada.
    d_filter: factor del filtro de la derivada (1 = sin filtrar).
    max_steer_deg: saturación de la dirección (<= 25).
    min_speed_factor: factor de velocidad con la dirección al máximo (0.7..1).
    lost_speed_factor: factor mientras se tolera la línea perdida.
    max_lost_s: tiempo máximo manteniendo la última dirección sin línea.
    station_mode / station_confirm_s: ver el docstring del módulo.
    """

    kp_deg: float = 22.0
    kd_deg_s: float = 1.5
    d_filter: float = 0.5
    max_steer_deg: float = MAX_STEER_DEG
    min_speed_factor: float = 0.7
    lost_speed_factor: float = 0.7
    max_lost_s: float = 0.5
    station_mode: StationMode = StationMode.MARK
    station_confirm_s: float = 0.3
    # Tope de los tres canales en LÍNEA seguidos (salvo CROSS). Robot levantado, sombra o
    # moqueta oscura dan 3×LÍNEA: error 0 y recto a ciegas. Pasado el tope, LINE_LOST enclavado.
    max_all_line_s: float = DEFAULT_MAX_ALL_LINE_S
    # Curvas cerradas: si la línea se pierde con |error| >= curve_lock_error (salió por un lateral),
    # gira a tope hacia ese lado mientras dura max_lost_s en vez de mantener el último giro.
    # 0 = desactivado (comportamiento anterior).
    curve_lock_error: float = 0.0
    # Barrido al perder la línea: en vez de mantener un giro fijo, mientras dura max_lost_s y avanzando
    # despacio gira primero hacia el lado en que se vio el negro por última vez y luego hacia el otro;
    # en cuanto un gris ve negro se vuelve al seguimiento normal. False = comportamiento anterior.
    lost_sweep: bool = False
    # Guía de clase (robot.py, 16-dic): central en línea -> recto; si no, el lateral que la ve -> giro fijo
    # a tope hacia él (GIRO = max_steer_deg) a velocidad constante. Sin PD.
    guide_steer: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.station_mode, StationMode):
            raise ValueError("station_mode debe ser StationMode")
        if not _in_range(self.kp_deg, 0.0, 100.0, low_open=True):
            raise ValueError("kp_deg debe estar en (0, 100]")
        if not _in_range(self.kd_deg_s, 0.0, 20.0):
            raise ValueError("kd_deg_s debe estar en [0, 20]")
        if not _in_range(self.d_filter, 0.0, 1.0, low_open=True):
            raise ValueError("d_filter debe estar en (0, 1]")
        if not _in_range(self.max_steer_deg, 0.0, MAX_STEER_DEG, low_open=True):
            raise ValueError(f"max_steer_deg debe estar en (0, {MAX_STEER_DEG:g}]")
        for name in ("min_speed_factor", "lost_speed_factor"):
            if not _in_range(getattr(self, name), 0.0, 1.0, low_open=True):
                raise ValueError(f"{name} debe estar en (0, 1]")
        if not _in_range(self.max_lost_s, 0.0, 1.0, low_open=True):
            raise ValueError("max_lost_s debe estar en (0, 1]")
        if not _in_range(self.station_confirm_s, 0.0, 5.0, low_open=True):
            raise ValueError("station_confirm_s debe estar en (0, 5]")
        if not isinstance(self.guide_steer, bool):
            raise ValueError("guide_steer debe ser booleano")
        if not isinstance(self.lost_sweep, bool):
            raise ValueError("lost_sweep debe ser booleano")
        if not _in_range(self.curve_lock_error, 0.0, 1.0):
            raise ValueError("curve_lock_error debe estar en [0, 1]")
        if not _in_range(self.max_all_line_s, 0.0, MAX_ALL_LINE_LIMIT_S, low_open=True):
            raise ValueError(f"max_all_line_s debe estar en (0, {MAX_ALL_LINE_LIMIT_S:g}]")


@dataclass(frozen=True)
class LineCommand:
    steer_deg: float  # positivo = derecha
    speed_factor: float  # 0 = parado; nunca negativo
    state: LineState
    reason: str
    error: float | None = None  # error lateral -1..1 (diagnóstico)


class LineFollowPolicy:
    """Máquina de estados determinista; el tiempo lo aporta quien llama."""

    def __init__(self, calibration: GrayscaleCalibration, config: LineFollowConfig | None = None) -> None:
        if not isinstance(calibration, GrayscaleCalibration):
            raise ValueError("calibration debe ser GrayscaleCalibration")
        config = config if config is not None else LineFollowConfig()
        if not isinstance(config, LineFollowConfig):
            raise ValueError("config debe ser LineFollowConfig")
        calibration.require_valid()
        if config.station_mode is StationMode.MARK and not calibration.has_mark:
            raise ValueError("station_mode=MARK exige calibrar la marca (--con-marca); "
                             "usa CROSS u OFF si no hay marca")
        self._cal = calibration
        self._config = config
        # Compuerta de estación (leave_station): sobrevive a reset() y _soft_reset().
        self._gate_closed = False
        self._gate_min_gap_s = 0.0
        self._gate_clear_s = 0.0
        self._gate_started_s: float | None = None
        self._gate_clear_since_s: float | None = None
        self._gate_max_mark_s = DEFAULT_MAX_MARK_S
        self._gate_mark_since_s: float | None = None
        # CROSS: la banda solo cuenta tras ver algo que no sea «tres en LÍNEA» (sobrevive a reset()).
        self._cross_armed = False
        self.reset()

    @property
    def config(self) -> LineFollowConfig:
        return self._config

    @property
    def cross_armed(self) -> bool:
        """CROSS: True tras la primera lectura válida que no es «tres en LÍNEA»."""
        return self._cross_armed

    def reset(self) -> None:
        """Rearma la política (libera STATION y la parada por línea perdida)."""
        self._latched: LineCommand | None = None
        self._last_time_s: float | None = None
        self._soft_reset()

    def resume_after_hold(self) -> None:
        """Como reset(), pero conserva el último giro y error: tras una parada breve (modo «a pasos»),
        si la línea se sale del sensor se sigue girando hacia su lado en vez de ir recto y salirse de la curva."""
        steer, error = self._last_steer, self._last_error
        self.reset()
        self._last_steer, self._last_error = steer, error

    def _soft_reset(self, keep_station: bool = False) -> None:
        self._prev_error: float | None = None
        self._deriv = 0.0
        if not keep_station:
            # Una lectura inválida suelta (keep_station) conserva el lado por el que se iba la línea: si no,
            # la maniobra de curva (curve_lock_error) se desactiva con un solo fallo de los grises.
            self._last_steer = 0.0
            self._last_error = 0.0
        self._lost_since_s: float | None = None
        self._guide_side_since_s: float | None = None
        self._blind_extra_s = 0.0
        if not keep_station:
            # Una lectura inválida suelta (keep_station) no reinicia el tope de 3×LÍNEA: si no,
            # lecturas inválidas intercaladas con el robot levantado lo dejarían sin efecto.
            self._all_line_since_s: float | None = None
            self._station_since_s: float | None = None
            self._station_invalid_s: float | None = None
            self._station_started_early = False
        self._gate_clear_since_s = None  # una lectura inválida rompe la continuidad
        self._gate_mark_since_s = None

    def leave_station(self, min_gap_s: float, clear_s: float = 0.3,
                      max_mark_s: float = DEFAULT_MAX_MARK_S) -> None:
        """Cierra la compuerta de estación para salir de la bahía actual.

        Cerrada: no se evalúa la estación y los canales MARK cuentan como línea
        centrada (recto). Se abre cuando al menos un canal no-MARK se ve ``clear_s``
        seguidos Y han pasado ``min_gap_s`` desde el primer ``step`` tras cerrarla.
        Con la compuerta cerrada y los tres canales en MARK más de ``max_mark_s`` seguidos
        el robot iría recto a ciegas: se enclava ``LINE_LOST`` con motivo ``STATION_GATE_STUCK``
        (mientras tanto el motivo es ``STATION_GATE_BLIND`` para que quien llama lo cuente
        como tiempo sin línea). Sobrevive a ``reset()``; sin llamarla, el comportamiento no cambia.
        """
        if not _in_range(min_gap_s, 0.0, 60.0):
            raise ValueError("min_gap_s debe estar en [0, 60]")
        if not _in_range(clear_s, 0.0, 5.0, low_open=True):
            raise ValueError("clear_s debe estar en (0, 5]")
        if not _in_range(max_mark_s, 0.0, MAX_MARK_S_LIMIT, low_open=True):
            raise ValueError(f"max_mark_s debe estar en (0, {MAX_MARK_S_LIMIT:g}]")
        self._gate_max_mark_s = float(max_mark_s)
        self._gate_mark_since_s = None
        self._gate_closed = True
        self._gate_min_gap_s = float(min_gap_s)
        self._gate_clear_s = float(clear_s)
        self._gate_started_s = None
        self._gate_clear_since_s = None

    @property
    def station_gate_closed(self) -> bool:
        return self._gate_closed

    def _update_gate(self, classes: tuple[str, ...], now_s: float) -> None:
        if self._gate_started_s is None or now_s < self._gate_started_s:
            self._gate_started_s = now_s
        if all(k == SURFACE_MARK for k in classes):
            self._gate_clear_since_s = None
            self._note_gate_mark(now_s)
            return
        self._gate_mark_since_s = None
        if self._gate_clear_since_s is None or now_s < self._gate_clear_since_s:
            self._gate_clear_since_s = now_s
        if (now_s - self._gate_clear_since_s >= self._gate_clear_s
                and now_s - self._gate_started_s >= self._gate_min_gap_s):
            self._gate_closed = False
            self._gate_started_s = self._gate_clear_since_s = None

    def _note_gate_mark(self, now_s: float) -> None:
        if self._gate_mark_since_s is None or now_s < self._gate_mark_since_s:
            self._gate_mark_since_s = now_s
        if now_s - self._gate_mark_since_s > self._gate_max_mark_s:
            self._latched = _stop(LineState.LINE_LOST, GATE_STUCK_REASON)

    @property
    def state(self) -> LineState | None:
        return self._latched.state if self._latched else None

    def step(self, left: object, center: object, right: object, now_s: float, *,
             station_allowed: bool = True) -> LineCommand:
        if not _is_number(now_s) or (self._last_time_s is not None and now_s < self._last_time_s):
            self._soft_reset()
            return _stop(LineState.SENSOR_INVALID, "TIME_INVALID")
        dt = None if self._last_time_s is None else now_s - self._last_time_s
        self._last_time_s = now_s
        if self._latched is not None:
            return self._latched
        raw = (left, center, right)
        if not all(_is_number(v) and 0.0 <= v <= ADC_MAX for v in raw):
            # La confirmación de bahía sobrevive a una lectura inválida suelta (ver _confirm_station).
            if self._station_since_s is not None and self._station_invalid_s is None:
                self._station_invalid_s = now_s
            self._soft_reset(keep_station=True)
            return _stop(LineState.SENSOR_INVALID, "SENSOR_READING_INVALID")
        values = tuple(float(v) for v in raw)  # type: ignore[arg-type]
        classes = tuple(c.classify(v, self._uses_mark()) for c, v in zip(self._cal.channels, values))
        if not all(k == SURFACE_LINE for k in classes):
            self._cross_armed = True
        if self._gate_closed:
            self._update_gate(classes, now_s)
            if self._latched is not None:
                return self._latched
        if self._all_line_too_long(classes, now_s):
            return self._latched  # type: ignore[return-value]
        if self._gate_closed:
            return self._gate_step(classes, values, now_s, dt)
        if self._is_station_candidate(classes, values):
            return self._confirm_station(now_s, station_allowed)
        self._station_since_s = self._station_invalid_s = None
        if SURFACE_LINE not in classes:
            # Ningún canal ve la LÍNEA: la marca (o una mancha clara) nunca cuenta como línea.
            return self._lost(now_s)
        self._lost_since_s = None
        self._blind_extra_s = 0.0
        if self._config.guide_steer:
            return self._guide_follow(classes, now_s)
        positions = tuple(0.0 if k == SURFACE_MARK else c.position(v)
                          for c, v, k in zip(self._cal.channels, values, classes))
        return self._follow(positions, dt)

    def _gate_step(self, classes: tuple[str, ...], values: tuple[float, ...], now_s: float,
                   dt: float | None) -> LineCommand:
        """Compuerta cerrada (salida de la bahía): sin estación y MARK cuenta como línea centrada."""
        self._station_since_s = self._station_invalid_s = None
        if all(k == SURFACE_FLOOR for k in classes):
            return self._lost(now_s)
        self._lost_since_s = None
        self._blind_extra_s = 0.0
        positions = tuple(1.0 if k == SURFACE_MARK else c.position(v)
                          for c, v, k in zip(self._cal.channels, values, classes))
        return self._follow(positions, dt, all(k == SURFACE_MARK for k in classes))

    def _all_line_too_long(self, classes: tuple[str, ...], now_s: float) -> bool:
        """Tres canales en LÍNEA más de ``max_all_line_s`` (en CROSS solo antes de armarse): enclava LINE_LOST."""
        cross_armed = self._config.station_mode is StationMode.CROSS and self._cross_armed
        if cross_armed or not all(k == SURFACE_LINE for k in classes):
            self._all_line_since_s = None
            return False
        if self._all_line_since_s is None:
            self._all_line_since_s = now_s
        if now_s - self._all_line_since_s > self._config.max_all_line_s:
            self._latched = _stop(LineState.LINE_LOST, ALL_LINE_REASON)
            return True
        return False

    def _uses_mark(self) -> bool:
        return self._config.station_mode is StationMode.MARK

    def _is_station_candidate(self, classes: tuple[str, ...], values: tuple[float, ...]) -> bool:
        """Lecturas compatibles con la bahía (sin mirar el tiempo).

        MARK: los tres en MARCA, o dos en MARCA y el tercero SIN parecer suelo: en LÍNEA
        o más oscuro que el suelo >= k·s_suelo (el papel sobre la cinta oscurece el
        central: ~600 medido). Dos en MARCA y uno en suelo NO es bahía: dos manchas
        claras de moqueta podrían dar eso con la línea perdida (y entonces se para).
        CROSS: los tres en LÍNEA, y solo con ``cross_armed``. OFF: nunca.
        """
        mode = self._config.station_mode
        if mode is StationMode.OFF:
            return False
        if mode is StationMode.CROSS:
            return self._cross_armed and all(k == SURFACE_LINE for k in classes)
        others = [(c, v, k) for c, v, k in zip(self._cal.channels, values, classes) if k != SURFACE_MARK]
        if not others:
            return True
        if len(others) != 1:
            return False
        channel, value, surface = others[0]
        return surface == SURFACE_LINE or channel.beyond_floor_toward_line(value)

    def _confirm_station(self, now_s: float, station_allowed: bool = True) -> LineCommand:
        """Confirmación de la bahía: recto y despacio; STATION tras ``station_confirm_s``.

        Una lectura inválida suelta (robot parado ese ciclo) no reinicia la confirmación;
        lecturas inválidas durante más de ``STATION_GAP_S`` sí (no se sabe qué hubo debajo).
        Cualquier lectura válida que no sea de bahía la reinicia siempre. En MARK el
        tiempo cuenta como «sin línea»: el avance a ciegas total queda acotado a
        ``max_lost_s + station_confirm_s`` aunque la confirmación se rompa y rehaga.
        """
        config = self._config
        invalid_since, self._station_invalid_s = self._station_invalid_s, None
        if self._station_since_s is None or (invalid_since is not None and now_s - invalid_since > STATION_GAP_S):
            self._station_since_s = now_s
            self._station_started_early = not station_allowed
        # Tolerancia de 1 µs: con ciclos de 0,1 s, 0,6-0,5 da 0,0999…; sin ella una banda estrecha
        # necesitaría una lectura más (ver --bahia-confirmacion-s).
        if now_s - self._station_since_s >= config.station_confirm_s - _TIME_EPS_S:
            self._latched = (_stop(LineState.LINE_LOST, EARLY_STATION_REASON) if self._station_started_early
                             else _stop(LineState.STATION, f"STATION_REACHED_{config.station_mode.value}"))
            return self._latched
        self._prev_error = None
        if config.station_mode is StationMode.CROSS:
            self._lost_since_s = None  # los tres ven línea
        else:
            self._blind_extra_s = config.station_confirm_s
            if self._lost_since_s is None:
                self._lost_since_s = now_s
            if now_s - self._lost_since_s > config.max_lost_s + self._blind_extra_s:
                self._latched = _stop(LineState.LINE_LOST, "LINE_LOST_TIMEOUT")
                return self._latched
        return LineCommand(0.0, config.min_speed_factor, LineState.FOLLOWING, "STATION_CONFIRMING")

    def _lost(self, now_s: float) -> LineCommand:
        config = self._config
        self._prev_error = None
        if self._lost_since_s is None:
            self._lost_since_s = now_s
        if now_s - self._lost_since_s > config.max_lost_s + self._blind_extra_s:
            self._latched = _stop(LineState.LINE_LOST, "LINE_LOST_TIMEOUT")
            return self._latched
        if config.curve_lock_error > 0 and abs(self._last_error) >= config.curve_lock_error:
            # Salió por un lateral (curva): a tope hacia ese lado todo el tiempo, también con barrido.
            steer = config.max_steer_deg if self._last_error > 0 else -config.max_steer_deg
            return LineCommand(steer, config.lost_speed_factor, LineState.LINE_LOST, "LINE_LOST_CURVE_LOCK")
        if config.lost_sweep:
            return self._sweep((now_s - self._lost_since_s) / (config.max_lost_s + self._blind_extra_s))
        return LineCommand(self._last_steer, config.lost_speed_factor, LineState.LINE_LOST,
                           "LINE_LOST_HOLDING_STEER")

    def _guide_follow(self, classes: tuple[str, ...], now_s: float) -> LineCommand:
        """Como la guía (central -> recto; lateral -> gira hacia ese lado; positivo = derecha), pero sin
        dar el golpe de volante a tope en recta: central+lateral -> giro suave; solo lateral -> empieza a
        GUIDE_SIDE_START del giro y sube a tope si la línea sigue fuera GUIDE_RAMP_S (curva)."""
        left, center, right = (k == SURFACE_LINE for k in classes)
        side = -1.0 if left and not right else (1.0 if right and not left else 0.0)
        if center:
            self._guide_side_since_s = None
            error = side * GUIDE_NEAR_FRACTION
        elif side:
            if self._guide_side_since_s is None:
                self._guide_side_since_s = now_s
            ramp = min(1.0, max(0.0, now_s - self._guide_side_since_s) / GUIDE_RAMP_S)
            error = side * (GUIDE_SIDE_START + (1.0 - GUIDE_SIDE_START) * ramp)
        else:
            error = 0.0
        steer = error * self._config.max_steer_deg
        self._prev_error = None
        self._last_steer, self._last_error = steer, error
        return LineCommand(steer, 1.0, LineState.FOLLOWING, "LINE_TRACKED", error)

    def _sweep(self, progress: float) -> LineCommand:
        """Barrido ordenado: lado de la última línea, luego el contrario y vuelta al primero."""
        config = self._config
        last = self._last_error if self._last_error != 0 else self._last_steer
        side = -1.0 if last < 0 else 1.0
        if SWEEP_OTHER_SIDE_FROM <= progress < SWEEP_BACK_FROM:
            side = -side
        return LineCommand(side * config.max_steer_deg, config.lost_speed_factor, LineState.LINE_LOST,
                           LOST_SWEEP_REASON)

    def _follow(self, positions: tuple[float, ...], dt: float | None, blind: bool = False) -> LineCommand:
        config = self._config
        total = sum(positions)
        error = sum(w * p for w, p in zip(_WEIGHTS, positions)) / total
        if self._prev_error is not None and dt is not None and 0.0 < dt <= _MAX_DERIVATIVE_DT_S:
            raw_deriv = (error - self._prev_error) / dt
            self._deriv = config.d_filter * raw_deriv + (1.0 - config.d_filter) * self._deriv
        else:
            self._deriv = 0.0
        self._prev_error = error
        steer = config.kp_deg * error + config.kd_deg_s * self._deriv
        steer = max(-config.max_steer_deg, min(config.max_steer_deg, steer))
        self._last_steer = steer
        self._last_error = error
        factor = 1.0 - (1.0 - config.min_speed_factor) * abs(steer) / config.max_steer_deg
        reason = GATE_BLIND_REASON if blind else "LINE_TRACKED"
        return LineCommand(steer, factor, LineState.FOLLOWING, reason, error)


_TIME_EPS_S = 1e-6


def _stop(state: LineState, reason: str) -> LineCommand:
    return LineCommand(0.0, 0.0, state, reason)


def _is_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(value)


def _in_range(value: object, low: float, high: float, *, low_open: bool = False) -> bool:
    if not _is_number(value):
        return False
    return (value > low if low_open else value >= low) and value <= high
