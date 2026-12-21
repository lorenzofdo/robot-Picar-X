"""Misión corta de H3: INICIO desde el panel, conducción autónoma, parada e inspección.

Secuencia:
1. ``IDLE``: publica telemetría y espera un ``INICIO`` del panel. Solo lo acepta
   si el enlace del panel está vivo, la parada no está enclavada y, salvo que se
   desactive a propósito, el supervisor externo está listo.
2. ``ACTIVE``: en cada ciclo late hacia el supervisor, comprueba el árbitro de
   paradas y el enlace, lee el ultrasonido y aplica la orden de ``AutonomyPolicy``.
3. Al cumplirse el tiempo de recorrido se detiene, toma una foto y ejecuta la IA
   local con el robot parado. La decisión queda publicada; el robot sigue parado.
4. Cualquier parada (panel, enlace, Ctrl+C, supervisor, error) detiene motores,
   centra la dirección y deja ``SAFE_STOPPED``. Nada se reanuda solo.

5. Tras la inspección queda un estado final decidido por la IA local
   (``final_state``): ``BAHIA_LIMPIA`` si la decisión fue OK; ``INCIDENCIA_ABIERTA``
   si fue INCIDENCIA, que exige un reconocimiento (``ControlBus.post_ack`` o tecla A)
   antes de la ronda siguiente. El robot sigue siempre parado.
6. Con la API externa se hace una llamada por cada foto de la inspección, en serie
   (``api_reports``; ``api_state`` resume: AVAILABLE, PARTIAL o UNAVAILABLE). Si un
   envío falla por red (TIMEOUT, NETWORK_ERROR, HTTP_5xx) o límite de peticiones
   (HTTP_429), se reintenta en segundo plano con la misma petición
   (``api_state`` ``RETRYING``); nunca toca motores ni
   el estado de la misión.

Tiempos de parada: ``stop_applied_ms`` es el tiempo de SOFTWARE entre el enclavamiento
de la parada y la confirmación de la orden de velocidad 0; ``link_lost_age_s`` es la
antigüedad del latido al detectar la pérdida de enlace. Con ``link_timeout_s`` <= 1,0 s
(0,5 s por defecto) dan el «<= 2 s» del lado software; no es el tiempo físico de frenado del robot.

Todo el hardware llega inyectado (``MissionHooks``), así que se prueba sin robot.
Es control lógico: la parada que no depende de este proceso es el supervisor
externo y la física es el interruptor de la HAT.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from math import isfinite
from pathlib import Path
import threading
import time
from typing import Any

from robotica.autonomy import AutonomyConfig, AutonomyPolicy, DriveCommand, MotionState
from robotica.line_drive import HOLD_STEER_REASONS
from robotica.contracts import ObservationQuality, SensorObservation
from robotica.control_bus import ControlBus
from robotica.mission_commands import CommandsMixin
from robotica.mission_exam import EXAM_REASON, ExamMixin
from robotica.mission_views import ViewsMixin
from robotica.mission_extras import ExtrasMixin
from robotica.mission_floor import FloorConfig, FloorMixin
from robotica.mission_link_resume import (
    AVOID_FINISHED_OUTCOME, AVOID_REQUESTED_OUTCOME, MANUAL_PAUSE_OUTCOME, ContinuousMixin, LinkResumeMixin,
)
from robotica.mission_offline import link_events_for
from robotica.mission_patrol import PatrolMixin
from robotica.mission_report import api_error_kind, api_error_line
from robotica.mission_state import MissionIntent, MissionIntentOperation, SupervisedMissionState
from robotica.patrol import PatrolConfig
from robotica.sensor_timeout import SensorTimeout
from robotica.stop_arbiter import StopArbiter, StopSource
from robotica.mission_model import DEFAULT_MIN_CONFIDENCE
from robotica.mission_trace import line_sample, line_snapshot_fields, model_fields
from robotica.telemetry import ApiReportState, LocalDecision, build_telemetry

START_TTL = timedelta(seconds=5)
STOP_ATTEMPTS = 3
MAX_DISTANCE_AGE = timedelta(milliseconds=500)
# Con hueco ciego tolerado (modo línea, --max-ciego-s) la MISMA lectura repetida caduca antes:
# así el tiempo total sin distancia nueva queda en 0,3 s + max_blind_s (≈0,8 s), no 0,5 + 0,5.
MAX_DISTANCE_AGE_WITH_BLIND_S = 0.3
MAX_OBSTACLE_HOLD_LIMIT_S = 3600.0
STALL_MEDIAN_N = 3
STALL_GRACE_S = 1.0
STALL_MAX_GAP_S = 0.6  # un -1 suelto del ultrasonido (tolerado 0,5 s en línea) no borra la ventana
# Esperas de la política ante el obstáculo (AutonomyPolicy en ESPERAR): pausan drive_s.
OBSTACLE_HOLD_REASONS = frozenset({"OBSTACLE_STOP_DISTANCE", "WAITING_OBSTACLE_REMOVAL", "CONFIRMING_PATH_CLEAR"})
SENSOR_WARN_INTERVAL_S = 5.0  # repetición máxima del aviso de ultrasonido sin lectura
INSPECTION_PUBLISH_S = 0.5  # periodo de publicación al panel desde el hilo auxiliar de la inspección
LIGHT_CHECK_JOIN_S = 5.0  # espera máxima a la foto de prueba antes de inspeccionar (cámara libre)
RAMP_MIN_STATION_S = 10.0  # con modo rampa: tiempo mínimo ante «algo» antes de tomarlo por la bahía
LIGHT_CHECK_INTERVAL_S = 20.0  # se repite mientras se espera INICIO (la luz puede cambiar)
API_JOIN_MARGIN_S = 2.0
API_JOIN_MAX_S = 35.0
API_JOIN_POLL_S = 0.2
MAX_EVENTS = 12
MAX_EVENT_LOG = 5000  # historial completo para eventos.json (el panel solo ve los últimos MAX_EVENTS)
BATTERY_PERIOD_S = 2.0
# Batería 2S del PiCar-X (30-nov-2026): con el MCU de la HAT en reset se leyó 0,0 V y
# hubo lecturas sueltas de 6,8 V con ~7,4 V reales. Fuera de este rango la lectura se
# descarta (None) y el aviso solo cambia tras BATTERY_CONFIRM_READINGS lecturas seguidas.
BATTERY_MIN_PLAUSIBLE_V = 5.0
BATTERY_MAX_PLAUSIBLE_V = 9.0
BATTERY_CONFIRM_READINGS = 3
RETRYABLE_REASONS = ("TIMEOUT", "NETWORK_ERROR", "HTTP_429", "INVALID_RESPONSE")
MAX_INVALID_RETRIES = 2  # INVALID_RESPONSE se reintenta como mucho 2 veces más (no infinito)
CANCELLED_AT_EXIT = "CANCELLED_AT_EXIT"  # reintento cancelado al cerrar la misión (no es un fallo final)
STEER_REFRESH_S = 0.2  # la dirección se reenvía al menos cada tanto aunque no cambie
NO_ECHO_CLEAR_CM = 400.0  # distancia que se supone sin eco con --sin-eco-es-libre (fuera de todo umbral)
FINAL_CLEAN = "BAHIA_LIMPIA"
FINAL_OPEN = "INCIDENCIA_ABIERTA"
FINAL_REVIEWED = "INCIDENCIA_REVISADA"
FINAL_LABELS = {FINAL_CLEAN: "BAHÍA LIMPIA", FINAL_OPEN: "INCIDENCIA ABIERTA",
                FINAL_REVIEWED: "INCIDENCIA REVISADA"}


@dataclass(frozen=True)
class MissionConfig:
    drive_s: float
    tick_s: float = 0.1
    link_timeout_s: float = 0.5
    require_supervisor: bool = True
    # Modo LINEA: el recorrido termina al llegar a la bahía; drive_s es el máximo.
    require_station: bool = False
    # Modo ESPERAR: si el robot espera ante un obstáculo (dentro del umbral de
    # parada, con lectura válida) este tiempo seguido, se da por alcanzada la bahía.
    station_by_obstacle_s: float | None = None
    # Número de rondas; cada una exige su propio INICIO del panel.
    rounds: int = 1
    # Reintento del informe de la API: cada api_retry_s durante api_retry_window_s (0 = sin reintentos).
    api_retry_s: float = 15.0
    api_retry_window_s: float = 0.0
    # Umbral de batería baja: avisa en marcha (no para) y, confirmada (3 lecturas), rechaza el INICIO:
    # arrancar casi sin batería arriesga un reinicio de la Pi con la HAT manteniendo el último PWM.
    battery_low_v: float = 7.0
    reject_start_on_low_battery: bool = True
    # Modo rampa (ramp.RampConfig) o None; con él, la política por defecto es un RampAssist.
    ramp: Any = None
    # Patrulla de varias bahías (patrol.PatrolConfig) o None; drive_s pasa a ser el límite por tramo.
    patrol: PatrolConfig | None = None
    # Vigilancia del suelo (mission_floor.FloorConfig) o None: sin ella nada cambia.
    floor: FloorConfig | None = None
    # Con require_station: la espera ante el obstáculo NO consume drive_s (se pausa) y
    # tiene su propio tope acumulado por tramo; al agotarlo, parada OBSTACLE_HOLD_TIMEOUT.
    max_obstacle_hold_s: float = 120.0
    # Atasco (stall_detector): mandando avanzar, la distancia del ultrasonido (mediana de 3,
    # por debajo de stall_max_range_cm) no cambia stall_min_change_cm en stall_window_s
    # (tras 1 s de gracia al arrancar) => parada STALL_DETECTED. 0 = desactivado.
    stall_window_s: float = 0.0
    stall_min_change_cm: float = 3.0
    stall_max_range_cm: float = 150.0
    # Reanudaciones por ronda tras perder el enlace (mission_link_resume): 0 = como antes
    # (la pérdida de enlace termina la misión y enclava el supervisor).
    link_resume_max: int = 0
    # H4+: examen automático (foto + modelo + API) al esperar ante el obstáculo; sorteo permitido
    # (--sortear-obstaculos; la maniobra la aporta ``_avoid_obstacle``); muestreo de sensores en reposo
    # cada idle_sensors_s segundos para el panel (0 = no se leen sensores en reposo).
    obstacle_exam: bool = False
    # 16-dic: sin foto al parar ante el obstáculo (la mano delante no dispara cámara): solo pregunta SEGUIR/SORTEAR.
    obstacle_photo: bool = True
    # 16-dic: una foto (examen ENLACE) cada vez que se enclava la parada por enlace perdido.
    link_lost_photo: bool = False
    avoid_enabled: bool = False
    idle_sensors_s: float = 0.0
    # Modo línea (con read_grayscale): INICIO y REANUDAR se rechazan (NO_LINE_UNDER_ROBOT) si ningún canal ve LÍNEA.
    require_line_at_start: bool = True
    # Decisión del equipo (15-12-2026): con --sin-eco-es-libre una lectura del ultrasonido SIN eco
    # (calidad no válida) cuenta como vía libre a NO_ECHO_CLEAR_CM en vez de dejar el robot parado.
    # Una lectura válida cercana (mano, caja) sigue parando igual; un fallo/excepción o una lectura
    # caducada siguen parando. Riesgo aceptado: con el sensor suelto el robot no ve obstáculos.
    no_echo_is_clear: bool = False
    # Misión continua (--mision-continua): solo termina con TERMINAR o Ctrl+C; línea perdida, atasco, tope de tramo,
    # bahía, pérdida de enlace y PARADA dejan una pausa reanudable con CONTINUAR (ver mission_link_resume).
    continuous: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.continuous, bool):
            raise ValueError("continuous debe ser booleano")
        if self.continuous and self.patrol is not None:
            raise ValueError("la misión continua no admite patrulla")
        if not isinstance(self.no_echo_is_clear, bool):
            raise ValueError("no_echo_is_clear debe ser booleano")
        if not isinstance(self.obstacle_photo, bool) or not isinstance(self.link_lost_photo, bool):
            raise ValueError("obstacle_photo y link_lost_photo deben ser booleanos")
        if not isinstance(self.obstacle_exam, bool) or not isinstance(self.avoid_enabled, bool):
            raise ValueError("obstacle_exam y avoid_enabled deben ser booleanos")
        if not isinstance(self.require_line_at_start, bool):
            raise ValueError("require_line_at_start debe ser booleano")
        if not _finite(self.idle_sensors_s) or not 0 <= self.idle_sensors_s <= 10:
            raise ValueError("idle_sensors_s debe estar entre 0 (desactivado) y 10 s")
        if (isinstance(self.link_resume_max, bool) or not isinstance(self.link_resume_max, int)
                or not 0 <= self.link_resume_max <= 10):
            raise ValueError("link_resume_max debe ser un entero entre 0 y 10")
        if not _finite(self.stall_window_s) or not 0 <= self.stall_window_s <= 30:
            raise ValueError("stall_window_s debe estar entre 0 (desactivado) y 30 s")
        if not _finite(self.stall_min_change_cm) or not 0 < self.stall_min_change_cm <= 50:
            raise ValueError("stall_min_change_cm debe estar en (0, 50]")
        if not _finite(self.stall_max_range_cm) or not 10 <= self.stall_max_range_cm <= 400:
            raise ValueError("stall_max_range_cm debe estar entre 10 y 400")
        if not _finite(self.drive_s) or not 1 <= self.drive_s <= 3600:
            raise ValueError("drive_s debe estar entre 1 y 3600 s")
        if not _finite(self.tick_s) or not 0.02 <= self.tick_s <= 0.2:
            raise ValueError("tick_s debe estar entre 0,02 y 0,2 s")
        if not _finite(self.link_timeout_s) or not 0.3 <= self.link_timeout_s <= 1.0:
            raise ValueError("link_timeout_s debe estar entre 0,3 y 1,0 s")
        if self.station_by_obstacle_s is not None and (
                not _finite(self.station_by_obstacle_s) or not 1 <= self.station_by_obstacle_s <= 30):
            raise ValueError("station_by_obstacle_s debe estar entre 1 y 30 s")
        if self.ramp is not None:
            from robotica.ramp import RampConfig

            if not isinstance(self.ramp, RampConfig):
                raise ValueError("ramp debe ser RampConfig o None")
            if self.station_by_obstacle_s is not None and self.station_by_obstacle_s < RAMP_MIN_STATION_S:
                # Parado ante la rampa hay que dar tiempo a confirmarla antes de tomarla por la bahía.
                raise ValueError(f"con el modo rampa, station_by_obstacle_s debe ser >= {RAMP_MIN_STATION_S:g} s")
        if isinstance(self.rounds, bool) or not isinstance(self.rounds, int) or not 1 <= self.rounds <= 10:
            raise ValueError("rounds debe ser un entero entre 1 y 10")
        if not _finite(self.api_retry_s) or not 0.01 <= self.api_retry_s <= 120:
            raise ValueError("api_retry_s debe estar entre 0,01 y 120 s")
        if not _finite(self.api_retry_window_s) or not 0 <= self.api_retry_window_s <= 1800:
            raise ValueError("api_retry_window_s debe estar entre 0 y 1800 s")
        if not _finite(self.battery_low_v) or not 0 <= self.battery_low_v <= 30:
            raise ValueError("battery_low_v debe estar entre 0 y 30 V")
        if (isinstance(self.max_obstacle_hold_s, bool) or not _finite(self.max_obstacle_hold_s)
                or not 1 <= self.max_obstacle_hold_s <= MAX_OBSTACLE_HOLD_LIMIT_S):
            raise ValueError(f"max_obstacle_hold_s debe estar entre 1 y {MAX_OBSTACLE_HOLD_LIMIT_S:g} s")
        self._validate_patrol()
        if self.floor is not None and not isinstance(self.floor, FloorConfig):
            raise ValueError("floor debe ser FloorConfig o None")

    def _validate_patrol(self) -> None:
        if self.patrol is None:
            return
        if not isinstance(self.patrol, PatrolConfig):
            raise ValueError("patrol debe ser PatrolConfig o None")
        if not self.require_station:
            raise ValueError("la patrulla exige require_station=True")
        if self.station_by_obstacle_s is not None:
            raise ValueError("la patrulla no admite station_by_obstacle_s")


@dataclass
class MissionHooks:
    """Piezas de hardware y sistema; todas sustituibles en pruebas."""

    read_distance: Callable[[], SensorObservation]
    drive: Any  # drive_forward(speed), drive_backward(speed) opcional y stop()
    steering: Any  # set_steering(deg) y center()
    beat_control: Callable[[], bool] = lambda: True
    set_armed: Callable[[bool], None] = lambda armed: None
    supervisor_ready: Callable[[], tuple[bool, str]] = lambda: (True, "NOT_CHECKED")
    request_external_stop: Callable[..., bool] = lambda reason, confirmada=False: True
    # Modo LINEA: devuelve (izquierdo, central, derecho); None en un canal = lectura no válida.
    read_grayscale: Callable[[], tuple] | None = None
    capture_photo: Callable[[], Path | None] | None = None
    classify: Callable[[Path], Any] | None = None
    # Comprobación de luz con una foto de prueba (sin moverse): devuelve el texto del
    # aviso si está demasiado oscuro o None. Corre en segundo plano y solo avisa.
    check_light: Callable[[], str | None] | None = None
    # Posición estimada del robot para el mapa (track_map.Pose.to_dict()) o None.
    # Solo se muestra: nunca decide el movimiento.
    read_pose: Callable[[], dict | None] | None = None
    # Inspección en la bahía (station_inspection.inspect_station): nº de fotos con
    # votación conservadora, umbral, identificador y registro/informe opcionales.
    station_photos: int = 1
    min_confidence: float = DEFAULT_MIN_CONFIDENCE
    # Versión del modelo local (metadata.json) para el estado y el informe; solo informa.
    model_version: str | None = None
    station_id: str = "BAHIA-1"
    log_incident: Callable[..., Any] | None = None
    # Examen con varias vistas (--examen-vistas): servo de la cámara (set_pan/set_tilt) ya orientado, su pose base
    # (pan, tilt) y el clasificador SIN referencia de suelo para las poses distintas de FRENTE. Sin servo no hay opción.
    camera_servo: Any = None
    camera_base: tuple[float, float] | None = None
    classify_model: Callable[[Path], Any] | None = None
    views_api: str = "frente_y_sospechosa"
    prepare_report: Callable[..., Any] | None = None
    # Envío del informe a la API externa (en segundo plano, con el robot parado):
    # recibe la ExternalReportRequest y devuelve un objeto tipo ApiCallResult.
    send_report: Callable[[Any], Any] | None = None
    # Una llamada por intento: log_api(solicitud, resultado, now=, mission_id=, round_number=,
    # photo_index=, photo_name=, attempt=, sent_at=) (firma de ApiReportLog.record).
    log_api: Callable[..., Any] | None = None
    # Timeout del cliente de la API; acota la espera del informe antes de cerrar una ronda intermedia.
    api_timeout_s: float = 30.0
    # Tensión de la batería en voltios (None si no se puede leer). Solo informa.
    read_battery: Callable[[], float | None] = lambda: None
    # Vigilancia del suelo: FloorWatch (cámara en barrido) y CliffDetector (grises) o None.
    floor_watch: Any = None
    cliff: Any = None
    # Odometría estimada (OdometryTracker por duck-typing: update/reset/snapshot) o None.
    odometry: Any = None
    notify_watchdog: Callable[[], None] = lambda: None
    # Sonda de Internet (True = alcanzable); solo se usa con API configurada. Corre en un hilo, nunca en el bucle.
    probe_internet: Callable[[], bool] | None = None
    # Estado del supervisor para el panel: dict con armed/latched/latch_reason/rearm_pending o None.
    supervisor_state: Callable[[], dict | None] | None = None
    log: Callable[[str], None] = lambda message: None
    # Cada evento del historial (START_ACCEPTED, OBSTACLE_HOLD, STATION_REACHED...): voz de la misión.
    # Nunca debe bloquear; si lanza, se ignora.
    on_event: Callable[[str], None] = lambda event: None
    # Se llama UNA vez con el resultado (outcome) al entrar en reposo final (o tras un error interno): permite
    # escribir las evidencias ya, sin esperar al cierre. Si lanza, se ignora.
    on_mission_finished: Callable[[str], None] | None = None


@dataclass
class _Inspection:
    decision: LocalDecision = LocalDecision.UNKNOWN
    category: str | None = None  # p. ej. sin_residuo, plastico (informativa)
    confidence: float | None = None
    latency_ms: float | None = None
    reason: str | None = None
    photo: str | None = None
    photos: int = 0
    incident_logged: bool | None = None
    report_prepared: bool | None = None
    decided_at: str | None = None  # hora (ISO) de la decisión local, para el panel
    model_sha256: str | None = None  # SHA-256 del modelo local que decidió


@dataclass
class _Live:
    command: DriveCommand | None = None
    observation: SensorObservation | None = None
    last_valid_observation: SensorObservation | None = None  # para el informe externo
    drive_started: float | None = None
    drive_ended: float | None = None
    last_event: str = "WAITING_START"
    hold_since: float | None = None  # inicio de la espera continua ante el obstáculo
    station_hold_s: float | None = None
    station_by_obstacle: bool = False
    inspecting: bool = False
    motion_label: str | None = None  # última transición de movimiento anotada
    hold_was_obstacle: bool = False
    link_paused: bool = False  # parado por pérdida de enlace, esperando INICIO para reanudar
    link_resume_ready: bool = False  # el latido volvió y es estable: INICIO reanuda (enlace o pausa manual)
    paused: bool = False  # pausa manual del panel: motores a 0, esperando INICIO «reanudar-»
    final_state: str | None = None
    incident_ack_at: str | None = None
    stop_applied_ms: float | None = None
    link_lost_age_s: float | None = None
    ramp_offered: bool = False  # el panel puede pedir «ES UNA RAMPA: SUBIR»
    obstacle_hold_s: float = 0.0  # espera acumulada ante el obstáculo en el tramo (pausa drive_s)
    obstacle_hold_at: float | None = None  # instante del último ciclo en espera ante el obstáculo
    line: dict[str, Any] | None = None  # última muestra del modo línea (grises, estado, motivo)
    inspection: _Inspection = field(default_factory=_Inspection)


class MissionRunner(PatrolMixin, FloorMixin, LinkResumeMixin, ContinuousMixin, CommandsMixin, ExamMixin, ViewsMixin, ExtrasMixin):
    def __init__(
        self,
        *,
        config: MissionConfig,
        autonomy: AutonomyConfig,
        hooks: MissionHooks,
        bus: ControlBus,
        arbiter: StopArbiter,
        monotonic: Callable[[], float],
        wall_clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
        wait: Callable[[float], None],
        should_exit: Callable[[], bool],
        policy_factory: Callable[[], Any] | None = None,
        avoid_policy_factory: Callable[[], Any] | None = None,
        on_round_end: Callable[[int, str, dict[str, Any]], None] | None = None,
        recorder: Any | None = None,
        mission_id: str | None = None,
        mode_policy_factories: dict[str, Callable[[float | None], Any]] | None = None,
        initial_mode: str | None = None,
    ) -> None:
        self._config = config
        # Identificador de la misión (el mismo stamp que la telemetría); va al registro de la API.
        self._mission_id = mission_id
        self._run_stamp: dict[str, Any] | None = None  # sello de ejecución (H3-07), solo informativo
        self._autonomy = autonomy
        self._hooks = hooks
        self._bus = bus
        self._arbiter = arbiter
        self._monotonic = monotonic
        self._wall_clock = wall_clock
        self._wait = wait
        self._should_exit = should_exit
        self._policy_factory = policy_factory or self._default_policy_factory(config, autonomy)
        self._line_factory_given = policy_factory is not None
        self._avoid_policy_factory = avoid_policy_factory  # maniobra de sorteo (modo línea, --sortear-obstaculos)
        self._avoid_phase_seen: str | None = None
        self._state = SupervisedMissionState(clock=wall_clock)
        self._live = _Live()
        self._api_lock = threading.Lock()
        self._api_state = ApiReportState.NOT_REQUESTED
        self._api_report: dict[str, Any] | None = None
        # Resultado de la API por ronda y por foto (en orden de envío); protegido por _api_lock.
        self._api_rounds: dict[int, list[dict[str, Any]]] = {}
        self._api_current: list[dict[str, Any]] = []
        self._round_records: dict[int, dict[str, Any]] = {}
        self._api_count = 0  # fotos enviadas en la inspección en curso
        self._on_round_end = on_round_end
        self._round = 1  # ronda en curso (o la que espera su INICIO)
        self._rounds_started = 0
        self._rounds_reported = 0
        self._accepted_start_ids: set[str] = set()
        self._api_thread: threading.Thread | None = None
        self._api_threads: list[threading.Thread] = []  # incluye rondas anteriores aún reintentando
        self._api_cancels: list[threading.Event] = []
        self._api_sent: list[tuple[str, dict[str, Any], Any]] = []  # (id estable, entrada, solicitud) de cada foto
        self._finished_notified = False
        self._finished_thread: threading.Thread | None = None
        self._armed_unconfirmed_off = False  # True: armado o parada/desarme sin confirmar (no se late control.hb)
        self._last_gray_seen_line = False  # la última lectura en marcha veía LINE/MARK (para REANUDAR)
        self._last_steer_at: float | None = None
        self._api_cancel = threading.Event()  # cancela los reintentos de la ronda en curso
        self._api_attempts = 0
        self._api_gen = 0  # informe en curso (uno por bahía/ronda); un hilo viejo no pisa al nuevo
        self._api_next_at: float | None = None  # time.monotonic() real del próximo reintento
        self._last_api_text: str | None = None
        self._recorder = recorder
        self._events: deque[dict[str, str]] = deque(maxlen=MAX_EVENTS)
        self._event_log: deque[dict[str, str]] = deque(maxlen=MAX_EVENT_LOG)
        self._events_lock = threading.Lock()
        self._incident_unacked = False
        self._station_id_override: str | None = None
        self._stop_cache: tuple[Any, str] | None = None
        self._battery_lock = threading.Lock()
        self._mission_thread: int | None = None  # hilo que ejecuta run(): el único que toca la HAT
        self._battery_at: float | None = None
        self._battery_v: float | None = None
        self._battery_low = False
        self._battery_streak = 0  # lecturas seguidas que contradicen el estado actual de battery_low
        self._sensor_warning: str | None = None
        self._distance_key: tuple | None = None  # última lectura de distancia vista (ver _distance_age_s)
        self._distance_seen_at: float | None = None
        self._sensor_warned_at: float | None = None
        self._light_warning: str | None = None
        self._light_thread: threading.Thread | None = None
        self._light_checked_at: float | None = None
        # Un INICIO anterior a este instante es viejo (ronda 1: anterior al arranque).
        self._ready_since = monotonic()
        self._confirm_lock = threading.Lock()
        self._awaiting_confirmation = False  # esperando la ronda k>1 y su confirmación física
        self._round_confirmed = False
        self._floor_init()
        self._odometry_failed = False
        self._commands_init()
        self._exam_init()
        self._views_init()
        self._extras_init()
        self._continuous_init(mode_policy_factories, initial_mode)
        self._waiting_announced = False

    @staticmethod
    def _default_policy_factory(config: MissionConfig, autonomy: AutonomyConfig) -> Callable[[], Any]:
        if config.ramp is None:
            return lambda: AutonomyPolicy(autonomy)
        from robotica.ramp import RampAssist

        return lambda: RampAssist(AutonomyPolicy(autonomy), config.ramp)

    def confirm_next_round(self) -> bool:
        """«Robot colocado en la salida» (tecla R). Solo cuenta mientras se espera la ronda k>1."""
        with self._confirm_lock:
            if not self._awaiting_confirmation or self._round_confirmed:
                if self._incident_unacked:
                    self._hooks.log("R ignorada: primero «Incidencia revisada» (panel o tecla A), "
                                    "después colocad el robot y pulsad R")
                return False
            self._round_confirmed = True
        self._hooks.log(f"ROUND_CONFIRMED:{self._round}")
        return True

    def _set_awaiting_confirmation(self, awaiting: bool) -> None:
        with self._confirm_lock:
            self._awaiting_confirmation = awaiting
            self._round_confirmed = False

    @property
    def rounds_started(self) -> int:
        return self._rounds_started

    @property
    def rounds_reported(self) -> int:
        """Última ronda cuyo cierre ya se notificó con ``on_round_end``."""
        return self._rounds_reported

    # --- ciclo de vida -----------------------------------------------------
    def run(self) -> str:
        """Espera INICIO y ejecuta hasta ``rounds`` rondas; mantiene el estado final visible.

        Una ronda nueva solo empieza tras una parada limpia (sin parada enclavada)
        y con un INICIO nuevo del panel; todo lo demás deja SAFE_STOPPED.
        """
        self._mission_thread = threading.get_ident()
        self._offline.start()
        try:
            return self._run_continuous() if self._config.continuous else self._run_rounds()
        except Exception:
            try:
                self._stop_motion()  # antes de nada: motores a 0
            except Exception:  # noqa: BLE001
                pass
            self._notify_finished("INTERNAL_ERROR")  # las evidencias se escriben aunque la misión reviente
            raise
        finally:
            self._offline.stop()
            self._views_close_wait()  # un barrido en curso devuelve la cámara a la base (con latido del watchdog)
            self._floor_stop()  # la cámara nunca sobrevive a la misión
            # Si una ronda quedó a medias por una excepción inesperada, cerrar su registro.
            with self._api_lock:
                current = self._round_records.get(self._round)
                if current is not None and current.get("ended_at") is None:
                    current["ended_at"] = self._wall_clock().isoformat()
                    current["outcome"] = current.get("outcome") or "ABORTED"
                    current["final_state"] = self._live.final_state
            # Los reintentos de la API nunca sobreviven a la misión.
            self._api_cancel.set()
            for cancel in list(self._api_cancels):
                cancel.set()
            for thread in list(self._api_threads):
                if thread is not threading.current_thread():
                    thread.join(timeout=1.0)

    def _run_rounds(self) -> str:
        outcome = "EXITED_BEFORE_START"
        for number in range(1, self._config.rounds + 1):
            self._round = number
            self._start_light_check()
            self._announce_waiting()
            if not self._wait_for_start():
                # Una PARADA en reposo no cierra el panel: el estado sigue visible.
                self._rest_final(outcome)
                self._publish()
                return self._outcome_with_rest_stop(outcome)
            self._rounds_started = number
            self._start_round_record(number)
            self._recorder_call("start_round", number)
            if self._config.patrol is not None:
                outcome = self._run_patrol()
            else:
                outcome = self._finish(self._drive_with_link_resume())
            self._end_round_record(number, outcome)
            self._recorder_call("end_round")
            self._floor_pause()  # la cámara queda libre para la foto de prueba de la ronda siguiente
            if number == self._config.rounds or outcome != "ROUTE_COMPLETED" or self._arbiter():
                break
            self._report_round(number, outcome)
            # Una incidencia abierta bloquea la ronda siguiente hasta reconocerla. La R
            # solo vale después (orden: revisar → colocar el robot → R → INICIO), para
            # que una R pulsada por costumbre con el robot aún en la bahía no cuente.
            if not self._wait_incident_ack():
                break
            self._begin_round(number + 1)
        self._rest_final(outcome)
        return self._outcome_with_rest_stop(outcome)

    def _rest_final(self, outcome: str) -> None:
        """Reposo final: la misión terminó. Avisa al hook una vez y espera la salida (Ctrl+C o TERMINAR)."""
        self._ended = True
        self._notify_finished(self._outcome_with_rest_stop(outcome))
        self._idle_until_exit()

    def _motors_not_confirmed_stopped(self) -> bool:
        """Armado, o parada/desarme fallidos: el robot no está confirmado parado y desarmado."""
        return self._armed_unconfirmed_off

    def _notify_finished(self, outcome: str) -> None:
        """Hook de fin en un hilo demonio: el reposo (latido, watchdog, panel) sigue sin esperarlo."""
        if self._finished_notified:
            return
        self._finished_notified = True
        hook = self._hooks.on_mission_finished
        if hook is None:
            return

        def call() -> None:
            try:
                hook(outcome)
            except Exception as error:  # noqa: BLE001 - las evidencias tempranas nunca rompen la misión
                self._hooks.log(f"aviso: on_mission_finished falló ({type(error).__name__})")

        self._finished_thread = threading.Thread(target=call, daemon=True)
        self._finished_thread.start()

    def final_api_ids(self) -> set[str]:
        """Ids (los de pending_api_requests) con respuesta final: AVAILABLE o fallo no reintentable."""
        with self._api_lock:
            return {ident for ident, entry, _request in self._api_sent if _is_final_entry(entry)}

    def pending_api_requests(self) -> list[tuple[str, Any]]:
        """(id estable, solicitud) de toda foto sin respuesta final: PENDING, RETRYING y fallos transitorios
        (incluidas las canceladas al cerrar). Complementaria de ``final_api_ids``."""
        with self._api_lock:
            return [(ident, request) for ident, entry, request in self._api_sent if not _is_final_entry(entry)]

    def _announce_waiting(self) -> None:
        """Una vez, al quedar esperando el primer INICIO: aviso por voz (y de rearme si el supervisor no está armado)."""
        if self._waiting_announced:
            return
        self._waiting_announced = True
        self._record("AWAITING_START")
        if self._config.require_supervisor:
            ready, reason = self._safe_supervisor()
            if not ready:
                self._record(f"REARM_NEEDED:{str(reason)[:40]}")

    def _recorder_call(self, method: str, *args: Any) -> None:
        if self._recorder is None:
            return
        try:
            getattr(self._recorder, method)(*args)
        except Exception as error:
            self._hooks.log(f"registro de telemetría fallido: {type(error).__name__}")

    def _wait_incident_ack(self) -> bool:
        """Espera el reconocimiento de la incidencia; False si hay que salir o hay parada."""
        while self._incident_unacked:
            if self._should_exit() or self._arbiter():
                return False
            for request in self._bus.take_start_requests():
                self._reject(request.intent_id, "INCIDENT_NOT_ACKNOWLEDGED")
            self._idle_tick()
        return True

    def _poll_ack(self) -> None:
        if not self._incident_unacked or not self._bus.take_ack():
            return
        self._incident_unacked = False
        self._live.final_state = FINAL_REVIEWED
        self._live.incident_ack_at = self._wall_clock().isoformat()
        with self._api_lock:
            record = self._round_records.get(self._round)
            if record is not None:
                record["final_state"] = FINAL_REVIEWED
                record["incident_ack_at"] = self._live.incident_ack_at
        # IncidentLog.update_status solo cierra (retirada/descartada): revisar no es cerrar.
        self._event("INCIDENT_ACK")
        self._publish()

    def _outcome_with_rest_stop(self, outcome: str) -> str:
        """Una parada enclavada tras una ronda limpia (PARADA, tecla, botón) sustituye al resultado limpio."""
        latched = self._arbiter.latched
        if (outcome == "ROUTE_COMPLETED" and latched is not None
                and latched.source is not StopSource.OPERATOR_SIGNAL):
            return f"STOPPED:{latched.source.value}"
        return outcome

    def _idle_until_exit(self) -> None:
        while not self._should_exit() and not self._finish_requested:
            self._idle_tick()

    def _await_api_report(self) -> None:
        """Espera acotada al hilo de la API de la ronda; sigue SAFE_STOPPED y sin aceptar INICIO."""
        thread = self._api_thread
        if thread is None:
            return
        per_photo = min(max(self._hooks.api_timeout_s, 0.0) + API_JOIN_MARGIN_S, API_JOIN_MAX_S)
        deadline = time.monotonic() + per_photo * max(1, self._api_count)  # las fotos van en serie
        while thread.is_alive() and not self._should_exit() and not self._api_retrying():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self._hooks.log("informe de la API sin terminar: la ronda se registra con PENDING")
                return
            if self._patrol_watch():
                return  # enlace o supervisor perdidos mientras se espera: parada enclavada
            self._hooks.notify_watchdog()
            self._publish()
            thread.join(min(API_JOIN_POLL_S, remaining))
        self._patrol_watch()

    def _report_round(self, number: int, outcome: str) -> None:
        self._await_api_report()
        self._rounds_reported = number
        if self._on_round_end is None:
            return
        try:
            self._on_round_end(number, outcome, self.snapshot())
        except Exception as error:
            self._hooks.log(f"informe de ronda fallido: {type(error).__name__}")

    def _begin_round(self, number: int) -> None:
        """Estado limpio para la ronda siguiente; no mueve nada ni acepta INICIO por sí sola."""
        self._round = number
        self._state = SupervisedMissionState(clock=self._wall_clock)
        self._live = _Live()
        self._patrol_reset()
        self._odometry_call("reset")
        self._bump_api_gen()
        self._progress.enter("ESPERANDO")
        self._exam_reset_for_new_leg()
        # Los reintentos de la ronda anterior siguen en su hilo (log_api deja constancia);
        # _set_api ignora lo que no sea de la ronda en curso. Solo se cancelan al salir.
        self._api_thread = None
        self._api_count = 0
        self._set_api(ApiReportState.NOT_REQUESTED, None, attempts=0)
        self._ready_since = self._monotonic()
        self._set_awaiting_confirmation(number > 1)
        self._hooks.log(f"ROUND_READY:{number}")
        self._sample_battery_idle()
        self._publish()

    def _wait_for_start(self) -> bool:
        while not self._should_exit():
            if self._arbiter():
                latched = self._arbiter.latched
                self._enter_stopped(latched.reason if latched else "STOP")
                return False
            for request in self._bus.take_start_requests():
                if self._try_start(request):
                    return True
            checked = self._light_checked_at
            if checked is None or self._monotonic() - checked >= LIGHT_CHECK_INTERVAL_S:
                self._start_light_check()
            self._idle_tick()
        return False

    def _try_start(self, request: Any) -> bool:
        intent_id = request.intent_id
        if request.received_monotonic < self._ready_since:
            return self._reject(intent_id, "STALE_START")
        if self._incident_unacked:
            return self._reject(intent_id, "INCIDENT_NOT_ACKNOWLEDGED")
        if self._start_needs_confirmation():
            return self._reject(intent_id, "ROUND_NOT_CONFIRMED")
        if intent_id in self._accepted_start_ids:
            return self._reject(intent_id, "INTENT_ID_USED")
        if self._exam_busy():
            return self._reject(intent_id, "EXAM_IN_PROGRESS")  # la foto se toma con los motores parados
        age = self._bus.heartbeat_age()
        if age is None or age > self._config.link_timeout_s:
            return self._reject(intent_id, "LINK_NOT_ALIVE")
        if self._config.require_supervisor:
            ready, reason = self._safe_supervisor()
            if not ready:
                return self._reject(intent_id, f"SUPERVISOR_NOT_READY:{reason}")
        if self._config.reject_start_on_low_battery and self._battery_is_low():
            return self._reject(intent_id, "BATTERY_LOW")
        if not self._line_under_robot():
            return self._reject(intent_id, "NO_LINE_UNDER_ROBOT")
        intent = MissionIntent(intent_id, MissionIntentOperation.START, self._wall_clock(), START_TTL)
        result = self._state.submit(intent)
        if not result.accepted:
            return self._reject(intent_id, result.reason)
        self._accepted_start_ids.add(intent_id)
        self._set_awaiting_confirmation(False)  # la confirmación se consume al empezar la ronda
        self._event(f"START_ACCEPTED:{intent_id}")
        self._progress.enter("EN_RUTA")
        return True

    def _battery_is_low(self) -> bool:
        with self._battery_lock:
            return self._battery_low

    def _start_needs_confirmation(self) -> bool:
        with self._confirm_lock:
            return self._awaiting_confirmation and not self._round_confirmed

    def _reject(self, intent_id: str, reason: str) -> bool:
        self._event(f"START_REJECTED:{intent_id}:{reason}")
        return False

    # --- conducción --------------------------------------------------------
    def _drive_and_stop(self, leave_gap_s: float | None = None, policy: Any = None) -> str:
        """Un tramo: arma, conduce, para y desarma. ``leave_gap_s`` cierra la compuerta de marca (patrulla).

        ``policy`` (maniobra de sorteo) sustituye a la política de línea solo en ESTE tramo.
        """
        policy = policy if policy is not None else self._make_policy()
        self._last_policy = policy
        self._leg_exit = None
        outcome = "INTERNAL_ERROR"
        try:
            leave_station = getattr(policy, "leave_station", None)
            if leave_gap_s is not None and callable(leave_station):
                leave_station(leave_gap_s)
            # Primera lectura antes de armar: carga el SDK (lento) sin que el
            # supervisor esté exigiendo latidos todavía.
            self._read_distance_cm()
            if not self._hooks.beat_control() and self._config.require_supervisor:
                raise RuntimeError("CONTROL_HEARTBEAT_UNWRITABLE")
            self._armed_unconfirmed_off = True  # hasta confirmar parada y desarme el robot cuenta como armado
            self._hooks.set_armed(True)  # lanza si no puede armar: se para sin moverse
            self._live.drive_started = self._monotonic()
            self._live.obstacle_hold_s, self._live.obstacle_hold_at = 0.0, None
            self._stall = self._new_stall_detector()
            self._floor_leg_begin()
            outcome = self._drive_loop(policy)
        except Exception as error:  # cualquier fallo acaba en parada
            self._arbiter.request(StopSource.INTERNAL_ERROR, type(error).__name__)
            outcome = "INTERNAL_ERROR"
        finally:
            self._floor_leg_end()  # el servo de la cámara ya no puede moverse
            stopped = self._stop_motion()
            self._odometry_call("update", 0.0, 0.0, False)
            self._live.drive_ended = self._monotonic()
            self._live.ramp_offered = False
            self._safe_expect_ramp(False)
            if not self._live.station_by_obstacle:
                self._live.station_hold_s = None
            latched = self._arbiter.latched
            had_latch = latched is not None
            if latched is not None and self._link_pause_allowed(stopped):
                self._live.link_paused = True  # pausa de enlace: el supervisor no se enclava (desarmado)
            elif latched is not None:
                # La parada pasa también por la capa externa (el supervisor enclava).
                self._safe_external_stop(f"{latched.source.value}", confirmada=stopped)
            if stopped:
                try:
                    self._hooks.set_armed(False)
                    self._armed_unconfirmed_off = False
                    if getattr(self, "_link_photo_pending", False):
                        self._link_photo_pending = False
                        self._start_exam("ENLACE", self._next_exam_id("enlace"))  # una foto por pérdida
                except Exception as error:
                    self._hooks.log(f"no se pudo desarmar: {type(error).__name__}")
                    self._arbiter.request(StopSource.INTERNAL_ERROR, "DISARM_FAILED")
                    if not had_latch:
                        self._safe_external_stop("DISARM_FAILED", confirmada=False)
            else:
                # Sin confirmación de parada se deja "armado": al morir el latido
                # del control, el supervisor externo dispara.
                self._arbiter.request(StopSource.INTERNAL_ERROR, "STOP_FAILED")
                if not had_latch:  # con parada previa ya se avisó arriba; si no, el supervisor debe enterarse ya
                    self._safe_external_stop("STOP_FAILED", confirmada=False)
                outcome = "STOP_FAILED"
        return outcome

    def _drive_loop(self, policy: Any) -> str:
        while True:
            self._hooks.beat_control()
            self._hooks.notify_watchdog()
            reason = self._stop_reason()
            if reason is not None:
                return reason
            self._check_floor()
            if self._arbiter():
                continue
            if self._drive_commands():  # PAUSA manual o SORTEAR aceptado: se cierra el tramo, motores a 0
                if self._leg_exit is not None:  # misión continua: TERMINAR, REINICIAR o cambio de modo
                    return self._consume_leg_exit()
                if self._avoid_pending:
                    self._carried_drive_s = self._drive_budget_used()  # la maniobra suma al presupuesto drive_s
                    return AVOID_REQUESTED_OUTCOME
                return MANUAL_PAUSE_OUTCOME
            if self._leg_exit is not None:  # tope de tramo, atasco, examen... (misión continua)
                return self._consume_leg_exit()
            if (self._config.require_station and not self._config.continuous
                    and self._live.obstacle_hold_s > self._config.max_obstacle_hold_s):
                self._arbiter.request(StopSource.MISSION, "OBSTACLE_HOLD_TIMEOUT")
                continue
            if self._drive_budget_used() >= self._config.drive_s:
                if self._config.require_station or self._config.continuous:
                    self._mission_stop("STATION_NOT_REACHED")
                    continue
                return "ROUTE_COMPLETED"
            distance = self._read_distance_cm()
            # La lectura puede tardar ~0,2 s sin eco: latir de nuevo y no mover si
            # durante ella llegó una parada.
            self._hooks.beat_control()
            if self._arbiter():
                continue
            elapsed = self._monotonic() - (self._live.drive_started or 0.0)
            self._take_ramp_request(policy, elapsed)
            if self._policy_uses_gray(policy):
                gray = self._policy_grayscale()
                self._last_gray = tuple(gray) if gray is not None else None
                self._note_gray_seen(policy, gray)
                command = policy.step(distance, elapsed, gray)
                self._live.line = line_sample(gray, command)
            else:
                command = policy.step(distance, elapsed)
            self._note_avoid_phase(policy)
            if getattr(policy, "finished", False) is True:  # sorteo hecho: la línea está de nuevo bajo el robot
                self._carried_drive_s = self._drive_budget_used()
                return AVOID_FINISHED_OUTCOME
            command = self._exam_gate(self._floor_limit(command))
            self._track_obstacle_hold(command)
            if command.state is MotionState.BLOCKED:
                self._mission_stop(command.reason)
            # La lectura de grises también tarda: no mandar avance si entretanto
            # llegó una parada (teclado, botón, panel).
            if command.speed > 0 and self._arbiter():
                continue
            self._apply(command)
            self._obstacle_exam_tick(command)
            self._check_stall(command, distance)
            self._odometry_call("update", command.speed, command.steer_deg, True,
                                reverse=bool(getattr(command, "reverse", False)))
            self._offer_ramp(policy)
            if command.state is MotionState.STATION:
                self._publish()
                return "ROUTE_COMPLETED"
            if self._track_station_hold(command):
                self._publish()
                return "ROUTE_COMPLETED"
            self._publish()
            self._wait(self._config.tick_s)

    def _new_stall_detector(self) -> Any:
        if self._config.stall_window_s <= 0:
            return None
        from robotica.stall_detector import StallDetector

        return StallDetector(window_s=self._config.stall_window_s,
                             min_change_cm=self._config.stall_min_change_cm,
                             max_range_cm=self._config.stall_max_range_cm,
                             median_n=STALL_MEDIAN_N, grace_s=STALL_GRACE_S, max_gap_s=STALL_MAX_GAP_S,
                             monotonic=self._monotonic)

    def _check_stall(self, command: DriveCommand, distance: float | None) -> None:
        """Mandando avanzar sin que cambie la distancia: ruedas bloqueadas, empujando algo o levantado."""
        detector = getattr(self, "_stall", None)
        if detector is None:
            return
        if detector.update(driving=command.speed > 0, distance_cm=distance):
            detector.reset()
            self._event("STALL_DETECTED")
            self._mission_stop("STALL_DETECTED")

    def _drive_budget_used(self) -> float:
        """Tiempo del tramo que cuenta para drive_s; con require_station no cuenta la espera ante el obstáculo."""
        used = self._monotonic() - (self._live.drive_started or 0.0)
        used = used - self._live.obstacle_hold_s if self._config.require_station else used
        return used + self._carried_drive_s  # lo gastado antes de una pausa manual (no se consume en pausa)

    def _track_obstacle_hold(self, command: DriveCommand) -> None:
        """Acumula (en monotónico) el tiempo parado esperando a que se retire el obstáculo."""
        live = self._live
        now = self._monotonic()
        holding = command.state is MotionState.HOLD and (
            command.reason in OBSTACLE_HOLD_REASONS or command.reason == EXAM_REASON)
        if holding and live.obstacle_hold_at is not None and now > live.obstacle_hold_at:
            live.obstacle_hold_s += now - live.obstacle_hold_at
        live.obstacle_hold_at = now if holding else None

    # --- modo rampa (ramp.py): solo con confirmación de una persona -------
    def _take_ramp_request(self, policy: Any, elapsed: float) -> None:
        request_climb = getattr(policy, "request_climb", None)
        take = getattr(self._bus, "take_ramp", None)
        if not callable(request_climb) or not callable(take) or not take():
            return
        accepted, reason = request_climb(elapsed)
        self._live.ramp_offered = False
        self._safe_expect_ramp(False)
        self._event("RAMP_ACCEPTED" if accepted else f"RAMP_REJECTED:{reason}")

    def _offer_ramp(self, policy: Any) -> None:
        offered = getattr(policy, "ramp_offered", False) is True and not self._arbiter()
        self._live.ramp_offered = offered
        self._safe_expect_ramp(offered)

    def _safe_expect_ramp(self, expected: bool) -> None:
        expect = getattr(self._bus, "expect_ramp", None)
        if callable(expect):
            expect(expected)

    def _track_station_hold(self, command: DriveCommand) -> bool:
        """True si la espera continua ante el obstáculo alcanza el tiempo de bahía.

        Solo cuenta HOLD por obstáculo dentro del umbral de parada; un sensor
        inválido, la reanudación o cualquier otro estado reinician el contador.
        """
        limit = self._config.station_by_obstacle_s
        live = self._live
        if limit is None:
            return False
        if command.state is not MotionState.HOLD or command.reason != "OBSTACLE_STOP_DISTANCE":
            live.hold_since, live.station_hold_s = None, None
            return False
        now = self._monotonic()
        if live.hold_since is None:
            live.hold_since = now
        live.station_hold_s = round(now - live.hold_since, 2)
        if now - live.hold_since < limit:
            return False
        live.station_by_obstacle = True
        self._event("STATION_BY_OBSTACLE")
        return True

    def _stop_reason(self) -> str | None:
        self._check_patrol_deadline()
        if self._should_exit():
            self._arbiter.request(StopSource.OPERATOR_SIGNAL, "PROCESS_EXIT_REQUESTED")
        self._check_link_and_supervisor()
        if self._arbiter():
            latched = self._arbiter.latched
            return f"STOPPED:{latched.source.value}" if latched else "STOPPED"
        return None

    def _check_link_and_supervisor(self) -> None:
        """Enclava LINK_LOST / SUPERVISOR si el latido caducó o el supervisor no está listo."""
        age = self._bus.heartbeat_age()
        if age is None or age > self._config.link_timeout_s:
            event = self._arbiter.request(StopSource.LINK_LOST, f"PANEL_HEARTBEAT_AGE:{age}")
            if self._arbiter.latched is event:
                self._live.link_lost_age_s = None if age is None else round(age, 2)
                # La foto se hace DESPUÉS de parar y desarmar (cierre del tramo): antes retrasaba el
                # desarme y el supervisor externo (1,0 s) enclavaba primero.
                self._link_photo_pending = bool(self._config.link_lost_photo)
            self._state.set_link_connected(False)
        if self._config.require_supervisor:
            ready, reason = self._safe_supervisor()
            if not ready:
                self._arbiter.request(StopSource.SUPERVISOR, reason)

    def _note_motion(self, command: DriveCommand) -> None:
        """Anota solo los cambios de movimiento (MOVING, OBSTACLE_HOLD, RESUMED...)."""
        live = self._live
        state = command.state
        if state is MotionState.HOLD:
            if command.reason == "OBSTACLE_STOP_DISTANCE":
                live.hold_was_obstacle = True
            label = "OBSTACLE_HOLD" if live.hold_was_obstacle else "HOLD"
        elif state is MotionState.CRUISE:
            label = "RESUMED" if live.hold_was_obstacle else "MOVING"
            live.hold_was_obstacle = False
        elif state is MotionState.BLOCKED:
            label = f"BLOCKED:{command.reason}"
        else:
            label = state.value
        previous = live.motion_label
        if label == "OBSTACLE_HOLD" or self._prompt_state() == "AVOIDING":
            self._progress.enter("OBSTACULO")
        elif label in ("RESUMED", "MOVING"):
            self._progress.enter("EN_RUTA")
        live.motion_label = label if label not in ("RESUMED", "MOVING") else "CRUISE"
        if label == previous or live.motion_label == previous:
            return
        if previous is None and label == "HOLD":
            return  # arranque en espera: no es una transición
        self._record(label if label != "HOLD" else f"HOLD:{command.reason}")

    def _note_gray_seen(self, policy: Any, gray: Any) -> None:
        classify = getattr(policy, "classify_gray", None)
        if gray is None or not callable(classify):
            return
        try:
            classes = classify(tuple(gray))
        except Exception:  # noqa: BLE001 - informativo
            return
        if classes:
            self._last_gray_seen_line = any(c in ("LINE", "MARK") for c in classes)

    def _apply(self, command: DriveCommand) -> None:
        previous = self._live.command
        self._live.command = command
        self._note_motion(command)
        reverse = bool(getattr(command, "reverse", False))
        reason = str(command.reason)
        settle_hold_steer = command.speed <= 0 and not reverse and reason in HOLD_STEER_REASONS
        if command.speed <= 0 and not reverse:
            self._hooks.drive.stop()
            if settle_hold_steer:
                # Asentamiento / hallazgo en marcha atrás: mantiene el ángulo (no centra).
                if self._arbiter():
                    return
                self._hooks.steering.set_steering(command.steer_deg)
                self._last_steer_at = self._monotonic()
                return
            if previous is None or previous.steer_deg != 0.0:
                self._hooks.steering.center()
            return
        if self._arbiter():  # parada enclavada: no se escribe nada a los motores
            return
        now = self._monotonic()
        # Se reenvía en cada ciclo de marcha (≤ STEER_REFRESH_S): un servo que perdió una orden se corrige solo.
        if (previous is None or previous.steer_deg != command.steer_deg or self._last_steer_at is None
                or now - self._last_steer_at >= STEER_REFRESH_S or now < self._last_steer_at):
            self._hooks.steering.set_steering(command.steer_deg)
            self._last_steer_at = now
        if self._arbiter():  # la parada pudo llegar durante la orden de dirección
            return
        if reverse:
            backward = getattr(self._hooks.drive, "drive_backward", None)
            if not callable(backward):  # motor sin marcha atrás: nunca se avanza en su lugar
                self._hooks.drive.stop()
                return
            backward(command.speed)
            return
        self._hooks.drive.drive_forward(command.speed)

    def _odometry_call(self, method: str, *args: Any, **kwargs: Any) -> None:
        """Odometría estimada (opcional): nunca puede parar ni retrasar la marcha."""
        tracker = self._hooks.odometry
        if tracker is None or self._odometry_failed:
            return
        try:
            getattr(tracker, method)(*args, **kwargs)
        except Exception as error:  # noqa: BLE001 - solo informa
            self._odometry_failed = True
            self._hooks.log(f"odometría desactivada tras un fallo: {type(error).__name__}")

    def _odometry_now(self) -> Any:
        """Snapshot de la odometría (objeto con to_dict) o None si no hay o falla."""
        tracker = self._hooks.odometry
        if tracker is None or self._odometry_failed:
            return None
        try:
            return tracker.snapshot()
        except Exception:  # noqa: BLE001 - el panel nunca debe romper la telemetría
            return None

    def _stop_motion(self) -> bool:
        """Velocidad cero (hasta 3 intentos) y dirección centrada; True si el stop se confirmó."""
        stopped = False
        for attempt in range(STOP_ATTEMPTS):
            try:
                self._hooks.drive.stop()
                stopped = True
                self._note_stop_applied()
                break
            except Exception as error:
                self._hooks.log(f"fallo al parar (intento {attempt + 1}): {type(error).__name__}")
                self._wait(0.02)
        try:
            self._hooks.steering.center()
        except Exception as error:
            self._hooks.log(f"fallo al centrar la dirección: {type(error).__name__}")
        self._live.command = None
        return stopped

    def _note_stop_applied(self) -> None:
        """Milisegundos de software entre el enclavamiento de la parada y la orden de velocidad 0."""
        latched = self._arbiter.latched
        if latched is None or self._live.stop_applied_ms is not None:
            return
        elapsed = self._monotonic() - latched.at_monotonic
        if isfinite(elapsed):
            self._live.stop_applied_ms = round(max(0.0, elapsed) * 1000.0, 1)

    def _stop_requested_at(self, latched: Any) -> str:
        """Instante (ISO) en que se enclavó la parada; se calcula una vez por parada."""
        cached = self._stop_cache
        if cached is not None and cached[0] is latched:
            return cached[1]
        age = self._monotonic() - latched.at_monotonic
        moment = self._wall_clock() - timedelta(seconds=max(0.0, age) if isfinite(age) else 0.0)
        self._stop_cache = (latched, moment.isoformat())
        return self._stop_cache[1]

    def _read_grayscale(self) -> tuple:
        try:
            values = tuple(self._hooks.read_grayscale())
        except SensorTimeout:
            self._latch_sensor_timeout("grises")
            return (None, None, None)
        except Exception as error:
            self._hooks.log(f"lectura de grises fallida: {type(error).__name__}")
            return (None, None, None)
        return values if len(values) == 3 else (None, None, None)

    def _read_distance_cm(self) -> float | None:
        try:
            observation = self._hooks.read_distance()
        except SensorTimeout:
            self._latch_sensor_timeout("ultrasonido")
            return None
        except Exception as error:
            self._sensor_unavailable(f"fallo {type(error).__name__}: {str(error)[:60]}")
            return None
        self._live.observation = observation
        if observation.quality is ObservationQuality.VALID and observation.value is not None:
            self._live.last_valid_observation = observation
        if observation.quality is not ObservationQuality.VALID or observation.value is None:
            if self._config.no_echo_is_clear:
                self._sensor_recovered()
                return NO_ECHO_CLEAR_CM
            self._sensor_unavailable(f"calidad {observation.quality.value}")
            return None
        max_age_s = MAX_DISTANCE_AGE.total_seconds()
        if getattr(self._autonomy, "max_blind_s", 0.0) > 0:
            max_age_s = min(max_age_s, MAX_DISTANCE_AGE_WITH_BLIND_S)
        if self._distance_age_s(observation) > max_age_s:
            self._sensor_unavailable("lectura caducada")
            return None
        self._sensor_recovered()
        return float(observation.value)

    def _distance_age_s(self, observation: SensorObservation) -> float:
        """Edad de la lectura en reloj MONOTÓNICO, desde la primera vez que se vio.

        No se compara ``observed_at`` con la hora de pared: el reloj de la Pi puede estar
        mal y NTP saltar en mitad de la misión. Una lectura nueva (otra hora, secuencia o
        valor) tiene edad 0; la misma lectura devuelta una y otra vez envejece y caduca.
        """
        key = (observation.observed_at, observation.sequence, observation.value)
        now = self._monotonic()
        if key != self._distance_key or self._distance_seen_at is None:
            self._distance_key, self._distance_seen_at = key, now
        return now - self._distance_seen_at

    def _latch_sensor_timeout(self, sensor: str) -> None:
        """Lectura colgada: parada enclavada inmediata (no se espera a nada más)."""
        self._hooks.log(f"{sensor}: la lectura no respondió a tiempo; parada enclavada SENSOR_TIMEOUT")
        self._arbiter.request(StopSource.MISSION, "SENSOR_TIMEOUT")

    def _sensor_unavailable(self, reason: str) -> None:
        """Avisa de «sin lectura válida» al empezar y como mucho cada SENSOR_WARN_INTERVAL_S."""
        text = (
            f"ULTRASONIDO SIN LECTURA VÁLIDA ({reason}): ¿cableado D2:D3? "
            "¿nada delante a menos de 4 m? El robot espera parado"
        )
        self._sensor_warning = text
        now = self._monotonic()
        if self._sensor_warned_at is None or now - self._sensor_warned_at >= SENSOR_WARN_INTERVAL_S:
            self._sensor_warned_at = now
            self._hooks.log(text)

    def _sensor_recovered(self) -> None:
        if self._sensor_warned_at is not None:
            self._hooks.log("ultrasonido OK")
        self._sensor_warning = None
        self._sensor_warned_at = None

    # --- cierre e inspección -----------------------------------------------
    def _finish(self, outcome: str) -> str:
        if outcome == "ROUTE_COMPLETED" and not self._arbiter():
            self._inspect_at_station()
            # Una parada durante la inspección (tecla, botón, panel) no se oculta.
            latched = self._arbiter.latched
            if latched is not None:
                outcome = f"STOPPED:{latched.source.value}"
            self._discard_stale_starts()
            self._enter_stopped(outcome if latched else "MISSION_COMPLETE")
        else:
            self._discard_stale_starts()
            self._enter_stopped(outcome)
        return outcome

    def _inspect_at_station(self) -> None:
        self._event("STATION_REACHED")
        self._progress.enter("BAHIA")
        self._live.inspecting = True
        self._record("INSPECTING")
        self._publish()  # el panel ve el robot parado antes de la foto y la IA
        self._inspect()

    def _inspect_bay(self, station_id: str) -> None:
        """Inspección de una bahía de la patrulla: resultado y estado de ese punto, con su propio id."""
        self._live.inspection = _Inspection()
        self._station_id_override = station_id
        try:
            self._inspect_at_station()
        finally:
            self._station_id_override = None

    def _discard_stale_starts(self) -> None:
        """Un INICIO pulsado durante la ronda es viejo: no debe arrancar la siguiente."""
        for request in self._bus.take_start_requests():
            self._hooks.log(f"START_DISCARDED:{request.intent_id}")

    # --- aviso de poca luz (antes de la inspección) ------------------------
    def _start_light_check(self) -> None:
        """Lanza la foto de prueba en segundo plano, solo con el robot parado esperando INICIO."""
        if self._hooks.check_light is None or self._exam_busy():
            return  # un examen usa la cámara (rpicam no admite dos capturas a la vez)
        self._light_checked_at = self._monotonic()
        thread = self._light_thread
        if thread is not None and thread.is_alive():
            return
        self._light_thread = threading.Thread(target=self._check_light, name="comprobar-luz", daemon=True)
        self._light_thread.start()

    def _check_light(self) -> None:
        try:
            warning = self._hooks.check_light()
        except Exception as error:  # noqa: BLE001 - la comprobación solo avisa
            self._hooks.log(f"comprobación de luz fallida: {type(error).__name__}")
            return
        text = warning if isinstance(warning, str) and warning else None
        if text != self._light_warning:
            self._hooks.log(text or "luz suficiente para la cámara")
            if text:
                self._record("LIGHT_LOW")  # solo historial: no tapa el último evento de la misión
        self._light_warning = text

    def _wait_light_check(self) -> None:
        thread = self._light_thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=LIGHT_CHECK_JOIN_S)

    def _inspect(self) -> None:
        # Foto + IA pueden tardar segundos sin pasar por el bucle. El robot ya
        # está parado y desarmado, así que un hilo auxiliar mantiene el latido
        # del watchdog de systemd solo durante esta fase.
        done = threading.Event()
        keeper = threading.Thread(target=self._keep_watchdog_alive, args=(done,), daemon=True)
        keeper.start()
        self._floor_pause()  # rpicam-still necesita la cámara libre
        try:
            self._wait_light_check()  # la cámara no se comparte con la foto de prueba
            self._progress.enter("INSPECCION")
            self._inspect_stopped()
        finally:
            # La cámara de vigilancia NO se reanuda aquí: solo al empezar el siguiente tramo.
            self._live.inspecting = False
            done.set()
            keeper.join(timeout=1.0)

    def _keep_watchdog_alive(self, done: threading.Event) -> None:
        last_publish = time.monotonic()
        while not done.wait(0.2):
            try:
                self._hooks.notify_watchdog()
                self._patrol_watch(external_stop=False)  # foto o IA bloqueadas: el enlace se sigue vigilando
            except Exception:
                pass
            if time.monotonic() - last_publish >= INSPECTION_PUBLISH_S:
                last_publish = time.monotonic()
                self._safe_publish()  # el panel no congela la hora ni el enlace durante la foto/IA

    def _refresh_distance_for_inspection(self) -> None:
        """Lectura nueva con los motores ya parados; solo lee el sensor (no ordena movimiento)."""
        previous = self._live.last_valid_observation
        self._read_distance_cm()
        if self._live.last_valid_observation is previous:
            self._hooks.log("INSPECCIÓN: sin lectura nueva válida del ultrasonido; se usa la última válida")

    def _inspect_stopped(self) -> None:
        inspection = self._live.inspection
        if self._hooks.capture_photo is None or self._hooks.classify is None:
            inspection.reason = "LOCAL_AI_NOT_CONFIGURED"
            self._start_api_report([], "LOCAL_AI_NOT_CONFIGURED")
            return
        from robotica.station_inspection import inspect_station

        self._refresh_distance_for_inspection()
        result = inspect_station(
            capture=self._hooks.capture_photo, classify=self._hooks.classify,
            photos=self._hooks.station_photos, wait=self._inspection_wait, clock=self._wall_clock,
            min_confidence=self._hooks.min_confidence, station_id=self._station_id_override or self._hooks.station_id,
            distance_obs=self._live.last_valid_observation,
            log_incident=self._hooks.log_incident, prepare_report=self._hooks.prepare_report,
        )
        inspection.photo = str(result.photo) if result.photo else None
        inspection.photos = len(result.votes)
        inspection.incident_logged = result.incident_logged
        inspection.report_prepared = result.report_prepared
        self._apply_result(inspection, result)
        inspection.model_sha256 = model_fields(getattr(result, "model_sha256", None), None, None)["model_sha256"]
        inspection.decided_at = self._wall_clock().isoformat()
        self._set_final_state(inspection.decision)
        requests = [r for r in (getattr(result, "report_requests", None) or ()) if r is not None]
        if not requests and getattr(result, "report_request", None) is not None:
            requests = [result.report_request]  # resultado sin solicitudes por foto: la representativa
        self._record_round_inspection(self._round, result, requests)
        self._start_api_report(requests, getattr(result, "report_reason", None))
        self._offline.note_photo(_photo_name_of(result))
        with self._api_lock:
            first_entry = self._api_current[0] if self._api_current else None
        self._register_bay_exam(result, self._station_id_override or self._hooks.station_id, first_entry)
        self._publish()

    def _inspection_wait(self, seconds: float) -> None:
        """Pausa entre fotos; en patrulla vigila el enlace y el supervisor con el robot parado."""
        self._wait(seconds)
        self._patrol_watch()

    def _set_final_state(self, decision: LocalDecision) -> None:
        """Estado final decidido por la IA local; el robot sigue parado en cualquier caso."""
        if self._patrol_active:
            return  # en patrulla el estado final es el agregado de todas las bahías
        if decision is LocalDecision.OK:
            final = FINAL_CLEAN
        elif decision is LocalDecision.INCIDENCIA:
            final = FINAL_OPEN
        else:
            return
        self._apply_final_state(final)

    def _apply_final_state(self, final: str) -> None:
        self._live.final_state = final
        self._event(f"FINAL_STATE:{final}")
        if final == FINAL_OPEN:
            self._incident_unacked = True
            self._bus.expect_ack(True)

    # --- informe externo (segundo plano) -------------------------------------
    def _set_api(self, state: ApiReportState, report: dict[str, Any] | None,
                 round_id: int | None = None, *, attempts: int | None = None,
                 next_at: float | None = None) -> None:
        """Estado de la API de la inspección en curso (sin solicitud, reinicio o llamada directa)."""
        with self._api_lock:
            if round_id is not None and round_id != self._api_gen:
                return  # informe tardío de una bahía o ronda anterior: no pisa el actual
            report = self._stamped(state, report)
            self._api_state, self._api_report = state, report
            self._api_next_at = next_at
            if attempts is not None:
                self._api_attempts = attempts
            text = self._api_event_text()
        if text is not None:
            self._record(text)

    def _stamped(self, state: ApiReportState, report: dict[str, Any] | None) -> dict[str, Any] | None:
        if report is not None and state is not ApiReportState.PENDING:
            # Hora (ISO) en que se conoció el resultado de la API, para el panel.
            return {**report, "reported_at": self._wall_clock().isoformat()}
        return report

    def _api_event_text(self) -> str | None:
        """Texto del historial si cambió el estado de la API (se llama con ``_api_lock``)."""
        state, report = self._api_state, self._api_report
        text = None
        if state is not ApiReportState.NOT_REQUESTED:
            text = f"API:{state.value}"
            if state is ApiReportState.RETRYING:
                text += f":{self._api_attempts}"
            elif state is ApiReportState.UNAVAILABLE and report:
                text += f":{report.get('reason')}"
        changed = text is not None and text != self._last_api_text
        self._last_api_text = text
        return text if changed else None

    def _update_photo(self, entry: dict[str, Any], generation: int, state: ApiReportState,
                      report: dict[str, Any] | None, *, attempts: int, next_at: float | None = None) -> None:
        """Resultado de una foto: se guarda en su ronda; solo la inspección en curso cambia la instantánea."""
        with self._api_lock:
            view = self._stamped(state, report)
            entry.update(_photo_fields(state, view, attempts, next_at))
            if generation != self._api_gen:
                return  # informe tardío de una bahía o ronda anterior: no pisa la actual
            self._api_state, self._api_report, self._api_next_at = _summarize(self._api_current)
            self._api_attempts = sum(item["attempts"] for item in self._api_current)
            text = self._api_event_text()
        if text is not None:
            self._record(text)

    def _api_retrying(self) -> bool:
        with self._api_lock:
            return self._api_state is ApiReportState.RETRYING

    def _bump_api_gen(self) -> int:
        with self._api_lock:
            self._api_gen += 1
            self._api_current = []
            return self._api_gen

    def api_reports_by_round(self) -> dict[int, list[dict[str, Any]]]:
        """Copia de los resultados de la API por ronda y foto (incluye reintentos tardíos). Solo lectura."""
        with self._api_lock:
            return {number: [_public_entry(entry) for entry in entries]
                    for number, entries in self._api_rounds.items()}

    def round_records(self) -> list[dict[str, Any]]:
        """Resumen por ronda ejecutada con votos locales y resultados de la API. Solo lectura."""
        with self._api_lock:
            api_by_round = {number: [_public_entry(entry) for entry in entries]
                            for number, entries in self._api_rounds.items()}
            records: list[dict[str, Any]] = []
            for number in sorted(self._round_records):
                rec = dict(self._round_records[number])
                rec["votes"] = [dict(v) for v in rec.get("votes", ())]
                rec["api_reports"] = list(api_by_round.get(number, ()))
                records.append(rec)
            return records

    def await_pending_api(self, timeout_s: float | None = None) -> None:
        """Espera acotada a las llamadas de la API en vuelo al cerrar la misión, sin reintentos largos."""
        limit = (min(max(self._hooks.api_timeout_s, 0.0) + API_JOIN_MARGIN_S, API_JOIN_MAX_S)
                 if timeout_s is None else max(0.0, float(timeout_s)))
        deadline = time.monotonic() + limit
        self._api_cancel.set()
        for cancel in list(self._api_cancels):
            cancel.set()
        for thread in list(self._api_threads):
            if thread is threading.current_thread() or not thread.is_alive():
                continue
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            thread.join(timeout=remaining)

    def _start_round_record(self, number: int) -> None:
        with self._api_lock:
            self._round_records[number] = {
                "round": number,
                "station_id": self._hooks.station_id,
                "started_at": self._wall_clock().isoformat(),
                "ended_at": None,
                "outcome": None,
                "final_state": None,
                "incident_ack_at": None,
                "local_decision": LocalDecision.UNKNOWN.value,
                "local_category": None,
                "local_confidence": None,
                "local_latency_ms": None,
                "local_reason": None,
                **model_fields(None, self._hooks.model_version, self._hooks.min_confidence),
                "incident_id": None,
                "incident_logged": None,
                "votes": [],
            }

    def _record_round_inspection(self, number: int, result: Any, requests: list[Any]) -> None:
        req_sha = {getattr(r, "photo_index", None): getattr(r, "image_sha256", None) for r in requests}
        votes = [_vote_record(vote, req_sha.get(getattr(vote, "index", idx)))
                 for idx, vote in enumerate(getattr(result, "votes", None) or ())]
        station_id = getattr(result, "station_id", None) or self._hooks.station_id
        incident_id = getattr(result, "incident_id", None)
        with self._api_lock:
            rec = self._round_records.get(number)
            if rec is None:
                return
            rec["station_id"] = station_id
            rec["incident_id"] = incident_id if isinstance(incident_id, str) else None
            rec["votes"] = votes
            rec["model_sha256"] = model_fields(getattr(result, "model_sha256", None), None, None)["model_sha256"]

    def _end_round_record(self, number: int, outcome: str) -> None:
        live = self._live
        inspection = live.inspection
        with self._api_lock:
            rec = self._round_records.get(number)
            if rec is None:
                return
            rec["ended_at"] = self._wall_clock().isoformat()
            rec["outcome"] = outcome
            rec["final_state"] = live.final_state
            rec["incident_ack_at"] = live.incident_ack_at
            rec["local_decision"] = inspection.decision.value
            rec["local_category"] = inspection.category
            rec["local_confidence"] = inspection.confidence
            rec["local_latency_ms"] = inspection.latency_ms
            rec["local_reason"] = inspection.reason
            rec["incident_logged"] = inspection.incident_logged

    def _start_api_report(self, requests: Any, reason: Any) -> None:
        if self._hooks.send_report is None:
            return
        generation = self._bump_api_gen()
        if requests is None:
            items: list[Any] = []
        elif isinstance(requests, (list, tuple)):
            items = [r for r in requests if r is not None]
        else:
            items = [requests]
        if not items:
            self._set_api(ApiReportState.UNAVAILABLE,
                          {"reason": str(reason or "NO_REPORT_REQUEST")[:200], "latency_ms": None})
            return
        round_id = self._round
        entries = [_new_photo_entry(position, request) for position, request in enumerate(items)]
        with self._api_lock:
            self._api_current = entries
            self._api_rounds.setdefault(round_id, []).extend(entries)
            self._api_sent.extend((self._request_id(round_id, entry), entry, request)
                                  for entry, request in zip(entries, items))
        self._set_api(ApiReportState.PENDING, None, attempts=0)
        self._api_count = len(items)
        self._api_cancel = threading.Event()
        self._api_thread = threading.Thread(
            target=self._api_worker, args=(list(zip(entries, items)), round_id, generation, self._api_cancel),
            daemon=True)
        self._api_threads = [t for t in self._api_threads if t.is_alive()] + [self._api_thread]
        self._api_cancels.append(self._api_cancel)
        self._api_thread.start()

    def _request_id(self, round_id: int, entry: dict[str, Any]) -> str:
        base = self._mission_id or "mision"
        return f"{base}-r{round_id}-f{entry['photo_index']}"

    def _api_worker(self, batch: list[tuple[dict[str, Any], Any]], round_id: int, generation: int,
                    cancel: threading.Event) -> None:
        # Solo informa: no toca motores, dirección, árbitro ni el estado de la misión.
        # Una llamada por foto y en serie (el plan gratuito limita las peticiones por minuto).
        # La ventana de reintentos es una sola para toda la ronda.
        interval = self._config.api_retry_s
        deadline = time.monotonic() + self._config.api_retry_window_s
        for position, (entry, request) in enumerate(batch):
            if cancel.is_set() and self._config.api_retry_window_s > 0:
                self._update_photo(entry, generation, ApiReportState.UNAVAILABLE,
                                   {"reason": "CANCELLED", "latency_ms": None}, attempts=0)
                continue
            self._send_photo(entry, request, round_id, position, generation, cancel, interval, deadline)
            self._safe_publish()

    def _send_photo(self, entry: dict[str, Any], request: Any, round_id: int, position: int,
                    generation: int, cancel: threading.Event, interval: float, deadline: float) -> None:
        """Reutiliza la misma petición para fallos transitorios mientras quede ventana."""
        attempts = 0
        invalid = 0
        while True:
            attempts += 1
            state, report = self._send_attempt(request, round_id=round_id, position=position, attempt=attempts)
            if str(report.get("reason", "")) == "INVALID_RESPONSE" and state is ApiReportState.UNAVAILABLE:
                invalid += 1
            if not self._will_retry(state, report, cancel, interval, deadline, invalid):
                self._update_photo(entry, generation, state, report, attempts=attempts)
                return
            self._update_photo(entry, generation, ApiReportState.RETRYING, report, attempts=attempts,
                               next_at=time.monotonic() + interval)
            self._safe_publish()
            if cancel.wait(interval):  # cierre de la misión: no es un fallo final, la solicitud sigue pendiente
                self._update_photo(entry, generation, ApiReportState.UNAVAILABLE,
                                   {**report, "reason": CANCELLED_AT_EXIT, "last_reason": report.get("reason")},
                                   attempts=attempts)
                return
            if time.monotonic() > deadline:
                self._update_photo(entry, generation, ApiReportState.UNAVAILABLE, report, attempts=attempts)
                return

    def _will_retry(self, state: ApiReportState, report: dict[str, Any], cancel: threading.Event,
                    interval: float, deadline: float, invalid: int = 0) -> bool:
        if state is not ApiReportState.UNAVAILABLE or cancel.is_set():
            return False
        reason = str(report.get("reason", ""))
        if reason not in RETRYABLE_REASONS and not (reason.startswith("HTTP_5") and len(reason) == 8):
            return False
        if reason == "INVALID_RESPONSE" and invalid > MAX_INVALID_RETRIES:
            return False
        return time.monotonic() + interval <= deadline

    def _send_attempt(self, request: Any, *, round_id: int, position: int,
                      attempt: int) -> tuple[ApiReportState, dict[str, Any]]:
        sent_at = self._wall_clock()
        self._offline.note_api_attempt(attempt)
        try:
            result = self._hooks.send_report(request)
            state, report = _api_view(result)
        except Exception as error:
            self._hooks.log(f"envío del informe fallido: {type(error).__name__}")
            self._offline.note_api_result(False, "CLIENT_ERROR", attempt)
            return ApiReportState.UNAVAILABLE, {"reason": "CLIENT_ERROR", "latency_ms": None}
        self._offline.note_api_result(state is ApiReportState.AVAILABLE, report.get("reason"), attempt)
        if self._hooks.log_api is not None:
            try:
                self._hooks.log_api(request, result, now=self._wall_clock(), mission_id=self._mission_id,
                                    round_number=round_id, photo_index=_photo_index(request, position),
                                    photo_name=_photo_name(request), attempt=attempt, sent_at=sent_at)
            except Exception as error:
                self._hooks.log(f"registro del informe API fallido: {type(error).__name__}")
        return state, report

    def _safe_publish(self) -> None:
        try:
            self._publish()
        except Exception as error:
            self._hooks.log(f"publicación tras el informe API fallida: {type(error).__name__}")

    def _apply_result(self, inspection: _Inspection, result: Any) -> None:
        """Copia el resultado (StationInspection o LocalInferenceResult) sin confiar en él."""
        try:
            decision = str(getattr(result, "decision", "INCIDENCIA"))
            inspection.decision = LocalDecision.OK if decision == "OK" else LocalDecision.INCIDENCIA
            category = getattr(result, "category", None)
            inspection.category = category if isinstance(category, str) and category else None
            inspection.confidence = _number_or_none(getattr(result, "confidence", None))
            inspection.latency_ms = _number_or_none(getattr(result, "latency_ms", None))
            inspection.reason = str(getattr(result, "reason", "")) or None
        except Exception as error:
            inspection.decision = LocalDecision.INCIDENCIA
            inspection.reason = f"MODEL_ERROR:{type(error).__name__}"
        self._event(f"LOCAL_DECISION:{inspection.decision.value}")

    def _enter_stopped(self, reason: str) -> None:
        self._state.submit(MissionIntent(
            f"internal-stop-{int(self._monotonic() * 1000)}", MissionIntentOperation.STOP,
            self._wall_clock(), START_TTL,
        ))
        self._event(f"SAFE_STOPPED:{reason}",
                    history=reason if reason.startswith("STOPPED:") else f"STOPPED:{reason}")
        self._progress.enter("FIN")
        self._sample_battery_idle()
        self._publish()

    # --- telemetría --------------------------------------------------------
    def _idle_tick(self) -> None:
        # En reposo el enlace solo se muestra: no hay movimiento que parar y
        # marcarlo como perdido dejaría la misión en SAFE_STOPPED antes de empezar.
        self._hooks.notify_watchdog()
        # control.hb fresco también en reposo: el supervisor solo atiende el rearme del panel con él vivo.
        # beat() solo escribe el latido; no arma nada.
        # Con el robot armado o sin parada confirmada NO se late: el supervisor externo debe disparar.
        try:
            if not self._motors_not_confirmed_stopped():
                self._hooks.beat_control()
        except Exception as error:  # noqa: BLE001 - el latido nunca rompe la espera
            self._hooks.log(f"latido de control en reposo fallido: {type(error).__name__}")
        self._patrol_watch()  # en patrulla el robot parado entre bahías también vigila enlace y supervisor
        self._poll_ack()
        self._idle_commands()
        if self._ended:  # tras el final un INICIO ya no tiene sentido: se rechaza, no se encola
            for request in self._bus.take_start_requests():
                self._reject(request.intent_id, "MISSION_ENDED")
        self._sample_battery_idle()
        self._sample_sensors_idle()
        self._publish()
        self._wait(self._config.tick_s)

    def _event(self, text: str, history: str | None = None) -> None:
        self._live.last_event = text
        self._hooks.log(text)
        self._record(history or text)

    def _record(self, text: str) -> None:
        """Historial de estados (últimos MAX_EVENTS), sin tocar last_event."""
        with self._events_lock:
            entry = {"t": self._wall_clock().isoformat(), "event": text}
            self._events.append(entry)
            self._event_log.append(entry)
        for kind, detail in link_events_for(text):
            self._offline.add_event(kind, detail)
        try:
            self._hooks.on_event(text)
        except Exception as error:  # noqa: BLE001 - la voz u otro observador nunca para el control
            self._hooks.log(f"aviso: on_event falló ({type(error).__name__})")

    def events_log(self) -> list[dict[str, str]]:
        """Historial completo de eventos de la misión (acotado), para ``eventos.json``."""
        with self._events_lock:
            return [dict(entry) for entry in self._event_log]

    def _publish(self) -> None:
        # Nunca toca hardware: usa el último valor de batería conocido.
        self._bus.publish(self.snapshot())

    def _sample_battery_idle(self) -> None:
        """Lee la batería solo desde el hilo de la misión y con el robot sin conducir."""
        owner = self._mission_thread
        if owner is not None and owner != threading.get_ident():
            return
        live = self._live
        if live.drive_started is not None and live.drive_ended is None:
            return
        self._sample_battery()

    def _sample_battery(self) -> None:
        """Lee la batería como mucho cada BATTERY_PERIOD_S; solo avisa, nunca para el robot."""
        now = self._monotonic()
        with self._battery_lock:
            if self._battery_at is not None and 0 <= now - self._battery_at < BATTERY_PERIOD_S:
                return
            self._battery_at = now
        try:
            raw = self._hooks.read_battery()
        except Exception as error:
            self._hooks.log(f"lectura de batería fallida: {type(error).__name__}")
            raw = None
        volts = round(float(raw), 2) if _finite(raw) else None
        if volts is not None and not BATTERY_MIN_PLAUSIBLE_V <= volts <= BATTERY_MAX_PLAUSIBLE_V:
            volts = None  # lectura implausible (MCU en reset, ruido): no cuenta
        newly_low = False
        with self._battery_lock:
            self._battery_v = volts
            if volts is None:
                self._battery_streak = 0
            else:
                below = volts < self._config.battery_low_v
                if below == self._battery_low:
                    self._battery_streak = 0
                else:
                    self._battery_streak += 1
                    if self._battery_streak >= BATTERY_CONFIRM_READINGS:
                        self._battery_low, self._battery_streak = below, 0
                        newly_low = below
        if newly_low:
            self._hooks.log(f"BATTERY_LOW:{volts}")
            self._record(f"BATTERY_LOW:{volts}")

    def set_run_stamp(self, stamp: dict[str, Any] | None) -> None:
        """Sello de ejecución (código, árbol, hash de configuración, velocidad) que se publica al panel."""
        self._run_stamp = None if stamp is None else dict(stamp)

    def _api_error_view(self, state: ApiReportState, report: dict[str, Any] | None,
                        entries: list[dict[str, Any]]) -> dict[str, str] | None:
        """Error de la API con la decisión local que se conserva (H3-04); None si no hay error."""
        if state not in (ApiReportState.UNAVAILABLE, ApiReportState.RETRYING, ApiReportState.PARTIAL):
            return None
        failed = next((e for e in entries if e.get("state") in (ApiReportState.UNAVAILABLE.value,
                                                               ApiReportState.RETRYING.value)
                       and e.get("reason")), None)
        reason = failed["reason"] if failed else (report or {}).get("reason")
        if not reason:
            return None
        inspection = self._live.inspection
        return {"tipo": api_error_kind(reason), "reason": str(reason)[:60],
                "linea": api_error_line(reason, inspection.decision.value, inspection.category,
                                        inspection.confidence)}

    def snapshot(self) -> dict[str, Any]:
        now = self._wall_clock()
        status = self._state.status()
        latched = self._arbiter.latched
        live = self._live
        with self._api_lock:
            api_state, api_report = self._api_state, self._api_report
            api_attempts, api_next_at = self._api_attempts, self._api_next_at
            api_reports = [_public_entry(entry) for entry in self._api_current]
        with self._battery_lock:
            battery_v, battery_low = self._battery_v, self._battery_low
        with self._events_lock:
            events = list(self._events)
        retry_in = None if api_next_at is None else round(max(0.0, api_next_at - time.monotonic()), 1)
        data: dict[str, Any] = {
            "recorded_at": now.isoformat(),
            "mission_phase": status.phase.value,
            "mission_reason": status.reason,
            "link_connected": self._link_alive() and status.local_link_connected,
            "panel_heartbeat_age_s": self._heartbeat_age_rounded(),
            "motion_state": live.command.state.value if live.command else MotionState.HOLD.value,
            "speed": live.command.speed if live.command else 0.0,
            "steer_deg": live.command.steer_deg if live.command else 0.0,
            "motion_reason": live.command.reason if live.command else "MOTORS_STOPPED",
            "elapsed_s": self._elapsed(),
            "ronda": self._round,
            "waiting_round_confirmation": self._start_needs_confirmation(),
            "rondas": self._config.rounds,
            "station_hold_s": live.station_hold_s,
            "stop_latched": latched is not None,
            "link_paused": live.link_paused,
            "link_resume_ready": live.link_resume_ready,
            "stop_source": latched.source.value if latched else None,
            "stop_reason": latched.reason if latched else None,
            "local_decision": live.inspection.decision.value,
            "local_category": live.inspection.category,
            "local_confidence": live.inspection.confidence,
            "local_latency_ms": live.inspection.latency_ms,
            "local_reason": live.inspection.reason,
            "local_decision_at": live.inspection.decided_at,
            "local_model_sha256": live.inspection.model_sha256,
            "local_model_version": self._hooks.model_version,
            "local_threshold": self._hooks.min_confidence,
            "local_photos": live.inspection.photos,
            "incident_logged": live.inspection.incident_logged,
            "api_state": api_state.value,
            "api_report": dict(api_report) if api_report else None,
            "api_reports": api_reports,
            "api_error": self._api_error_view(api_state, api_report, api_reports),
            "mission_id": self._mission_id,
            "last_event": live.last_event,
            "final_state": live.final_state,
            "waiting_incident_ack": self._incident_unacked,
            "incident_ack_at": live.incident_ack_at,
            "api_attempts": api_attempts,
            "api_next_retry_s": retry_in if api_state is ApiReportState.RETRYING else None,
            "stop_requested_at": self._stop_requested_at(latched) if latched else None,
            "stop_applied_ms": live.stop_applied_ms,
            "link_lost_age_s": live.link_lost_age_s,
            "events": events,
            "patrulla": self._patrol_snapshot(),
            "phase_label": self._phase_label(status),
            "battery_v": battery_v,
            "battery_low": battery_low,
            "sensor_warning": self._sensor_warning,
            "light_warning": self._light_warning,
            "pose": self._safe_pose(),
            "ramp_offered": live.ramp_offered,
            **self._ramp_settings(),
            "can_finish": (self._ended and not self._finish_requested
                           and not self._motors_not_confirmed_stopped()),
            "telemetry_ok": getattr(self._recorder, "ok", True) is not False,
        }
        data.update(line_snapshot_fields(live.line))
        data.update(self._distance_fields(status, now))
        data.update(self._extra_snapshot(data))
        data["views_mode"] = self.views_mode_snapshot()
        if self._run_stamp is not None:
            data["sello"] = dict(self._run_stamp)
        floor = self._floor_snapshot()
        if floor is not None:
            data["vigilancia"] = floor
        odometry = self._odometry_now()
        if odometry is not None:
            data["odometria"] = odometry.to_dict()
        return data

    def _safe_pose(self) -> dict | None:
        if self._hooks.read_pose is None:
            return None
        try:
            pose = self._hooks.read_pose()
        except Exception:  # noqa: BLE001 - el mapa es informativo: un fallo no afecta a la misión
            return None
        return pose if isinstance(pose, dict) else None

    def _ramp_settings(self) -> dict[str, Any]:
        config = self._config.ramp
        if config is None:
            return {"ramp_enabled": False, "ramp_speed": None, "ramp_max_s": None}
        return {"ramp_enabled": True, "ramp_speed": config.speed, "ramp_max_s": config.max_s}

    def _phase_label(self, status: Any) -> str:
        live = self._live
        waiting = self._patrol_wait_label()
        if waiting is not None:
            return waiting
        if live.final_state is not None:
            return FINAL_LABELS[live.final_state]
        if live.inspecting:
            return "INSPECCIÓN"
        if live.drive_started is not None and live.drive_ended is None:
            if live.motion_label == "RAMP":
                return "RAMPA"
            return "OBSTÁCULO" if live.motion_label == "OBSTACLE_HOLD" else "DESPLAZAMIENTO"
        if live.drive_ended is not None or status.phase.value == "SAFE_STOPPED":
            return "PARADA"
        return "ESPERA"

    def _distance_fields(self, status: Any, now: datetime) -> dict[str, Any]:
        observation = self._live.observation
        if observation is None:
            return {"distance_cm": None, "distance_state": "UNKNOWN", "distance_observed_at": None}
        snapshot = build_telemetry(
            mission=status, distance=observation, local_decision=self._live.inspection.decision,
            api_state=ApiReportState.NOT_REQUESTED, now=now, max_distance_age=MAX_DISTANCE_AGE,
        )
        return {
            "distance_cm": snapshot.distance_cm,
            "distance_state": snapshot.distance_state.value,
            "distance_observed_at": snapshot.distance_observed_at.isoformat(),
        }

    def _elapsed(self) -> float | None:
        if self._live.drive_started is None:
            return None
        end = self._live.drive_ended if self._live.drive_ended is not None else self._monotonic()
        return round(end - self._live.drive_started, 2)

    def _link_alive(self) -> bool:
        age = self._bus.heartbeat_age()
        return age is not None and age <= self._config.link_timeout_s

    def _heartbeat_age_rounded(self) -> float | None:
        age = self._bus.heartbeat_age()
        return None if age is None else round(age, 2)

    def _safe_external_stop(self, reason: str, confirmada: bool = False) -> None:
        try:
            if not self._hooks.request_external_stop(reason, confirmada=confirmada):
                self._hooks.log("no se pudo pedir la parada al supervisor externo")
        except Exception as error:
            self._hooks.log(f"petición de parada externa fallida: {type(error).__name__}")

    def _safe_supervisor(self) -> tuple[bool, str]:
        try:
            return self._hooks.supervisor_ready()
        except Exception as error:
            return False, type(error).__name__


_TRANSIENT_REASONS = ("CANCELLED", CANCELLED_AT_EXIT, "TIMEOUT", "NETWORK_ERROR", "HTTP_429")


def _is_final_entry(entry: dict[str, Any]) -> bool:
    """AVAILABLE, o UNAVAILABLE con un motivo que no se reintentaría (INVALID_RESPONSE solo si agotado)."""
    state, reason = entry["state"], str(entry.get("reason") or "")
    if state == ApiReportState.AVAILABLE.value:
        return True
    if state != ApiReportState.UNAVAILABLE.value or reason in _TRANSIENT_REASONS:
        return False
    if reason.startswith("HTTP_5") and len(reason) == 8:
        return False
    return not (reason == "INVALID_RESPONSE" and entry.get("attempts", 0) <= MAX_INVALID_RETRIES)


def _photo_name_of(result: Any) -> str | None:
    from robotica.external_report import photo_basename

    photo = getattr(result, "photo", None)
    return photo_basename(str(photo)) if photo else None


def _finite(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value))


def _api_view(result: Any) -> tuple[ApiReportState, dict[str, Any]]:
    """Convierte un ApiCallResult en (estado, dict para el panel) sin confiar en él."""
    state = str(getattr(result, "state", ""))
    reason = str(getattr(result, "reason", "") or "INVALID_RESPONSE")[:60]
    latency = _number_or_none(getattr(result, "latency_ms", None))
    report = getattr(result, "report", None)
    if state.rsplit(".", 1)[-1].upper() != "AVAILABLE" or report is None:
        return ApiReportState.UNAVAILABLE, {"reason": reason, "latency_ms": latency}
    return ApiReportState.AVAILABLE, {
        "observacion": str(getattr(report, "observacion", ""))[:500],
        "riesgo": str(getattr(report, "riesgo", ""))[:100],
        "recomendacion": str(getattr(report, "recomendacion", ""))[:500],
        "reason": reason, "latency_ms": latency,
    }


def _number_or_none(value: object) -> float | None:
    return round(float(value), 3) if _finite(value) else None


# --- resultados de la API por foto ---------------------------------------------
_REPORT_KEYS = ("observacion", "riesgo", "recomendacion")


def _photo_index(request: Any, position: int) -> int:
    index = getattr(request, "photo_index", None)
    return index if isinstance(index, int) and not isinstance(index, bool) else position


def _photo_name(request: Any) -> str | None:
    name = getattr(request, "photo_name", None)
    return name if isinstance(name, str) and name else None


def _vote_record(vote: Any, req_sha256: str | None = None) -> dict[str, Any]:
    """Resumen de un PhotoVote para el informe de misión; incluye ruta para incrustar e identificador limpio."""
    from robotica.external_report import photo_basename

    raw_path = getattr(vote, "path", None)
    path = str(raw_path) if raw_path is not None and str(raw_path) else None
    kind = str(getattr(vote, "kind", "") or "")
    reason = str(getattr(vote, "reason", "") or "") or None
    ok = kind == "clean" or getattr(vote, "decision", None) == "OK"
    problem = getattr(vote, "photo_problem", None)
    if not problem and kind in ("capture_failed", "error"):
        problem = reason
    elif not problem and reason == "IMAGEN_OSCURA":
        problem = "IMAGEN_OSCURA"
    sha = getattr(vote, "sha256", None) or req_sha256
    return {
        "index": getattr(vote, "index", 0),
        "path": path,
        "photo_name": photo_basename(path),
        "ok": bool(ok),
        "kind": kind or None,
        "category": getattr(vote, "category", None),
        "confidence": _number_or_none(getattr(vote, "confidence", None)),
        "reason": reason,
        "photo_problem": str(problem) if problem else None,
        "latency_ms": _number_or_none(getattr(vote, "latency_ms", None)),
        "sha256": str(sha) if isinstance(sha, str) and sha else None,
    }


def _new_photo_entry(position: int, request: Any) -> dict[str, Any]:
    """Entrada de una foto; las claves con «_» son internas y no salen en la instantánea."""
    return {"photo_index": _photo_index(request, position), "photo_name": _photo_name(request),
            "state": ApiReportState.PENDING.value, "reason": None, "latency_ms": None, "report": None,
            "attempts": 0, "reported_at": None, "_view": None, "_next_at": None}


def _photo_fields(state: ApiReportState, view: dict[str, Any] | None, attempts: int,
                  next_at: float | None) -> dict[str, Any]:
    view = view or {}
    report = {key: view[key] for key in _REPORT_KEYS if key in view} if state is ApiReportState.AVAILABLE else None
    return {"state": state.value, "reason": view.get("reason"), "latency_ms": view.get("latency_ms"),
            "report": report or None, "attempts": attempts, "reported_at": view.get("reported_at"),
            "_view": view or None, "_next_at": next_at if state is ApiReportState.RETRYING else None}


def _public_entry(entry: dict[str, Any]) -> dict[str, Any]:
    public = {key: value for key, value in entry.items() if not key.startswith("_")}
    if public.get("report"):
        public["report"] = dict(public["report"])
    return public


def _summarize(entries: list[dict[str, Any]]) -> tuple[ApiReportState, dict[str, Any] | None, float | None]:
    """(estado, informe para ``api_report``, próximo reintento) del conjunto de fotos de la ronda.

    RETRYING si una foto espera reintento; PENDING si falta alguna; AVAILABLE si
    llegaron todas; PARTIAL si llegaron algunas; UNAVAILABLE si ninguna. El informe
    es el de la primera foto disponible o, si no hay, el del último resultado conocido.
    """
    states = [entry["state"] for entry in entries]
    retrying = next((e for e in entries if e["state"] == ApiReportState.RETRYING.value), None)
    available = [e for e in entries if e["state"] == ApiReportState.AVAILABLE.value]
    finished = [e for e in entries if e["_view"] is not None]
    view = (available or finished[-1:] or [{"_view": None}])[0]["_view"]
    if retrying is not None:
        return ApiReportState.RETRYING, dict(retrying["_view"] or {}) or None, retrying["_next_at"]
    if ApiReportState.PENDING.value in states:
        state = ApiReportState.PENDING
    elif len(available) == len(entries):
        state = ApiReportState.AVAILABLE
    elif available:
        state = ApiReportState.PARTIAL
    else:
        state = ApiReportState.UNAVAILABLE
    return state, (dict(view) if view else None), None
