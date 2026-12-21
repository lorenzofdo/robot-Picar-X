"""Contrato puro de telemetría para el panel local de H3.

Solo normaliza estados ya observados; no abre red, no lee la HAT ni emite
órdenes. ``TelemetryRecorder`` es lo único que escribe archivos (un registro
JSON Lines acotado, que nunca afecta al control). Una instantánea ``SAFE_STOPPED`` o un estado de
distancia ``FRESH`` no acreditan inmovilidad, corte físico, autorización humana
ni una frecuencia real de actualización del panel.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from enum import Enum
import json
from pathlib import Path
import re
import threading
import time
from typing import Any
from urllib.parse import quote, quote_plus

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.mission_state import MissionPhase, MissionStatus
from robotica.sensor_ids import ULTRASONIC_FRONT


class LocalDecision(str, Enum):
    """Resultado explícito de la futura inferencia local; nunca viene de la API."""

    UNKNOWN = "UNKNOWN"
    OK = "OK"
    INCIDENCIA = "INCIDENCIA"


class ApiReportState(str, Enum):
    """Disponibilidad del informe externo, separado de la decisión local."""

    NOT_REQUESTED = "NOT_REQUESTED"
    PENDING = "PENDING"
    AVAILABLE = "AVAILABLE"
    UNAVAILABLE = "UNAVAILABLE"
    RETRYING = "RETRYING"  # el envío falló por red/5xx y se reintenta en segundo plano
    PARTIAL = "PARTIAL"  # una llamada por foto: llegaron algunos informes, no todos


class DistanceState(str, Enum):
    """Cómo debe mostrar el panel la última observación frontal."""

    FRESH = "FRESH"
    STALE = "STALE"
    INVALID = "INVALID"
    UNKNOWN = "UNKNOWN"


def _require_aware_time(name: str, value: object) -> datetime:
    if not isinstance(value, datetime) or value.tzinfo is None or value.utcoffset() is None:
        raise ValueError(f"{name} debe incluir zona horaria")
    return value


def _distance_display(
    observation: SensorObservation,
    *,
    now: datetime,
    max_age: timedelta,
) -> tuple[DistanceState, float | None]:
    if observation.quality is ObservationQuality.INVALID:
        return DistanceState.INVALID, None
    if observation.quality is ObservationQuality.UNKNOWN:
        return DistanceState.UNKNOWN, None
    if observation.value is None or observation.value <= 0:
        return DistanceState.INVALID, None
    if not observation.is_fresh(max_age=max_age, now=now):
        return DistanceState.STALE, None
    return DistanceState.FRESH, float(observation.value)


@dataclass(frozen=True)
class TelemetrySnapshot:
    """Datos inmutables que un adaptador de interfaz podrá publicar sin inferir permiso.

    ``distance_cm`` solo está presente cuando ``distance_state`` es ``FRESH``.
    El panel debe conservar ``distance_observed_at`` incluso si el valor quedó
    antiguo para que quien supervise vea cuándo se midió.
    """

    recorded_at: datetime
    mission_phase: MissionPhase
    mission_reason: str
    local_link_connected: bool
    local_decision: LocalDecision
    api_state: ApiReportState
    distance_state: DistanceState
    distance_cm: float | None
    distance_quality: ObservationQuality
    distance_observed_at: datetime

    def __post_init__(self) -> None:
        _require_aware_time("recorded_at", self.recorded_at)
        _require_aware_time("distance_observed_at", self.distance_observed_at)
        if not isinstance(self.mission_phase, MissionPhase):
            raise ValueError("mission_phase debe ser MissionPhase")
        if not isinstance(self.local_link_connected, bool):
            raise ValueError("local_link_connected debe ser booleano")
        if not isinstance(self.local_decision, LocalDecision):
            raise ValueError("local_decision debe ser LocalDecision")
        if not isinstance(self.api_state, ApiReportState):
            raise ValueError("api_state debe ser ApiReportState")
        if not isinstance(self.distance_state, DistanceState):
            raise ValueError("distance_state debe ser DistanceState")
        if not isinstance(self.distance_quality, ObservationQuality):
            raise ValueError("distance_quality debe ser ObservationQuality")
        if not isinstance(self.mission_reason, str) or not self.mission_reason.strip():
            raise ValueError("mission_reason debe ser texto no vacío")
        if self.distance_state is DistanceState.FRESH:
            if not isinstance(self.distance_cm, float):
                raise ValueError("una distancia reciente requiere valor en cm")
        elif self.distance_cm is not None:
            raise ValueError("una distancia no reciente no conserva valor mostrable")


def build_telemetry(
    *,
    mission: MissionStatus,
    distance: SensorObservation,
    local_decision: LocalDecision,
    api_state: ApiReportState,
    now: datetime,
    max_distance_age: timedelta,
) -> TelemetrySnapshot:
    """Construye una vista fail-closed de estado, enlace, decisión y distancia.

    La función no cambia la misión ni interpreta una respuesta externa como
    decisión local. Un dato futuro, antiguo o de calidad no válida nunca sale
    como una distancia actual.
    """
    _require_aware_time("now", now)
    if not isinstance(mission, MissionStatus):
        raise ValueError("mission debe ser MissionStatus")
    if not isinstance(distance, SensorObservation):
        raise ValueError("distance debe ser SensorObservation")
    if not isinstance(local_decision, LocalDecision):
        raise ValueError("local_decision debe ser LocalDecision")
    if not isinstance(api_state, ApiReportState):
        raise ValueError("api_state debe ser ApiReportState")
    if not isinstance(max_distance_age, timedelta) or max_distance_age <= timedelta(0):
        raise ValueError("max_distance_age debe ser un timedelta positivo")
    if distance.sensor_id != ULTRASONIC_FRONT:
        raise ValueError(f"distance debe venir de {ULTRASONIC_FRONT}")
    if distance.unit != "cm":
        raise ValueError("distance debe estar en cm")

    distance_state, distance_cm = _distance_display(distance, now=now, max_age=max_distance_age)
    return TelemetrySnapshot(
        recorded_at=now,
        mission_phase=mission.phase,
        mission_reason=mission.reason,
        local_link_connected=mission.local_link_connected,
        local_decision=local_decision,
        api_state=api_state,
        distance_state=distance_state,
        distance_cm=distance_cm,
        distance_quality=distance.quality,
        distance_observed_at=distance.observed_at,
    )


# --- registro de telemetría en disco -------------------------------------------
RECORD_INTERVAL_S = 0.25  # 4 Hz (el requisito es >= 2 Hz)
RECORD_REST_S = 60.0  # muestreo en reposo tras acabar la ronda
RECORD_MAX_BYTES = 8 * 1024 * 1024
_SECRET_KEY_PARTS = ("token", "clave", "secret", "password", "authorization", "api_key", "apikey")
_ABSOLUTE_PATH = re.compile(r"(?:[A-Za-z]:\\|/home/|/root/|/run/|/tmp/|/usr/|/etc/|file://)")
_DROP: Any = object()


def _secret_forms(secrets: Sequence[str]) -> tuple[str, ...]:
    forms: list[str] = []
    for secret in secrets:
        if not isinstance(secret, str) or not secret:
            continue
        for form in (secret, quote(secret, safe=""), quote_plus(secret)):
            if form and form not in forms:
                forms.append(form)
    return tuple(forms)


def sanitize_sample(value: Any, secrets: Sequence[str] = ()) -> Any:
    """Copia del snapshot sin claves secretas, sin rutas (en cualquier posición) y sin los textos de ``secrets``.

    Los ``Path`` y objetos desconocidos se convierten a ``str`` antes de sanear;
    también se comparan las formas URL-codificadas de cada secreto.
    """
    return _sanitize(value, _secret_forms(secrets))


def _sanitize(value: Any, forms: tuple[str, ...]) -> Any:
    if isinstance(value, Mapping):
        clean = {}
        for key, item in value.items():
            name = str(key).lower()
            if any(part in name for part in _SECRET_KEY_PARTS):
                continue
            cleaned = _sanitize(item, forms)
            if cleaned is not _DROP:
                clean[str(key)] = cleaned
        return clean
    if isinstance(value, (list, tuple)):
        return [item for item in (_sanitize(i, forms) for i in value) if item is not _DROP]
    if value is None or isinstance(value, (bool, int, float)):
        return value
    text = value if isinstance(value, str) else str(value)
    if (_ABSOLUTE_PATH.search(text) or _ABSOLUTE_PATH.search(text.replace("\\", "/"))
            or any(form in text for form in forms)):
        return _DROP
    return text


class TelemetryRecorder:
    """Escribe el snapshot publicado a >= 2 Hz en ``<dir>/mision_<AAAAMMDD-HHMMSS>_r<k>.jsonl``.

    Un hilo daemon lee ``source()`` (el último snapshot publicado, seguro entre
    hilos) mientras dura la ronda y hasta ``rest_s`` después; al cerrar el
    archivo añade ``{"resumen": {...}}`` con nº de muestras, intervalo medio y
    máximo entre muestras y la duración de cada fase (``phase_label``). La
    escritura está acotada por ``max_bytes``; un fallo se registra una vez y
    se ignora: jamás lanza hacia quien llama ni toca el control.

    ``source()`` y la E/S a disco ocurren siempre fuera de ``_lock``: el hilo de
    la misión (``start_round``/``end_round``) solo cambia estado en memoria.
    """

    def __init__(self, directory: Path | str, source: Callable[[], Mapping[str, Any]], *,
                 interval_s: float = RECORD_INTERVAL_S, rest_s: float = RECORD_REST_S,
                 max_bytes: int = RECORD_MAX_BYTES, secrets: Sequence[str] = (),
                 log: Callable[[str], None] = lambda message: None,
                 wall_clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
                 monotonic: Callable[[], float] = time.monotonic) -> None:
        self._dir = Path(directory)
        self._source = source
        self._interval = max(0.02, float(interval_s))
        self._rest = max(0.0, float(rest_s))
        self._max_bytes = int(max_bytes)
        self._secrets = tuple(s for s in secrets if isinstance(s, str) and s)
        self._log = log
        self._wall = wall_clock
        self._mono = monotonic
        self._stamp = wall_clock().strftime("%Y%m%d-%H%M%S")
        self._lock = threading.Lock()  # solo estado en memoria
        self._io_lock = threading.Lock()  # serializa la E/S a disco
        self._pending: list[tuple[Path, str]] = []
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._failed = False
        self._final_sample = False
        self._reset(None)

    def _reset(self, path: Path | None) -> None:
        self._path = path
        self._round = 0
        self._bytes = 0
        self._times: list[float] = []
        self._phases: list[list[Any]] = []  # [etiqueta, inicio]
        self._ended_at: float | None = None
        self._full = False
        self._patrol: Any = None  # última «patrulla» vista en las muestras
        self._floor: Any = None  # última «vigilancia» vista (residuos en ruta, salud de la cámara)
        self._odometry: Any = None  # última «odometria» vista (estimada)

    @property
    def stamp(self) -> str:
        """Marca ``%Y%m%d-%H%M%S`` de los archivos; la misión la usa como ``mission_id``."""
        return self._stamp

    @property
    def ok(self) -> bool:
        """False cuando la escritura falló y el registro se desactivó."""
        return not self._failed

    # --- ciclo de vida (lo llama la misión; nunca espera a disco) ---
    def start_round(self, number: int) -> None:
        with self._lock:
            self._close_file()
            self._reset(self._dir / f"mision_{self._stamp}_r{int(number)}.jsonl")
            self._round = int(number)
            self._final_sample = False
            self._ensure_thread()
        self._wake.set()  # primera muestra inmediata, tomada por el hilo

    def end_round(self) -> None:
        with self._lock:
            if self._path is None:
                return
            self._ended_at = self._mono()
            self._final_sample = True
        self._wake.set()

    def close(self) -> None:
        self._stop.set()
        self._wake.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(1.0)
        with self._lock:
            self._close_file()
        self._flush()

    # --- hilo ---
    def _ensure_thread(self) -> None:
        if self._thread is None and not self._stop.is_set():
            self._thread = threading.Thread(target=self._run, name="telemetry-recorder", daemon=True)
            self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            self._wake.wait(self._interval)
            self._wake.clear()
            if self._stop.is_set():
                break
            self._tick()
            self._flush()

    def _tick(self) -> None:
        with self._lock:
            path = self._path
            if path is None:
                return
            final = self._final_sample
            self._final_sample = False
            if (not final and self._ended_at is not None
                    and self._mono() - self._ended_at >= self._rest):
                self._close_file()
                return
            if self._full:
                return
        self._sample(path)

    def _sample(self, path: Path) -> None:
        """Construye la línea sin cerrojo (``source()`` puede tardar) y la encola bajo cerrojo."""
        try:
            snapshot = sanitize_sample(dict(self._source()), self._secrets)
            now = self._mono()
            line = json.dumps({"logged_at": self._wall().isoformat(), **snapshot},
                              ensure_ascii=False, default=str, separators=(",", ":")) + "\n"
        except Exception as error:
            self._fail(error)
            return
        with self._lock:
            if self._path is not path or self._full:
                return  # la ronda cambió mientras se construía la muestra
            if self._bytes + len(line) > self._max_bytes:
                self._full = True
                self._log("registro de telemetría lleno: no se añaden más muestras")
                return
            self._bytes += len(line)
            self._pending.append((path, line))
            self._times.append(now)
            if isinstance(snapshot.get("patrulla"), dict):
                self._patrol = snapshot["patrulla"]
            if isinstance(snapshot.get("vigilancia"), dict):
                self._floor = snapshot["vigilancia"]
            if isinstance(snapshot.get("odometria"), dict):
                self._odometry = snapshot["odometria"]
            label = snapshot.get("phase_label")
            if not self._phases or self._phases[-1][0] != label:
                self._phases.append([label, now])

    def _fail(self, error: Exception) -> None:
        if not self._failed:
            self._failed = True
            reason = f"{type(error).__name__}: {' '.join(str(error).split())[:60]}".rstrip(": ")
            self._log(f"AVISO: la telemetría ha dejado de guardarse ({reason}); la misión sigue")

    def _close_file(self) -> None:
        """Con ``_lock``: encola el resumen y deja el registro en reposo."""
        if self._path is None:
            return
        try:
            line = json.dumps({"resumen": self._summary()}, ensure_ascii=False) + "\n"
            self._pending.append((self._path, line))
        except Exception as error:
            self._fail(error)
        self._reset(None)

    def _flush(self) -> None:
        """Escribe lo encolado, sin ``_lock`` (la E/S lenta no frena a la misión)."""
        with self._io_lock:
            with self._lock:
                batch, self._pending = self._pending, []
            for path, line in batch:
                if self._failed:
                    continue
                try:
                    path.parent.mkdir(parents=True, exist_ok=True)
                    with path.open("a", encoding="utf-8", newline="\n") as handle:
                        handle.write(line)
                except Exception as error:
                    self._fail(error)

    def _summary(self) -> dict[str, Any]:
        gaps = [(b - a) * 1000.0 for a, b in zip(self._times, self._times[1:])]
        last = self._times[-1] if self._times else 0.0
        phases = []
        for index, (label, start) in enumerate(self._phases):
            end = self._phases[index + 1][1] if index + 1 < len(self._phases) else last
            phases.append({"fase": label, "duracion_s": round(max(0.0, end - start), 2)})
        summary = {
            "ronda": self._round, "muestras": len(self._times),
            "intervalo_medio_ms": round(sum(gaps) / len(gaps), 1) if gaps else None,
            "intervalo_max_ms": round(max(gaps), 1) if gaps else None,
            "fases": phases,
        }
        if self._patrol is not None:
            summary["patrulla"] = self._patrol
        if self._floor is not None:
            summary["vigilancia"] = self._floor
        if self._odometry is not None:
            summary["odometria"] = self._odometry
        return summary
