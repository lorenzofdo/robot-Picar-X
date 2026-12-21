"""Inspección bajo demanda del modo MANDO: guarda el último JPEG, IA local y, si se pide, API externa.

Un único trabajo a la vez (hilo daemon). El resultado es JSON-seguro y NUNCA lleva la clave de la
API: el ``ApiConfig`` solo vive dentro de ``send_report`` y los fallos se resumen con códigos.
Todo lo externo (clasificador, carga de configuración, envío, registro) es inyectable.

Contención de gasto y disco: entre dos inspecciones con API debe pasar ``API_COOLDOWN_S``
(``ENFRIAMIENTO``) y el directorio de capturas conserva como mucho ``MAX_PHOTOS`` fotos propias
(se borran las más antiguas).
"""

from __future__ import annotations

import logging
import re
import threading
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Callable

LOGGER = logging.getLogger(__name__)
DEFAULT_OUT_DIR = Path("capturas/mando")
STATION_ID = "mando"
MISSION_STATE = "MANDO"
DISTANCE_MAX_AGE = timedelta(seconds=30)
MAX_TEXT_CHARS = 600
API_COOLDOWN_S = 10.0
MAX_PHOTOS = 200
_PHOTO_NAME = re.compile(r"(\d{8}-\d{6})(?:-(\d+))?")
DECISION_NO_MODEL = "SIN_MODELO"
_NO_MODEL_REASONS = ("MODEL_MISSING", "MODEL_ERROR", "LABELS_INVALID")

LatestJpeg = Callable[[], "tuple[int, bytes] | None"]


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


def _default_classify(model_dir: Path | None) -> Callable[[Path], Any] | None:
    if model_dir is None:
        return None

    def classify(photo: Path) -> Any:
        from robotica.local_inference import classify_photo  # noqa: PLC0415

        return classify_photo(model_dir, photo)

    return classify


def _default_api_config() -> Any:
    from robotica.external_client import load_api_config  # noqa: PLC0415

    return load_api_config()


def _short(value: object) -> str:
    return str(value)[:MAX_TEXT_CHARS]


class Inspector:
    def __init__(self, latest_jpeg: LatestJpeg, *, read_distance: Callable[[], float | None],
                 out_dir: Path = DEFAULT_OUT_DIR, model_dir: Path | None = None,
                 classify: Callable[[Path], Any] | None = None,
                 load_config: Callable[[], Any] = _default_api_config,
                 build_request: Callable[..., Any] | None = None,
                 send: Callable[..., Any] | None = None,
                 api_log: Callable[..., Any] | None = None,
                 clock: Callable[[], datetime] = _utc_now, run_inline: bool = False,
                 monotonic: Callable[[], float] = time.monotonic, api_cooldown_s: float = API_COOLDOWN_S,
                 max_photos: int = MAX_PHOTOS) -> None:
        self._latest_jpeg, self._read_distance = latest_jpeg, read_distance
        self._out_dir = Path(out_dir)
        self._classify = classify if classify is not None else _default_classify(model_dir)
        self._load_config, self._build, self._send, self._api_log = load_config, build_request, send, api_log
        self._clock, self._inline = clock, run_inline
        self._lock = threading.Lock()
        self._state: dict[str, Any] | None = None
        self._photo: Path | None = None
        self._seq = 0
        self._busy = False
        self._monotonic, self._cooldown_s, self._max_photos = monotonic, api_cooldown_s, max(1, int(max_photos))
        self._last_api_at: float | None = None
        self._thread: threading.Thread | None = None

    # --- consulta ---
    def api_available(self) -> bool:
        try:
            return self._load_config() is not None
        except Exception:  # noqa: BLE001 - configuración inválida = no disponible
            return False

    def state(self) -> dict[str, Any] | None:
        with self._lock:
            return None if self._state is None else dict(self._state)

    def photo_path(self) -> Path | None:
        with self._lock:
            return self._photo

    def photo_bytes(self) -> bytes | None:
        path = self.photo_path()
        if path is None:
            return None
        try:
            return path.read_bytes()
        except OSError:
            return None

    def wait(self, timeout: float = 5.0) -> None:
        thread = self._thread
        if thread is not None:
            thread.join(timeout)

    # --- orden ---
    def start(self, use_api: bool) -> tuple[bool, str]:
        """(aceptada, motivo). Rechaza si ya hay una inspección en curso o aún no hay imagen."""
        with self._lock:
            if self._busy:
                return False, "YA_EN_CURSO"
            latest = self._latest_jpeg()
            if latest is None:
                return False, "SIN_IMAGEN"
            now = self._monotonic()
            if use_api and self._last_api_at is not None and now - self._last_api_at < self._cooldown_s:
                return False, "ENFRIAMIENTO"
            if use_api:
                self._last_api_at = now
            self._busy = True
            self._seq += 1
            seq = self._seq
            self._state = {"estado": "EN_CURSO", "hora": self._clock().isoformat(), "motivo": "EN_CURSO",
                           "local": None, "api": None, "seq": seq}
        if self._inline:
            self._job(latest[1], bool(use_api), seq)
        else:
            self._thread = threading.Thread(target=self._job, args=(latest[1], bool(use_api), seq),
                                            name="teleop-inspect", daemon=True)
            self._thread.start()
        return True, "EN_CURSO"

    # --- trabajo ---
    def _job(self, jpeg: bytes, use_api: bool, seq: int) -> None:
        result: dict[str, Any]
        try:
            result = self._run(jpeg, use_api, seq)
        except Exception as error:  # noqa: BLE001 - red de seguridad; sin detalle que pueda filtrar nada
            LOGGER.warning("Inspección del mando: error %s", type(error).__name__)
            result = {**(self.state() or {}), "estado": "FALLO", "motivo": f"ERROR:{type(error).__name__}"}
        with self._lock:
            self._state = result
            self._busy = False

    def _run(self, jpeg: bytes, use_api: bool, seq: int) -> dict[str, Any]:
        now = self._clock()
        path = self._save(jpeg, now)
        with self._lock:
            self._photo = path
        local_raw = self._classify_photo(path)
        local = self._local_dict(local_raw)
        api = self._api_part(use_api, path, local_raw, now)
        return {"estado": "LISTA", "hora": now.isoformat(), "motivo": "OK", "local": local,
                "api": api, "seq": seq}

    def _save(self, jpeg: bytes, now: datetime) -> Path:
        self._out_dir.mkdir(parents=True, exist_ok=True)
        stamp = now.astimezone().strftime("%Y%m%d-%H%M%S")
        path = self._out_dir / f"{stamp}.jpg"
        counter = 1
        while path.exists():
            path = self._out_dir / f"{stamp}-{counter}.jpg"
            counter += 1
        path.write_bytes(jpeg)
        self._prune_photos(keep=path)
        return path

    def _prune_photos(self, *, keep: Path) -> None:
        """Borra las fotos más antiguas de este directorio por encima del tope (solo nombres propios)."""
        ours: list[tuple[tuple[str, int], Path]] = []
        for candidate in self._out_dir.glob("*.jpg"):
            match = _PHOTO_NAME.fullmatch(candidate.stem)
            if match is not None:
                ours.append(((match.group(1), int(match.group(2) or 0)), candidate))
        ours.sort(key=lambda item: item[0])
        for _key, old in ours[:max(0, len(ours) - self._max_photos)]:
            if old == keep:
                continue
            try:
                old.unlink()
            except OSError as error:
                LOGGER.warning("Inspección del mando: no se pudo borrar una foto antigua (%s)", type(error).__name__)

    def _classify_photo(self, path: Path) -> Any:
        if self._classify is None:
            return None
        try:
            return self._classify(path)
        except Exception as error:  # noqa: BLE001
            LOGGER.warning("Inspección del mando: IA local falló (%s)", type(error).__name__)
            return None

    @staticmethod
    def _local_dict(raw: Any) -> dict[str, Any]:
        if raw is None:
            return {"decision": DECISION_NO_MODEL, "categoria": None, "confianza": 0.0,
                    "latencia_ms": 0.0, "motivo": "sin modelo local"}
        reason = _short(getattr(raw, "reason", ""))
        decision = _short(getattr(raw, "decision", ""))
        if reason.split(":", 1)[0] in _NO_MODEL_REASONS:
            decision = DECISION_NO_MODEL
        return {"decision": decision, "categoria": getattr(raw, "category", None),
                "confianza": round(float(getattr(raw, "confidence", 0.0)), 4),
                "latencia_ms": round(float(getattr(raw, "latency_ms", 0.0)), 1), "motivo": reason}

    # --- API externa ---
    def _api_part(self, use_api: bool, path: Path, local_raw: Any, now: datetime) -> dict[str, str]:
        if not use_api:
            return {"estado": "NO_PEDIDA", "texto": ""}
        try:
            config = self._load_config()
        except Exception:  # noqa: BLE001 - el mensaje podría mencionar variables; no se muestra
            return {"estado": "FALLO", "texto": "configuración de la API inválida"}
        if config is None:
            return {"estado": "SIN_CLAVE", "texto": "falta la configuración UAX_API_*"}
        return self._call_api(config, path, local_raw, now)

    def _call_api(self, config: Any, path: Path, local_raw: Any, now: datetime) -> dict[str, str]:
        built = self._build_request(path, local_raw, now)
        if built is None or not getattr(built, "ok", False):
            reason = "sin distancia válida" if built is None else _short(getattr(built, "reason", ""))
            return {"estado": "FALLO", "texto": reason}
        send = self._send or _default_send
        result = send(built.request, config)
        self._record(built.request, result, config, now)
        report = getattr(result, "report", None)
        if getattr(result, "state", "") == "AVAILABLE" and report is not None:
            text = f"{report.observacion} | Riesgo: {report.riesgo} | {report.recomendacion}"
            return {"estado": "OK", "texto": _short(text)}
        return {"estado": "FALLO", "texto": _short(getattr(result, "reason", "ERROR"))}

    def _build_request(self, path: Path, local_raw: Any, now: datetime) -> Any:
        distance = self._read_distance()
        if not isinstance(distance, (int, float)) or isinstance(distance, bool) or distance <= 0:
            return None
        build = self._build or _default_build
        decision = getattr(local_raw, "decision", "INCIDENCIA")
        category = getattr(local_raw, "category", None)
        confidence = float(getattr(local_raw, "confidence", 0.0)) if local_raw is not None else 0.0
        return build(path, distance_cm=float(distance), local_decision=decision if decision in ("OK", "INCIDENCIA")
                     else "INCIDENCIA", local_confidence=min(1.0, max(0.0, confidence)),
                     local_category=category, now=now)

    def _record(self, request: Any, result: Any, config: Any, now: datetime) -> None:
        if self._api_log is None:
            return
        try:
            self._api_log(request, result, now=now, provider=config.provider, model=config.model)
        except Exception as error:  # noqa: BLE001 - registrar no debe romper la inspección
            LOGGER.warning("Inspección del mando: no se pudo registrar la llamada (%s)", type(error).__name__)


def _default_send(request: Any, config: Any) -> Any:
    from robotica.external_client import send_report  # noqa: PLC0415

    return send_report(request, config)


def _default_build(path: Path, *, distance_cm: float, local_decision: str, local_confidence: float,
                   local_category: str | None, now: datetime) -> Any:
    from robotica.contracts import ObservationQuality, SensorObservation  # noqa: PLC0415
    from robotica.external_report import build_report_request  # noqa: PLC0415
    from robotica.sensor_ids import ULTRASONIC_FRONT  # noqa: PLC0415

    observation = SensorObservation(ULTRASONIC_FRONT, distance_cm, "cm", now, ObservationQuality.VALID)
    return build_report_request(path, distance=observation, mission_state=MISSION_STATE,
                                local_decision=local_decision, local_confidence=local_confidence,
                                station_id=STATION_ID, now=now, max_distance_age=DISTANCE_MAX_AGE,
                                local_category=local_category)
