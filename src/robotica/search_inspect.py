"""Inspección de un candidato a residuo: foto, modelo local y juez (local + API) sin bloquear.

El trabajo lento (guardar el JPEG, inferencia local y consulta a la API) corre en un hilo para
que el bucle de control siga vigilando la parada. ``poll`` lo recoge en el hilo de control, donde
se anota la incidencia. Con timeout o fallo total se anota una incidencia DUDOSA (mejor un falso
aviso que basura olvidada). Nada de aquí mueve el robot.
"""

from __future__ import annotations

import logging
import math
import threading
from collections.abc import Callable
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from robotica.camera_grabber import Frame
from robotica.doubt_judge import API_FAILED, SOURCE_LOCAL, DoubtPolicy, Verdict, judge, residue_score
from robotica.floor_projection import CameraCalibration
from robotica.residue_locator import FrameSighting, MapPose, locate_in_frame

LOGGER = logging.getLogger(__name__)
DEFAULT_TIMEOUT_S = 14.0
MAX_REASON = 64  # tope de la etiqueta de motivo de IncidentLog
METHOD_PROJECTION, METHOD_ROBOT_POSE = "proyeccion", "pose_robot"
DEFAULT_ODOMETRY_UNCERTAINTY_CM = 10.0
RESIDUE_AHEAD_CM = 65.0  # igual que search_types.RESIDUE_AHEAD_CM (no se importa: ciclo); lo vigila un test
ROBOT_POSE_UNCERTAINTY_CM = 60.0  # la basura está a 25-90 cm por delante del robot (RESIDUE_AHEAD_CM)


@dataclass(frozen=True)
class InspectOutcome:
    marked: bool
    verdict: Verdict | None
    incident_id: str | None
    photo: Path | None
    keep_moving: bool
    api_failed: bool
    note: str
    residue_xy: tuple[float, float] | None = None  # posición estimada de la basura (None: solo hay pose del robot)


@dataclass
class _Work:
    started: float
    done: threading.Event
    pose: tuple[float, float, float]
    aim: tuple[float, float] | None = None  # (pan, tilt) de la cámara al tomar el fotograma
    sighting: FrameSighting | None = None
    photo: Path | None = None
    local: Any = None
    verdict: Verdict | None = None
    error: str | None = None
    floor_doubt: bool = False  # duda de suelo local al empezar: ningún veredicto la levanta


class Inspector:
    def __init__(self, *, photo_dir: Path, save_photo: Callable[[Frame, Path], None],
                 classify_photo: Callable[[Path], Any], incident_log: Any, zones: Any, station_id: str,
                 monotonic: Callable[[], float], api_config: Any = None, send: Callable | None = None,
                 api_log: Any = None, policy: DoubtPolicy = DoubtPolicy(), timeout_s: float = DEFAULT_TIMEOUT_S,
                 suppress: Callable[[tuple[float, float, float]], str | None] | None = None,
                 wall_clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
                 judge_fn: Callable[..., Verdict] = judge, inline: bool = False,
                 on_incident: Callable[[str, str | None, str, tuple[str, ...]], Any] | None = None,
                 calibration: CameraCalibration | None = None, calibration_error_cm: float = 0.0,
                 odometry_uncertainty_cm: float = DEFAULT_ODOMETRY_UNCERTAINTY_CM,
                 aim_provider: Callable[[], tuple[float, float] | None] | None = None) -> None:
        self._photo_dir, self._save, self._classify = Path(photo_dir), save_photo, classify_photo
        self._log, self._zones, self._station = incident_log, zones, station_id
        self._api_config, self._send, self._api_log = api_config, send, api_log
        self._policy, self._timeout, self._suppress = policy, timeout_s, suppress
        self._mono, self._wall, self._judge = monotonic, wall_clock, judge_fn
        self._work: _Work | None = None
        self._orphan: threading.Thread | None = None  # hilo de una inspección que venció y sigue vivo
        self._counter = 0
        self._on_incident = on_incident
        self._inline = inline  # solo pruebas deterministas: sin hilo
        self._calibration, self._calibration_error = calibration, calibration_error_cm
        self._odometry_uncertainty, self._aim_provider = odometry_uncertainty_cm, aim_provider

    @property
    def busy(self) -> bool:
        return self._work is not None or (self._orphan is not None and self._orphan.is_alive())

    @property
    def api_expected(self) -> bool:
        return self._api_config is not None

    def set_suppress(self, suppress: Callable[[tuple[float, float, float]], str | None] | None) -> None:
        """Política de supresión de incidencias repetidas (la pone el runner)."""
        self._suppress = suppress

    def set_on_incident(self, callback: Callable[[str, str | None, str, tuple[str, ...]], Any] | None) -> None:
        """Callback (id, categoría, zona, responsables) al anotar una incidencia; debe ser no bloqueante."""
        self._on_incident = callback

    def set_calibration(self, calibration: CameraCalibration | None, error_cm: float = 0.0) -> None:
        """Calibración cámara-suelo (None: se anota la pose del robot)."""
        self._calibration, self._calibration_error = calibration, error_cm

    def set_aim_provider(self, provider: Callable[[], tuple[float, float] | None] | None) -> None:
        """Quién dice el (pan, tilt) actual de la cámara si ``start`` no recibe ``aim``."""
        self._aim_provider = provider

    def recorded_locations(self) -> list[tuple[float, float, float]]:
        """Poses (x, y, rumbo) tales que ``_projected(pose)`` del runner da la posición de cada residuo abierto.

        Con ubicación proyectada la posición ya ES la de la basura: se devuelve la pose «retrasada»
        RESIDUE_AHEAD_CM para que la proyección del runner la deje donde está. Con pose del robot, tal cual.
        """
        spots = []
        for incident in self._log.load().pending():
            loc = incident.location
            if not loc or not all(isinstance(loc.get(k), (int, float)) for k in ("x_cm", "y_cm", "rumbo_deg")):
                continue
            pose = (float(loc["x_cm"]), float(loc["y_cm"]), float(loc["rumbo_deg"]))
            spots.append(pose_for_residue(pose[:2], pose[2]) if loc.get("metodo") == METHOD_PROJECTION else pose)
        return spots

    def start(self, frame: Frame | None, pose: tuple[float, float, float], *, distance_cm: float | None,
              floor_doubt: bool = False, aim: tuple[float, float] | None = None) -> None:
        if self.busy:
            raise RuntimeError("ya hay una inspección en curso")
        self._counter += 1
        path = self._photo_dir / f"busqueda-{self._wall():%Y%m%dT%H%M%S}-{self._counter:03d}.jpg"
        work = _Work(self._mono(), threading.Event(), pose, aim=self._current_aim(aim), floor_doubt=floor_doubt)
        self._work = work
        args = (work, frame, path, distance_cm, floor_doubt)
        if self._inline:
            self._run(*args)
            return
        self._thread = threading.Thread(target=self._run, args=args, name="busqueda-inspeccion", daemon=True)
        self._thread.start()

    def _current_aim(self, aim: tuple[float, float] | None) -> tuple[float, float] | None:
        if aim is None and self._aim_provider is not None:
            try:
                aim = self._aim_provider()
            except Exception as error:  # noqa: BLE001 - sin cámara conocida se usa la pose del robot
                LOGGER.warning("no se pudo leer el apuntado de la cámara: %s", type(error).__name__)
                return None
        if aim is None or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in aim):
            return None
        return float(aim[0]), float(aim[1])

    def _estimate(self, work: _Work, frame: Frame) -> None:
        """Proyecta la basura al suelo (en el hilo de inspección). Sin calibración o apuntado: no hay estimación."""
        if self._calibration is None or work.aim is None:
            return
        try:
            x, y, heading = work.pose
            work.sighting = locate_in_frame(
                frame, getattr(work.local, "box", None), work.aim[0], work.aim[1], MapPose(x, y, heading),
                self._calibration, calibration_error_cm=self._calibration_error,
                odometry_uncertainty_cm=self._odometry_uncertainty)
        except Exception as error:  # noqa: BLE001 - la estimación es accesoria: nunca impide anotar
            LOGGER.warning("proyección de la basura fallida: %s", type(error).__name__)

    def _run(self, work: _Work, frame: Frame | None, path: Path, distance_cm: float | None, floor_doubt: bool) -> None:
        try:
            if frame is None:
                raise RuntimeError("sin fotograma de la cámara")
            path.parent.mkdir(parents=True, exist_ok=True)
            self._save(frame, path)
            work.photo = path
            work.local = self._classify(path)
            self._estimate(work, frame)
            context: dict[str, Any] = {"distance_cm": distance_cm, "station_id": self._station,
                                       "now": self._wall(), "api_log": self._api_log}
            kwargs = {"send": self._send} if self._send is not None else {}
            try:
                work.verdict = self._judge(work.local, image_path=path, floor_doubt=floor_doubt, context=context,
                                           policy=self._policy, api_config=self._api_config, **kwargs)
            except Exception as error:  # noqa: BLE001 - un fallo del juez cuenta como API_FALLO y decide el local
                LOGGER.warning("el juez falló (%s): decide el modelo local", type(error).__name__)
                local_only = self._judge(work.local, image_path=path, floor_doubt=floor_doubt, context=context,
                                         policy=self._policy, api_config=None)
                work.verdict = replace(local_only, api_state=API_FAILED, api_detail=f"EXCEPCION_{type(error).__name__}",
                                       source=SOURCE_LOCAL)
        except Exception as error:  # noqa: BLE001 - un fallo aquí nunca debe tumbar el control
            work.error = type(error).__name__  # solo el tipo: el texto crudo puede traer rutas o datos
            LOGGER.warning("inspección fallida: %s", work.error)
        finally:
            work.done.set()

    def poll(self) -> InspectOutcome | None:
        work = self._work
        if work is None:
            return None
        timed_out = not work.done.is_set()
        if timed_out and self._mono() - work.started < self._timeout:
            return None
        self._work = None
        if timed_out:
            self._orphan = getattr(self, "_thread", None)  # no se inicia otra mientras siga viva
        return self._finish(work, timed_out)

    def _finish(self, work: _Work, timed_out: bool) -> InspectOutcome:
        verdict = work.verdict
        note = ""
        if timed_out and work.local is not None:
            local_only = self._judge(work.local, image_path=work.photo or Path("."), floor_doubt=work.floor_doubt,
                                     policy=self._policy, api_config=None)
            verdict = replace(local_only, api_state=API_FAILED, api_detail="TIMEOUT_INSPECCION", source=SOURCE_LOCAL)
            note = "tiempo de inspección agotado: decide el modelo local"
        if verdict is None:
            note = note or f"inspección sin veredicto ({'TIMEOUT' if timed_out else work.error})"
            # Sin veredicto tampoco se levanta la duda de suelo (igual que judge: keep_moving solo restringe).
            verdict = Verdict(mark=True, category=None, keep_moving=not work.floor_doubt, source=SOURCE_LOCAL,
                              api_state=API_FAILED,
                              api_text=None, reason=note, dubious=True, api_detail="SIN_VEREDICTO")
        api_failed = self.api_expected and verdict.api_state == API_FAILED
        if not verdict.mark:
            return InspectOutcome(False, verdict, None, work.photo, verdict.keep_moving, api_failed, note)
        return self._record(work, verdict, api_failed, note)

    def _record(self, work: _Work, verdict: Verdict, api_failed: bool, note: str) -> InspectOutcome:
        x, y, heading = work.pose
        location, residue_xy = self._location(work)
        if self._suppress is not None:
            # el runner proyecta la pose hacia delante: con estimación se le da la pose equivalente
            reason = self._suppress(pose_for_residue(residue_xy, heading) if residue_xy else work.pose)
            if reason is not None:
                return InspectOutcome(False, verdict, None, work.photo, verdict.keep_moving, api_failed,
                                      f"incidencia suprimida: {reason}")
        zone, assignees = self._zones.locate(*(residue_xy or (x, y)))
        score = residue_score(work.local) if work.local is not None else None
        confidence = score if score is not None else (verdict.api_confidence or 0.5)
        result = self._log.record(
            decision="INCIDENCIA", confidence=confidence, category=verdict.category,
            reason=f"{verdict.decision_label}: {verdict.reason}"[:MAX_REASON], station_id=self._station,
            now=self._wall(), photo=work.photo, model_sha256=getattr(work.local, "model_sha256", None),
            location=location,
            api_report=verdict.api_report(), origin="busqueda", zone=zone, assignees=tuple(assignees),
            verdict_source=verdict.source)
        if not result.ok:
            LOGGER.error("no se pudo anotar la incidencia: %s", result.reason)
            return InspectOutcome(False, verdict, None, work.photo, verdict.keep_moving, api_failed,
                                  f"incidencia no anotada: {result.reason}")
        self._announce(result.incident.incident_id, verdict.category, zone, tuple(assignees))
        return InspectOutcome(True, verdict, result.incident.incident_id, work.photo, verdict.keep_moving,
                              api_failed, note, residue_xy)

    @staticmethod
    def _location(work: _Work) -> tuple[dict, tuple[float, float] | None]:
        """Ubicación a anotar y posición de la basura (None si solo se conoce la pose del robot).

        x_cm/y_cm es donde dibuja la app: la basura si hay proyección; si no, la pose del robot.
        """
        x, y, heading = work.pose
        robot = {"x_cm": x, "y_cm": y, "rumbo_deg": heading}
        sighting = work.sighting
        if sighting is None:
            return {**robot, "fuente": "estimada", "metodo": METHOD_ROBOT_POSE,
                    "incertidumbre_cm": ROBOT_POSE_UNCERTAINTY_CM, "robot": robot}, None
        return {"x_cm": sighting.x_cm, "y_cm": sighting.y_cm, "rumbo_deg": heading, "fuente": "estimada",
                "metodo": METHOD_PROJECTION, "incertidumbre_cm": sighting.uncertainty_cm,
                "ancla": sighting.anchor, "robot": robot}, (sighting.x_cm, sighting.y_cm)

    def _announce(self, incident_id: str, category: str | None, zone: str, assignees: tuple[str, ...]) -> None:
        if self._on_incident is None:
            return
        try:
            self._on_incident(incident_id, category, zone, assignees)
        except Exception as error:  # noqa: BLE001 - el aviso es accesorio: jamás tumba el control
            LOGGER.warning("el aviso de la incidencia falló: %s", type(error).__name__)


def pose_for_residue(xy: tuple[float, float], heading_deg: float) -> tuple[float, float, float]:
    """Pose cuya proyección RESIDUE_AHEAD_CM hacia delante (search_runner._projected) cae en ``xy``."""
    angle = math.radians(heading_deg)
    return xy[0] - RESIDUE_AHEAD_CM * math.cos(angle), xy[1] - RESIDUE_AHEAD_CM * math.sin(angle), heading_deg
