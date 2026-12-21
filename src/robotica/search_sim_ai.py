"""Dobles del simulador de búsqueda: clasificadores falsos, API falsa, persona de la app y montaje.

Todo sale de la VERDAD del mundo (``SearchWorld.visible_residue``): el clasificador de fotogramas
marca el color del residuo, el local de fotos da confianza alta (residuo claro) o en zona gris
(dudoso: decide la API) y la API falsa responde JSON según la verdad. Sin red y sin secretos
(la «clave» es un texto fijo de simulación).
"""

from __future__ import annotations

import json
from collections.abc import Callable
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from robotica.camera_grabber import Frame
from robotica.external_client import STATE_AVAILABLE, STATE_UNAVAILABLE, ApiCallResult, ApiConfig, ApiReportLog
from robotica.floor_watch import Classification
from robotica.incident_log import IncidentLog
from robotica.local_inference import LocalInferenceResult
from robotica.odometry_tracker import OdometryTracker
from robotica.search_inspect import Inspector
from robotica.search_runner import SearchConfig, SearchHooks, SearchRunner
from robotica.search_sim import SearchWorld
from robotica.search_state import RobotStateWriter
from robotica.search_vision import SearchPerception
from robotica.simulation import build_sim_jpeg
from robotica.stop_arbiter import StopArbiter
from robotica.waste_classes import CLEAN_CLASS

RESIDUE_PIXEL_FRACTION = 0.004
SIM_API_KEY = "SIMULADA"  # no es un secreto: la API de simulación no existe
CLEAR_SCORES, DOUBT_SCORES = 0.93, 0.58  # confianza local en residuo claro / dudoso


def _is_residue_pixel(r: int, g: int, b: int) -> bool:
    return b > 150 and r < 80


class SimFrameClassifier:
    def __init__(self, world: SearchWorld) -> None:
        self._world = world

    def __call__(self, frame: Frame) -> Classification:
        data = frame.rgb
        hits = sum(1 for i in range(0, len(data), 3) if _is_residue_pixel(data[i], data[i + 1], data[i + 2]))
        if hits / (frame.width * frame.height) >= RESIDUE_PIXEL_FRACTION:
            truth = self._world.visible_residue()
            return Classification(truth.category if truth else "otros_residuos", 0.85)
        return Classification(CLEAN_CLASS, 0.93)


def save_sim_photo(world: SearchWorld) -> Callable[[Frame, Path], None]:
    def save(frame: Frame, path: Path) -> None:
        path.write_bytes(build_sim_jpeg(world.visible_residue() is not None, len(frame.rgb) % 7))
    return save


def sim_photo_classifier(world: SearchWorld) -> Callable[[Path], LocalInferenceResult]:
    def classify(photo: Path) -> LocalInferenceResult:
        truth = world.visible_residue()
        if truth is None:
            return LocalInferenceResult("OK", 0.9, 80.0, "CLASSIFIED", {CLEAN_CLASS: 0.9, "otros_residuos": 0.1},
                                        "SIMULADO", CLEAN_CLASS, True)
        conf = DOUBT_SCORES if truth.dubious else CLEAR_SCORES
        scores = {CLEAN_CLASS: round(1 - conf, 3), truth.category: conf}
        return LocalInferenceResult("INCIDENCIA", conf, 80.0, "WASTE_DETECTED", scores, "SIMULADO",
                                    truth.category, True)
    return classify


class SimApi:
    """``send`` falso del juez: ``mode`` = ok | down | no_residue_always | floor_safe_always."""

    def __init__(self, world: SearchWorld, mode: str = "ok") -> None:
        self._world, self.mode, self.calls = world, mode, 0

    def __call__(self, request: Any, config: Any) -> ApiCallResult:
        self.calls += 1
        if self.mode == "down":
            return ApiCallResult(STATE_UNAVAILABLE, "TIMEOUT", 8000.0)
        truth = self._world.visible_residue()
        body = {"es_residuo": truth is not None, "categoria": truth.category if truth else None,
                "suelo_seguro": True, "confianza": 0.9,
                "motivo": f"simulación: {'residuo ' + truth.category if truth else 'sin residuo'} en la imagen"}
        return ApiCallResult(STATE_AVAILABLE, "OK", 350.0, text=json.dumps(body, ensure_ascii=False))


class SimAppPerson:
    """Persona de la app simulada: marca «aviso recibido» ``delay_s`` después de ver una incidencia nueva."""

    def __init__(self, store: Any, delay_s: float | None, clock: Callable[[], float], poll_s: float = 0.5) -> None:
        self._store, self._delay, self._clock, self._poll = store, delay_s, clock, poll_s
        self._seen: dict[str, float] = {}
        self._last = float("-inf")
        self.acknowledged: list[str] = []

    def __call__(self) -> None:
        now = self._clock()
        if self._delay is None or now - self._last < self._poll:
            return
        self._last = now
        for item in self._store.list():
            incident_id = item["incident_id"]
            if item["app_state"] != "NUEVA" or incident_id in self.acknowledged:
                continue
            first = self._seen.setdefault(incident_id, now)
            if now - first >= self._delay:
                user = (item["assignees"] or ["OPERADOR"])[0]
                if self._store.acknowledge(incident_id, by=user, now=datetime.now(timezone.utc)).ok:
                    self.acknowledged.append(incident_id)


def build_sim_runner(world: SearchWorld, base: Path, *, zones: Any, config: SearchConfig, voice: Any,
                     arbiter: StopArbiter, clock: Callable[[], float], wait: Callable[[float], None],
                     api_mode: str | None = "ok", inline: bool = False, ack_delay_s: float | None = 5.0, rng: Any = None,
                     log: Callable[[str], None] = lambda text: None) -> tuple[SearchRunner, dict[str, Any]]:
    """Monta el runner sobre el mundo simulado. ``api_mode=None`` = sin API (--sin-api)."""
    from robotica.app_store import AppStore

    base = Path(base)
    incidents = base / "incidencias.jsonl"
    store = AppStore(incidents_path=incidents, app_path=base / "incidencias_app.jsonl", zones=zones)
    api = SimApi(world, api_mode) if api_mode else None
    cm_s = world.config.cm_s * world.config.accelerate
    perception = SearchPerception(world.grab_frame, SimFrameClassifier(world), monotonic=clock, log=log)
    inspector = Inspector(
        photo_dir=base / "capturas" / "busqueda", save_photo=save_sim_photo(world),
        classify_photo=sim_photo_classifier(world), incident_log=IncidentLog(incidents), zones=zones,
        station_id="BUSQUEDA", api_config=ApiConfig("openai", "https://localhost", "sim", SIM_API_KEY) if api else None,
        send=api, api_log=ApiReportLog(base / "informes_api.jsonl"), monotonic=clock, inline=inline)
    person = SimAppPerson(store, ack_delay_s, clock)
    hooks = SearchHooks(
        read_distance=world.read_distance, drive=world, steering=world, perception=perception, inspector=inspector,
        voice=voice, odometry=OdometryTracker(cm_per_s_at_speed=lambda s: s * cm_s, monotonic=clock),
        state_writer=RobotStateWriter(base / "robot_estado.json", monotonic=clock),
        is_acknowledged=store.is_acknowledged, aim_camera=lambda pan, tilt: world.set_pan(pan),
        on_cycle=person, log=log)
    # Con inline=True la inspección y las escrituras corren en el mismo ciclo del bucle;
    # damos margen al watchdog de reloj real frente a picos de E/S en CI.
    sim_cfg = replace(config, watchdog_s=max(config.watchdog_s, 5.0)) if inline and config.watchdog_s == 0.5 else config
    runner = SearchRunner(sim_cfg, hooks, arbiter, clock=clock, wait=wait, rng=rng)
    return runner, {"store": store, "person": person, "api": api, "hooks": hooks, "incidents": incidents}
