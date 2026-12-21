"""Instantánea ampliada de la misión (H4+): sensores, exámenes, sin conexión, progreso y supervisor.

Solo lee estado ya medido; la única lectura de hardware es el muestreo opcional en reposo
(``MissionConfig.idle_sensors_s`` > 0), que hace SOLO el hilo de la misión y con el robot sin conducir.
"""

from __future__ import annotations

from math import isfinite
import threading
from typing import Any

from robotica.mission_offline import OfflineTracker
from robotica.mission_progress import ProgressTracker

SUPERVISOR_STATE_PERIOD_S = 3.0
SPEED_REASONS = frozenset({"PARADO", "CRUCERO", "CURVA", "OBSTACULO_CERCA", "BAHIA", "RECUPERACION"})
# Con CONFIRMING_PATH_CLEAR (vía libre por confirmar) ya no hay obstáculo delante; EXAM_IN_PROGRESS sí lo mantiene.
_OBSTACLE_PRESENT_REASONS = frozenset({"OBSTACLE_STOP_DISTANCE", "WAITING_OBSTACLE_REMOVAL", "EXAM_IN_PROGRESS"})
# Claves que llegan al panel; panel_rearm_allowed muestra el botón REARMAR (sin ella el panel nunca lo enseña).
_NO_SUPERVISOR = {"armed": None, "latched": None, "latch_reason": None, "rearm_pending": False,
                  "panel_rearm_allowed": False}


class ExtrasMixin:
    """Requiere de MissionRunner: _config, _hooks, _live, _autonomy, _monotonic, _wall_clock, _record,
    _battery_lock, _battery_v, _mission_thread, ExamMixin."""

    def _extras_init(self) -> None:
        self._progress = ProgressTracker(self._monotonic)
        self._offline = OfflineTracker(
            api_configured=lambda: self._hooks.send_report is not None, probe=self._hooks.probe_internet,
            wall_clock=self._wall_clock, on_change=self._on_internet_change)
        self._last_gray: tuple | None = None
        self._last_policy: Any = None
        self._idle_sensor_at: float | None = None
        self._supervisor_cache: tuple[float, dict[str, Any]] | None = None

    def _on_internet_change(self, change: str) -> None:
        self._record(change)  # INTERNET_LOST / INTERNET_RECOVERED: historial y voz

    # --- muestreo en reposo --------------------------------------------------
    def _sample_sensors_idle(self) -> None:
        """Distancia y grises con el robot parado, para el panel; nunca para ni mueve nada."""
        period = self._config.idle_sensors_s
        if period <= 0:
            return
        owner = self._mission_thread
        if owner is not None and owner != threading.get_ident():
            return
        live = self._live
        if live.inspecting or (live.drive_started is not None and live.drive_ended is None):
            return
        now = self._monotonic()
        if self._idle_sensor_at is not None and 0 <= now - self._idle_sensor_at < period:
            return
        self._idle_sensor_at = now
        try:
            live.observation = self._hooks.read_distance()
        except Exception as error:  # noqa: BLE001 - solo informa
            self._hooks.log(f"lectura de distancia en reposo fallida: {type(error).__name__}")
        if self._hooks.read_grayscale is not None:
            try:
                self._last_gray = tuple(self._hooks.read_grayscale())
            except Exception as error:  # noqa: BLE001
                self._last_gray = None
                self._hooks.log(f"lectura de grises en reposo fallida: {type(error).__name__}")

    # --- instantánea --------------------------------------------------------------
    def _extra_snapshot(self, data: dict[str, Any]) -> dict[str, Any]:
        live = self._live
        return {
            "paused": bool(live.paused),
            "resume_ready": bool((live.paused or live.link_paused) and live.link_resume_ready),
            "sensors": self._sensors_view(data),
            "exams": self.exams_snapshot(),
            "exam_running": self.exam_running_snapshot(),
            "obstacle_prompt": self.prompt_snapshot(),
            "offline": self._offline.snapshot(),
            "progress": self._progress.snapshot(),
            "supervisor": self._supervisor_view(),
            **self._continuous_snapshot(),
        }

    def _sensors_view(self, data: dict[str, Any]) -> dict[str, Any]:
        live = self._live
        distance = data.get("distance_cm")
        distance = float(distance) if _number(distance) else None
        gray = list(self._last_gray) if self._last_gray is not None else None
        gray_view = [float(v) if _number(v) else None for v in gray] if gray and len(gray) == 3 else None
        with self._battery_lock:
            battery = self._battery_v
        command = live.command
        holding = (command is not None and command.speed <= 0
                   and command.reason in _OBSTACLE_PRESENT_REASONS)
        near = distance is not None and distance <= self._autonomy.stop_cm
        speed = float(command.speed) if command is not None else 0.0
        return {"distance_cm": distance, "gray": gray_view, "gray_class": self._gray_classes(gray_view),
                "battery_v": battery, "obstacle": bool(holding or near), "speed": speed,
                "speed_reason": self._speed_reason(speed)}

    def _gray_classes(self, gray: list | None) -> list[str] | None:
        classify = getattr(self._last_policy, "classify_gray", None)
        if gray is None or not callable(classify):
            return None
        try:
            classes = classify(tuple(gray))
        except Exception:  # noqa: BLE001 - informativo
            return None
        return list(classes) if classes else None

    def _speed_reason(self, speed: float) -> str:
        command = self._live.command
        if speed <= 0:
            at_bay = self._live.inspecting or (command is not None and command.state.value == "STATION")
            return "BAHIA" if at_bay else "PARADO"
        reason = getattr(self._last_policy, "speed_reason", None)
        if command is not None and command.reason == "LINE_RECOVERING":
            return "RECUPERACION"
        return reason if reason in SPEED_REASONS and reason != "PARADO" else "CRUCERO"

    def _supervisor_view(self) -> dict[str, Any]:
        source = self._hooks.supervisor_state
        if source is None:
            return dict(_NO_SUPERVISOR)
        now = self._monotonic()
        cached = self._supervisor_cache
        if cached is not None and 0 <= now - cached[0] < SUPERVISOR_STATE_PERIOD_S:
            return dict(cached[1])
        try:
            state = source()
            view = {key: (state or {}).get(key, default) for key, default in _NO_SUPERVISOR.items()}
        except Exception:  # noqa: BLE001 - informativo
            view = dict(_NO_SUPERVISOR)
        self._supervisor_cache = (now, view)
        return dict(view)


def _number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(float(value))
