"""Corrección pura de pose estimada a partir de marcas físicas conocidas."""

from __future__ import annotations

from dataclasses import dataclass

MIN_UNCERTAINTY_CM = 2.0  # una marca no puede dejar la pose con incertidumbre ~0


@dataclass(frozen=True)
class PoseEstimate:
    x_cm: float
    y_cm: float
    heading_deg: float
    uncertainty_cm: float


@dataclass(frozen=True)
class Landmark:
    identifier: str
    axis: str
    value_cm: float


@dataclass(frozen=True)
class PoseCorrection:
    landmark_id: str
    corrected: PoseEstimate
    delta_cm: float
    confidence: float


class LandmarkCorrector:
    """Corrige solo un eje y rechaza saltos incompatibles con la estimación."""

    def __init__(self, landmarks: tuple[Landmark, ...], *, max_jump_cm: float = 40.0) -> None:
        if max_jump_cm <= 0 or any(mark.axis not in {"x", "y"} for mark in landmarks):
            raise ValueError("marcas o salto máximo inválidos")
        self._marks, self._max_jump = landmarks, max_jump_cm

    def observe_gray_crossing(self, pose: PoseEstimate, confidence: float) -> PoseCorrection | None:
        mark = min(self._marks, key=lambda item: abs(_axis_value(pose, item.axis) - item.value_cm), default=None)
        return self._correct(pose, mark, confidence) if mark else None

    def observe_camera_mark(self, pose: PoseEstimate, landmark_id: str, confidence: float) -> PoseCorrection | None:
        mark = next((item for item in self._marks if item.identifier == landmark_id), None)
        return self._correct(pose, mark, confidence) if mark else None

    def _correct(self, pose: PoseEstimate, mark: Landmark, confidence: float) -> PoseCorrection | None:
        if not 0 < confidence <= 1:
            return None
        current, delta = _axis_value(pose, mark.axis), mark.value_cm - _axis_value(pose, mark.axis)
        if abs(delta) > self._max_jump:
            return None
        gain = min(0.95, max(0.5, confidence))
        # Incertidumbre: baja con la ganancia, pero no por debajo del suelo (salvo que ya estuviera por debajo).
        reduced = max(pose.uncertainty_cm * (1 - gain), min(pose.uncertainty_cm, MIN_UNCERTAINTY_CM))
        new_value = current + delta * gain
        corrected = PoseEstimate(new_value, pose.y_cm, pose.heading_deg, reduced) if mark.axis == "x" else PoseEstimate(pose.x_cm, new_value, pose.heading_deg, reduced)
        return PoseCorrection(mark.identifier, corrected, round(new_value - current, 3), confidence)


def _axis_value(pose: PoseEstimate, axis: str) -> float:
    return pose.x_cm if axis == "x" else pose.y_cm
