"""Percepción por cámara del modo búsqueda: espacio libre y candidatos a residuo.

Cada ``every`` ciclos se toma un fotograma: ``VisionFreeSpace`` (barato, en el bucle) valora
el suelo libre y un clasificador local marca candidatos a residuo. El clasificador puede ir en
un hilo (en el robot real tarda cientos de ms) o síncrono (simulador y pruebas, deterministas).
Un candidato exige ``confirmations`` observaciones seguidas con confianza suficiente. Si la
cámara o la calibración fallan, no hay visión (``None``): el control sigue más despacio.
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from robotica.camera_grabber import Frame
from robotica.free_space_model import FreeSpaceModel, predict_free_space
from robotica.vision_obstacle import VisionAssessment, VisionFreeSpace
from robotica.waste_classes import CLEAN_CLASS

MAX_RESULT_AGE_S = 1.5
CLASSIFY_TIMEOUT_S = 5.0  # un clasificador que no vuelve se abandona (no bloquea las siguientes tandas)
GRAB_PERIOD_S = 0.05
MODEL_BLOCK_MIN_CONF = 0.6  # confianza mínima del modelo de espacio libre para DECLARAR bloqueado
MODEL_MAX_SAMPLES = 4000  # píxeles que mira el modelo por fotograma (coste acotado, ~1-2 ms)


@dataclass(frozen=True)
class Perception:
    vision: VisionAssessment | None
    candidate: bool
    category: str | None
    frame: Frame | None


class SearchPerception:
    def __init__(self, grab_frame: Callable[[], Frame | None], classify_frame: Callable[[Frame], Any] | None, *,
                 monotonic: Callable[[], float], every: int = 3, min_conf: float = 0.75, confirmations: int = 2,
                 threaded: bool = False, log: Callable[[str], None] = lambda text: None,
                 free_space: VisionFreeSpace | None = None, free_model: FreeSpaceModel | None = None,
                 model_block_conf: float = MODEL_BLOCK_MIN_CONF) -> None:
        self._grab, self._classify, self._mono = grab_frame, classify_frame, monotonic
        self._every, self._min_conf, self._confirmations = max(1, every), min_conf, max(1, confirmations)
        self._log = log
        self._space = free_space or VisionFreeSpace()
        self._model, self._model_block_conf = free_model, model_block_conf
        self._model_failed = False
        self._calibrated = False
        self._vision: VisionAssessment | None = None
        self._frame: Frame | None = None
        self._streak, self._category, self._seen_at = 0, None, None
        self._lock = threading.Lock()
        self._threaded, self._worker_busy = threaded, False
        self._classify_failed = False
        self._worker_started = 0.0
        self._latest: Frame | None = None  # último fotograma del hilo productor (modo threaded)
        self._grabber: threading.Thread | None = None
        self._closed = threading.Event()

    def calibrate(self) -> bool:
        """Calibra el suelo libre con un fotograma; False (y se sigue sin visión) si no es posible."""
        try:
            frame = self._grab()
            if frame is None:
                raise ValueError("la cámara no dio fotograma")
            self._space.calibrate(frame)
        except Exception as error:  # noqa: BLE001 - sin visión, no sin robot
            self._log(f"AVISO: sin visión de obstáculos ({type(error).__name__}: {str(error)[:80]}); "
                      "el robot avanzará más despacio apoyándose en el ultrasonido")
            return False
        self._calibrated = True
        self._frame = frame
        return True

    def close(self) -> None:
        self._closed.set()

    def _grab_loop(self) -> None:
        """Hilo productor: la cámara real puede tardar o colgarse sin parar el bucle de control."""
        while not self._closed.is_set():
            try:
                frame = self._grab()
            except Exception as error:  # noqa: BLE001
                self._log(f"aviso: fallo de cámara ({type(error).__name__})")
                frame = None
            with self._lock:
                self._latest = frame
            self._closed.wait(GRAB_PERIOD_S)

    def _next_frame(self) -> Frame | None:
        if not self._threaded:
            return self._grab()
        if self._grabber is None:
            self._grabber = threading.Thread(target=self._grab_loop, name="busqueda-camara-grab", daemon=True)
            self._grabber.start()
        with self._lock:
            return self._latest

    def fresh_frame(self) -> Frame | None:
        try:
            frame = self._next_frame()
        except Exception as error:  # noqa: BLE001
            self._log(f"aviso: fallo de cámara al inspeccionar ({type(error).__name__})")
            frame = None
        return frame or self._frame

    def update(self, cycle: int) -> Perception:
        if cycle % self._every == 0:
            self._observe()
        with self._lock:
            fresh = self._seen_at is not None and self._mono() - self._seen_at <= MAX_RESULT_AGE_S
            candidate = fresh and self._streak >= self._confirmations
            return Perception(self._vision, candidate, self._category if candidate else None, self._frame)

    def _observe(self) -> None:
        try:
            frame = self._next_frame()
        except Exception as error:  # noqa: BLE001
            self._log(f"aviso: fallo de cámara ({type(error).__name__})")
            frame = None
        if frame is None:
            self._vision = None
            return
        self._frame = frame
        vision = self._space.assess(frame) if self._calibrated else None
        self._vision = self._apply_model(frame, vision)
        if self._classify is None:
            return
        if not self._threaded:
            self._classify_into(frame)
        elif not self._worker_busy or self._worker_timed_out():
            self._worker_busy = True
            self._worker_started = self._mono()
            threading.Thread(target=self._classify_into, args=(frame,), name="busqueda-residuos",
                             daemon=True).start()

    def _apply_model(self, frame: Frame, vision: VisionAssessment | None) -> VisionAssessment | None:
        """El modelo de espacio libre SOLO puede bloquear: duda, ausencia o fallo dejan ``vision`` intacta."""
        if self._model is None:
            return vision
        try:
            stride = max(1, (frame.width * frame.height) // MODEL_MAX_SAMPLES)
            blocked, confidence = predict_free_space(frame, self._model, stride)
        except Exception as error:  # noqa: BLE001 - un modelo roto no puede quitar ni dar seguridad
            if not self._model_failed:
                self._model_failed = True
                self._log(f"aviso: el modelo de espacio libre falla ({type(error).__name__}); se ignora")
            return vision
        if blocked is not True or confidence < self._model_block_conf:
            return vision
        if vision is not None and vision.blocked is True:
            return vision
        reason = f"modelo de espacio libre: bloqueado ({confidence:.0%})"
        if vision is None:
            return VisionAssessment(True, confidence, None, reason)
        return VisionAssessment(True, max(vision.score, confidence), vision.side_hint,
                                f"{vision.reason}; {reason}", vision.left, vision.right)

    def _worker_timed_out(self) -> bool:
        if self._mono() - self._worker_started < CLASSIFY_TIMEOUT_S:
            return False
        self._log("aviso: el clasificador de fotogramas no responde; se abandona esa tanda")
        return True

    def _classify_into(self, frame: Frame) -> None:
        try:
            result = self._classify(frame)  # type: ignore[misc]
            residue = result.category not in (None, CLEAN_CLASS) and float(result.confidence) >= self._min_conf
            category = result.category
        except Exception as error:  # noqa: BLE001
            residue, category = False, None
            if not self._classify_failed:
                self._classify_failed = True
                self._log(f"aviso: el clasificador de fotogramas falla ({type(error).__name__})")
        with self._lock:
            self._streak = self._streak + 1 if residue else 0
            self._category = category if residue else None
            self._seen_at = self._mono()
            self._worker_busy = False
