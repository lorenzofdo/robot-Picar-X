"""Clasificador ligero de espacio libre basado en histogramas de luminancia.

No sustituye a ``VisionFreeSpace``: devuelve ``None`` sin un modelo válido.
La carga de modelos NPZ usa numpy de forma opcional; la inferencia del modelo
ya cargado usa solo biblioteca estándar.
"""
from __future__ import annotations

import math
import logging
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from robotica.camera_grabber import Frame


@dataclass(frozen=True)
class FreeSpaceModel:
    free_mean: tuple[float, ...]
    blocked_mean: tuple[float, ...]
    bins: int

    def __post_init__(self) -> None:
        if self.bins < 2 or len(self.free_mean) != self.bins or len(self.blocked_mean) != self.bins:
            raise ValueError("modelo de histogramas inválido")


def histogram(frame: Frame, bins: int, stride: int = 1) -> tuple[float, ...]:
    """Histograma de luminancia normalizado; ``stride`` > 1 muestrea 1 de cada ``stride`` píxeles (coste acotado)."""
    if bins < 2 or stride < 1:
        raise ValueError("bins debe ser >= 2 y stride >= 1")
    counts = [0] * bins
    rgb = frame.rgb
    sampled = 0
    for index in range(0, len(rgb), 3 * stride):
        luma = (299 * rgb[index] + 587 * rgb[index + 1] + 114 * rgb[index + 2]) // 1000
        counts[min(bins - 1, luma * bins // 256)] += 1
        sampled += 1
    return tuple(count / sampled for count in counts)


def _distance(left: tuple[float, ...], right: tuple[float, ...]) -> float:
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(left, right)))


def predict_free_space(frame: Frame | None, model: FreeSpaceModel | None,
                       stride: int = 1) -> tuple[bool | None, float]:
    """Devuelve (bloqueado, confianza) o (None, 0) si no hay modelo/caso útil."""
    if frame is None or model is None:
        return None, 0.0
    features = histogram(frame, model.bins, stride)
    free, blocked = _distance(features, model.free_mean), _distance(features, model.blocked_mean)
    total = free + blocked
    if total <= 1e-12:
        return None, 0.0
    is_blocked = blocked < free
    return is_blocked, round(abs(free - blocked) / total, 3)


def load_npz(path: Path) -> FreeSpaceModel:
    """Carga un modelo exportado por la herramienta; numpy es opcional."""
    try:
        import numpy as np
    except ImportError as error:
        raise RuntimeError("falta numpy: instala el extra opcional de IA para cargar .npz") from error
    with np.load(path, allow_pickle=False) as data:
        return FreeSpaceModel(tuple(float(x) for x in data["free_mean"]),
                              tuple(float(x) for x in data["blocked_mean"]), int(data["bins"]))


_LOGGED_PATHS: set[str] = set()


def load_optional(path: Path | str | None, log: Callable[[str], None] | None = None) -> FreeSpaceModel | None:
    """Carga el modelo si la ruta existe y es válida; si no, None y UN solo aviso por ruta."""
    if path is None:
        return None
    key = str(path)
    try:
        return load_npz(Path(path))
    except Exception as error:  # noqa: BLE001 - modelo opcional: sin él se sigue como hasta ahora
        if key not in _LOGGED_PATHS:
            _LOGGED_PATHS.add(key)
            text = f"modelo de espacio libre no disponible ({type(error).__name__}); se ignora"
            (log or logging.getLogger(__name__).warning)(text)
        return None
