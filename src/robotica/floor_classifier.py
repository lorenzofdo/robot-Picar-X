"""Adaptador Fotograma RGB -> clasificación con el modelo local de residuos.

El modelo local (``local_inference.classify_photo``) trabaja sobre una ruta de JPEG.
Aquí cada fotograma se escribe como JPEG en un archivo temporal que se borra siempre,
se clasifica con el mismo modelo y se devuelve la clase ganadora con su confianza.
Pillow solo se importa al primer uso (ya lo exige el propio modelo); sin él, o si el
modelo falla, ``classify`` lanza ``FloorClassifierError`` y el barrido anota el error
de esa observación (que no cuenta como suelo seguro).
"""

from __future__ import annotations

import os
import tempfile
from pathlib import Path
from typing import Any, Callable

from robotica.camera_grabber import Frame
from robotica.floor_watch import Classification, Classify, classification_from_scores
from robotica.waste_classes import CLEAN_CLASS

JPEG_QUALITY = 90
LEGACY_CLEAN = "ok"
MIN_CONFIDENCE = 0.5  # solo para el veredicto interno; aquí se usan las puntuaciones


class FloorClassifierError(RuntimeError):
    """El fotograma no se pudo clasificar (sin Pillow, sin modelo o modelo roto)."""


SHM_DIR = "/dev/shm"


def temp_dir() -> str | None:
    """Directorio del JPEG temporal: /dev/shm (RAM) si existe y es escribible; si no, el temporal del sistema."""
    return SHM_DIR if os.path.isdir(SHM_DIR) and os.access(SHM_DIR, os.W_OK) else None


def encode_jpeg(frame: Frame, target: Path) -> None:
    """Escribe ``frame`` como JPEG (Pillow, importado de forma perezosa)."""
    try:
        from PIL import Image  # noqa: PLC0415 - opcional
    except ImportError as error:
        raise FloorClassifierError("falta Pillow para codificar el fotograma") from error
    Image.frombytes("RGB", (frame.width, frame.height), frame.rgb).save(target, "JPEG", quality=JPEG_QUALITY)


def frame_classifier(
    model_dir: str | Path,
    *,
    classify_photo: Callable[..., Any] | None = None,
    encoder: Callable[[Frame, Path], None] = encode_jpeg,
) -> Classify:
    """Función ``Frame -> Classification`` respaldada por el modelo de ``model_dir``."""
    def classify(frame: Frame) -> Classification:
        function = classify_photo
        if function is None:
            from robotica.local_inference import classify_photo as function  # noqa: PLC0415
        fd, name = tempfile.mkstemp(prefix="uax-suelo-", suffix=".jpg", dir=temp_dir())
        os.close(fd)
        path = Path(name)
        try:
            encoder(frame, path)
            result = function(model_dir, path, min_confidence=MIN_CONFIDENCE, dark_threshold=0)
        finally:
            path.unlink(missing_ok=True)
        scores = getattr(result, "scores", None)
        if not scores:
            raise FloorClassifierError(f"sin puntuaciones: {getattr(result, 'reason', 'MODEL_ERROR')}")
        winner = classification_from_scores(scores)
        if winner.category == LEGACY_CLEAN:  # modelo antiguo ok/incidencia
            return Classification(CLEAN_CLASS, winner.confidence)
        return winner
    return classify
