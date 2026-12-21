"""Captura de fotogramas con la cámara abierta de forma persistente.

``rpicam-still`` tarda 1-2 s por foto; en marcha hace falta una cámara que
siga abierta. ``PersistentCamera`` usa picamera2 (importado de forma perezosa:
la suite corre sin él). ``grab`` nunca lanza: ante un fallo devuelve None y lo
registra. ``close`` libera la cámara para que ``rpicam-still`` pueda abrirla;
el siguiente ``grab`` la reabre sola.

El fotograma es RGB empaquetado (3 bytes por píxel) sin depender de numpy.
"""

from __future__ import annotations

import logging
import threading
from dataclasses import dataclass
from typing import Any, Callable, Protocol, Sequence

LOGGER = logging.getLogger(__name__)
DEFAULT_SIZE = (320, 240)


@dataclass(frozen=True)
class Frame:
    width: int
    height: int
    rgb: bytes  # RGB888 empaquetado, width*height*3 bytes
    captured_at: float = 0.0

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("el fotograma debe tener tamaño positivo")
        if len(self.rgb) != self.width * self.height * 3:
            raise ValueError("rgb no coincide con width*height*3")


class FrameGrabber(Protocol):
    def grab(self) -> Frame | None: ...

    def close(self) -> None: ...


def _default_camera_factory(size: tuple[int, int]) -> Any:
    from picamera2 import Picamera2  # noqa: PLC0415 - perezoso y opcional

    camera = Picamera2()
    # BGR888 de picamera2 deja los bytes en orden R,G,B.
    camera.configure(camera.create_video_configuration(main={"size": size, "format": "BGR888"}))
    camera.start()
    return camera


class PersistentCamera:
    def __init__(self, size: tuple[int, int] = DEFAULT_SIZE,
                 camera_factory: Callable[[tuple[int, int]], Any] | None = None,
                 clock: Callable[[], float] | None = None) -> None:
        import time  # noqa: PLC0415
        self._size = size
        self._factory = camera_factory or _default_camera_factory
        self._clock = clock or time.monotonic
        self._camera: Any = None
        self._lock = threading.Lock()

    @property
    def is_open(self) -> bool:
        return self._camera is not None

    def grab(self) -> Frame | None:
        try:
            with self._lock:
                if self._camera is None:
                    self._camera = self._factory(self._size)
                array = self._camera.capture_array()
                return self._to_frame(array)
        except Exception as exc:  # noqa: BLE001 - grab nunca lanza
            LOGGER.error("fallo al capturar fotograma: %s", exc)
            self._discard_camera()
            return None

    def _to_frame(self, array: Any) -> Frame:
        width, height = self._size
        data = array.tobytes()
        channels = len(data) // (width * height) if width * height else 0
        if channels == 4:  # XRGB/BGRX: descartar el cuarto canal
            data = b"".join(data[i:i + 3] for i in range(0, len(data), 4))
        return Frame(width, height, data, self._clock())

    def _discard_camera(self) -> None:
        with self._lock:
            self._release()

    def _release(self) -> None:
        camera, self._camera = self._camera, None
        if camera is None:
            return
        for name in ("stop", "close"):
            try:
                getattr(camera, name)()
            except Exception as exc:  # noqa: BLE001
                LOGGER.warning("error al %s la cámara: %s", name, exc)

    def close(self) -> None:
        with self._lock:
            self._release()


class FakeGrabber:
    """Grabber de pruebas: reproduce una lista de Frame | None | Exception (cíclica en el último)."""

    def __init__(self, script: Sequence[Frame | None | Exception] = ()) -> None:
        self._script = list(script)
        self.grab_calls = 0
        self.close_calls = 0

    def grab(self) -> Frame | None:
        item: Frame | None | Exception = None
        if self._script:
            item = self._script[min(self.grab_calls, len(self._script) - 1)]
        self.grab_calls += 1
        if isinstance(item, Exception):
            raise item
        return item

    def close(self) -> None:
        self.close_calls += 1
