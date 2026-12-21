"""Vídeo del modo MANDO: fotogramas -> JPEG, último fotograma y grabador sintético.

``FrameHub`` corre un hilo que toma fotogramas de un ``FrameGrabber`` (camera_grabber.py)
a un máximo de ``max_fps``, los codifica a JPEG y guarda solo el último ``(seq, bytes)``.
El codificador es inyectable. Por defecto usa PIL (import perezoso); si PIL falta, un
codificador mínimo de respaldo escribe un JPEG válido en forma de mosaico de bloques 8x8
(solo coeficiente DC), suficiente para ver la imagen sin depender de nada.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable

from robotica.camera_grabber import Frame, FrameGrabber

LOGGER = logging.getLogger(__name__)
DEFAULT_MAX_FPS = 10.0
DEFAULT_QUALITY = 70
MAX_CONSECUTIVE_FAILURES = 20
FAILURE_NO_IMAGE = "CAMARA_SIN_IMAGEN"
FAILURE_ENCODE = "CODIFICADOR_FALLA"

Encoder = Callable[[Frame, int], bytes]


# --- codificadores -------------------------------------------------------------------
def pil_encode(frame: Frame, quality: int) -> bytes:
    """JPEG con PIL (perezoso). Lanza ImportError si PIL no está instalado."""
    import io  # noqa: PLC0415

    from PIL import Image  # noqa: PLC0415

    image = Image.frombytes("RGB", (frame.width, frame.height), frame.rgb)
    out = io.BytesIO()
    image.save(out, format="JPEG", quality=quality)
    return out.getvalue()


def _be16(value: int) -> bytes:
    return value.to_bytes(2, "big")


def _segment(marker: int, payload: bytes) -> bytes:
    return b"\xff" + bytes([marker]) + _be16(len(payload) + 2) + payload


_DC_COUNTS = bytes([0, 0, 0, 12] + [0] * 12)  # 12 categorías con códigos de 4 bits
_AC_COUNTS = bytes([1] + [0] * 15)  # solo EOB, código "0"
_QUANT = bytes([8] * 64)
BLOCK = 8


def _mosaic_header(width: int, height: int) -> bytes:
    sof = bytes([8]) + _be16(height) + _be16(width) + bytes([3, 1, 0x11, 0, 2, 0x11, 0, 3, 0x11, 0])
    dht_dc = bytes([0x00]) + _DC_COUNTS + bytes(range(12))
    dht_ac = bytes([0x10]) + _AC_COUNTS + bytes([0x00])
    sos = bytes([3, 1, 0x00, 2, 0x00, 3, 0x00, 0, 63, 0])
    jfif = b"JFIF\x00\x01\x01\x00" + _be16(1) + _be16(1) + b"\x00\x00"
    return (b"\xff\xd8" + _segment(0xE0, jfif) + _segment(0xDB, bytes([0]) + _QUANT)
            + _segment(0xC0, sof) + _segment(0xC4, dht_dc) + _segment(0xC4, dht_ac) + _segment(0xDA, sos))


class _BitWriter:
    def __init__(self) -> None:
        self.out = bytearray()
        self._acc = 0
        self._bits = 0

    def write(self, value: int, length: int) -> None:
        self._acc = (self._acc << length) | (value & ((1 << length) - 1))
        self._bits += length
        while self._bits >= 8:
            self._bits -= 8
            byte = (self._acc >> self._bits) & 0xFF
            self.out.append(byte)
            if byte == 0xFF:
                self.out.append(0)
        self._acc &= (1 << self._bits) - 1

    def finish(self) -> bytes:
        if self._bits:
            self.write((1 << (8 - self._bits)) - 1, 8 - self._bits)
        return bytes(self.out)


def _write_dc(writer: _BitWriter, diff: int) -> None:
    category = abs(diff).bit_length()
    writer.write(category, 4)
    if category:
        writer.write(diff if diff >= 0 else diff + (1 << category) - 1, category)
    writer.write(0, 1)  # EOB: sin coeficientes AC


def _ycc(r: int, g: int, b: int) -> tuple[int, int, int]:
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = 128 - 0.168736 * r - 0.331264 * g + 0.5 * b
    cr = 128 + 0.5 * r - 0.418688 * g - 0.081312 * b
    return tuple(max(0, min(255, round(v))) - 128 for v in (y, cb, cr))  # type: ignore[return-value]


def mosaic_encode(frame: Frame, quality: int = DEFAULT_QUALITY) -> bytes:  # noqa: ARG001 - misma firma
    """JPEG de respaldo sin PIL: cada bloque 8x8 es un color plano (muestreado en su centro)."""
    writer = _BitWriter()
    last = [0, 0, 0]
    rgb, width, height = frame.rgb, frame.width, frame.height
    for block_y in range(0, height, BLOCK):
        y = min(height - 1, block_y + BLOCK // 2)
        for block_x in range(0, width, BLOCK):
            x = min(width - 1, block_x + BLOCK // 2)
            at = (y * width + x) * 3
            for index, value in enumerate(_ycc(rgb[at], rgb[at + 1], rgb[at + 2])):
                _write_dc(writer, value - last[index])
                last[index] = value
    return _mosaic_header(width, height) + writer.finish() + b"\xff\xd9"


def default_encoder(frame: Frame, quality: int) -> bytes:
    """PIL si existe; si no, el mosaico de respaldo."""
    try:
        return pil_encode(frame, quality)
    except ImportError:
        return mosaic_encode(frame, quality)


# --- grabador sintético ----------------------------------------------------------------
class SyntheticGrabber:
    """Fotogramas RGB sintéticos para --simulado: degradado que se desplaza y un cuadrado que rebota."""

    def __init__(self, width: int = 160, height: int = 120) -> None:
        self._width, self._height = width, height
        self._tick = 0
        self.closed = False

    def grab(self) -> Frame | None:
        if self.closed:
            return None
        t = self._tick
        self._tick += 1
        w, h = self._width, self._height
        side = max(8, h // 5)
        span_x, span_y = max(1, w - side), max(1, h - side)
        sx = _bounce(t * 3, span_x)
        sy = _bounce(t * 2, span_y)
        rows = []
        for y in range(h):
            inside_y = sy <= y < sy + side
            row = bytearray()
            for x in range(w):
                if inside_y and sx <= x < sx + side:
                    row += b"\xff\xff\xff"
                else:
                    row += bytes(((x * 2 + t * 4) % 256, (y * 2) % 256, 160))
            rows.append(bytes(row))
        return Frame(w, h, b"".join(rows), float(t))

    def close(self) -> None:
        self.closed = True


def _bounce(value: int, span: int) -> int:
    period = 2 * span
    position = value % period
    return position if position <= span else period - position


# --- concentrador ----------------------------------------------------------------------
class FrameHub:
    """Hilo que mantiene el último JPEG. ``latest()`` -> (seq, bytes) o None; ``failure()`` -> motivo o None."""

    def __init__(self, grabber: FrameGrabber, *, encoder: Encoder = default_encoder,
                 max_fps: float = DEFAULT_MAX_FPS, quality: int = DEFAULT_QUALITY,
                 max_failures: int = MAX_CONSECUTIVE_FAILURES) -> None:
        if not 0 < max_fps <= 30:
            raise ValueError("max_fps debe estar entre 0 y 30")
        self._grabber, self._encoder, self._quality = grabber, encoder, quality
        self._period = 1.0 / max_fps
        self._max_failures = max_failures
        self._lock = threading.Lock()
        self._latest: tuple[int, bytes] | None = None
        self._seq = 0
        self._failures = 0
        self._failure: str | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def latest(self) -> tuple[int, bytes] | None:
        with self._lock:
            return self._latest

    def failure(self) -> str | None:
        with self._lock:
            return self._failure

    def step(self) -> bool:
        """Un ciclo: captura, codifica y publica. True si publicó un fotograma. Nunca lanza."""
        reason = FAILURE_NO_IMAGE
        try:
            frame = self._grabber.grab()
            if frame is not None:
                reason = FAILURE_ENCODE
                data = self._encoder(frame, self._quality)
                self._publish(data)
                return True
        except Exception as error:  # noqa: BLE001 - el hilo no debe morir
            LOGGER.warning("Vídeo del mando: fallo %s", type(error).__name__)
        self._register_failure(reason)
        return False

    def _publish(self, data: bytes) -> None:
        with self._lock:
            self._seq += 1
            self._latest = (self._seq, data)
            self._failures = 0
            self._failure = None

    def _register_failure(self, reason: str) -> None:
        with self._lock:
            self._failures += 1
            if self._failures >= self._max_failures:
                self._failure = reason

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="teleop-video", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            started = time.monotonic()
            self.step()
            self._stop.wait(max(0.0, self._period - (time.monotonic() - started)))

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
            self._thread = None
        try:
            self._grabber.close()
        except Exception as error:  # noqa: BLE001
            LOGGER.warning("Vídeo del mando: error al cerrar la cámara (%s)", type(error).__name__)
