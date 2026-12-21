"""Validación de una imagen de cámara ya guardada, sin abrir la cámara.

Comprueba que el archivo existe y es un archivo normal, que su tamaño está entre
un mínimo y un máximo, y que su estructura es la de un JPEG válido: marcador de
inicio, segmentos bien formados, una cabecera de fotograma con dimensiones y un
inicio de datos de imagen, y marcador de fin. No usa la cámara, ni el SDK del
robot, ni bibliotecas externas: solo lee los bytes del archivo.

No decodifica la imagen completa: un archivo que supera estas comprobaciones
tiene la forma de un JPEG, pero sus datos comprimidos podrían estar dañados.
"""

from __future__ import annotations

from dataclasses import dataclass
from os import PathLike
from pathlib import Path

SOI = b"\xff\xd8"
EOI = b"\xff\xd9"
# Marcadores SOF (cabecera de fotograma) con dimensiones. Se excluyen DHT (C4),
# JPG (C8) y DAC (CC), que comparten el rango C0–CF pero no son fotogramas.
_SOF_MARKERS = frozenset(range(0xC0, 0xD0)) - {0xC4, 0xC8, 0xCC}
_SOS = 0xDA
# Marcadores sin campo de longitud: TEM y RST0–RST7.
_STANDALONE_MARKERS = frozenset({0x01, *range(0xD0, 0xD8)})

DEFAULT_MIN_BYTES = 1024
DEFAULT_MAX_BYTES = 20 * 1024 * 1024


@dataclass(frozen=True)
class CameraImageCheck:
    """Resultado de validar una imagen. ``reason`` explica el fallo o vale "ok"."""

    ok: bool
    reason: str
    size_bytes: int | None = None
    width: int | None = None
    height: int | None = None


def _require_positive_int(name: str, value: object) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{name} debe ser un entero mayor que 0")
    return value


def _optional_positive_int(name: str, value: object) -> int | None:
    return None if value is None else _require_positive_int(name, value)


def _fail(reason: str, size_bytes: int | None = None) -> CameraImageCheck:
    return CameraImageCheck(ok=False, reason=reason, size_bytes=size_bytes)


def _jpeg_dimensions(data: bytes) -> tuple[int, int] | str:
    """Recorre los segmentos del JPEG; devuelve (ancho, alto) o el motivo del fallo."""
    if not data.startswith(SOI + b"\xff"):
        return "no empieza con el marcador JPEG de inicio (FF D8 FF)"
    if not data.endswith(EOI):
        return "no termina con el marcador JPEG de fin (FF D9)"
    end = len(data) - len(EOI)
    pos = len(SOI)
    size: tuple[int, int] | None = None
    while pos < end:
        if data[pos] != 0xFF:
            return f"se esperaba un marcador en el byte {pos}"
        while pos < end and data[pos] == 0xFF:  # bytes de relleno FF permitidos
            pos += 1
        if pos >= end:
            return "marcador incompleto antes del final"
        marker = data[pos]
        pos += 1
        if marker in _STANDALONE_MARKERS:
            continue
        if marker in (0x00, 0xD8, 0xD9):
            return f"marcador inesperado FF {marker:02X} en la cabecera"
        if pos + 2 > end:
            return f"segmento FF {marker:02X} truncado"
        length = int.from_bytes(data[pos:pos + 2], "big")
        if length < 2 or pos + length > end:
            return f"longitud inválida en el segmento FF {marker:02X}"
        segment = data[pos + 2:pos + length]
        if marker in _SOF_MARKERS:
            if len(segment) < 6:
                return "cabecera de fotograma (SOF) demasiado corta"
            height = int.from_bytes(segment[1:3], "big")
            width = int.from_bytes(segment[3:5], "big")
            if width == 0 or height == 0:
                return "la cabecera de fotograma indica dimensiones nulas"
            size = (width, height)
        if marker == _SOS:
            if size is None:
                return "comienzan los datos de imagen sin cabecera de fotograma (SOF)"
            if pos + length >= end:
                return "no hay datos de imagen tras el inicio de escaneo (SOS)"
            return size
        pos += length
    return "no hay inicio de datos de imagen (SOS)"


def validate_camera_image(
    path: str | PathLike[str],
    *,
    min_bytes: int = DEFAULT_MIN_BYTES,
    max_bytes: int = DEFAULT_MAX_BYTES,
    min_width: int | None = None,
    min_height: int | None = None,
) -> CameraImageCheck:
    """Comprueba que ``path`` es una imagen JPEG utilizable, sin abrir la cámara.

    Un archivo inexistente, que no sea un archivo normal, ilegible, fuera de los
    límites de tamaño, con estructura JPEG inválida o con dimensiones menores
    que ``min_width``/``min_height`` devuelve ``ok=False`` con el motivo; no
    lanza excepción. Los umbrales inválidos son un error de configuración y
    lanzan ValueError.
    """
    minimum = _require_positive_int("min_bytes", min_bytes)
    maximum = _require_positive_int("max_bytes", max_bytes)
    if maximum < minimum:
        raise ValueError("max_bytes debe ser mayor o igual que min_bytes")
    need_width = _optional_positive_int("min_width", min_width)
    need_height = _optional_positive_int("min_height", min_height)

    try:
        file = Path(path)
        if not file.exists():
            return _fail("el archivo no existe")
        if not file.is_file():
            return _fail("la ruta no es un archivo normal")
        size_bytes = file.stat().st_size
        if size_bytes < minimum:
            return _fail(f"el archivo ocupa {size_bytes} bytes, menos que el mínimo {minimum}", size_bytes)
        if size_bytes > maximum:
            return _fail(f"el archivo ocupa {size_bytes} bytes, más que el máximo {maximum}", size_bytes)
        with file.open("rb") as handle:
            data = handle.read(maximum + 1)
    except (OSError, TypeError, ValueError) as error:
        return _fail(f"no se pudo leer el archivo: {type(error).__name__}")

    if len(data) != size_bytes:
        return _fail("el archivo cambió de tamaño mientras se leía", size_bytes)
    result = _jpeg_dimensions(data)
    if isinstance(result, str):
        return _fail(result, size_bytes)
    width, height = result
    too_narrow = need_width is not None and width < need_width
    too_short = need_height is not None and height < need_height
    if too_narrow or too_short:
        return CameraImageCheck(
            ok=False,
            reason=f"la imagen mide {width}x{height}, menos que el mínimo exigido",
            size_bytes=size_bytes,
            width=width,
            height=height,
        )
    return CameraImageCheck(ok=True, reason="ok", size_bytes=size_bytes, width=width, height=height)
