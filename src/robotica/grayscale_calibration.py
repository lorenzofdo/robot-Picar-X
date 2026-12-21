"""Calibración de solo lectura de los tres sensores de escala de grises.

El operador coloca los tres sensores sobre el SUELO, luego sobre la LÍNEA y,
opcionalmente, sobre la MARCA de la bahía, con el robot detenido. Para cada
superficie se toman ``N`` lecturas por canal y se calculan media, desviación y
rango. Por canal se deriva:

- ``umbral``: punto medio entre suelo y línea.
- ``polaridad``: ``+1`` si la línea da valores MAYORES que el suelo, ``-1`` si
  MENORES. Es por canal: el 12 nov el canal A2 mostró polaridad distinta.
- ``margen``: ``|línea - suelo| / desviación_combinada``, donde la desviación
  combinada es ``sqrt((s_suelo² + s_línea²) / 2)`` con un mínimo de
  ``MIN_STD`` (cuantización del ADC). Se rechaza si es inferior a
  ``MIN_MARGIN_SIGMA`` (3) o si la separación absoluta es menor de
  ``MIN_SEPARATION`` cuentas ADC.

Modo BARRIDO de la línea (``--linea-barrido``, para cinta estrecha: no caben los tres
sensores encima a la vez): tras el suelo, el operador desliza el robot A MANO de lado,
despacio, cruzando la cinta entera durante ``--barrido-s`` segundos. Cada canal guarda como
«línea» sus muestras más alejadas del suelo (el ``SWEEP_DARKEST_FRACTION`` = 10 % más
oscuro, o más claro si su polaridad es inversa; al menos ``MIN_SAMPLES``): media y
desviación de esas muestras, es decir, el valor con la cinta justo debajo de ESE sensor. Un
barrido que no cruza la cinta se rechaza por margen. El JSON no cambia de formato.

Este módulo NUNCA mueve motores: solo crea un lector de solo lectura. El lector
se inyecta, de modo que las pruebas no necesitan SDK. El fichero JSON resultante
(``calibracion_grises.json``) es local del robot y no debe subirse a Git.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from typing import TextIO

from robotica.contracts import ObservationQuality
from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, ReadOnlySensorBackend
from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend
from robotica.sensor_ids import GRAYSCALE_CENTER, GRAYSCALE_LEFT, GRAYSCALE_RIGHT
from robotica.sensor_probe import _adc_channel, build_bindings

CHANNEL_NAMES = ("izquierdo", "central", "derecho")
SENSOR_ID_BY_NAME = {
    "izquierdo": GRAYSCALE_LEFT,
    "central": GRAYSCALE_CENTER,
    "derecho": GRAYSCALE_RIGHT,
}
ADC_MAX = 4095.0  # ADC de 12 bits de la Robot HAT
MIN_STD = 1.0  # cuentas ADC: evita márgenes infinitos con lecturas cuantizadas
MIN_MARGIN_SIGMA = 3.0
MIN_SEPARATION = 50.0  # cuentas ADC entre suelo y línea
MAX_EXTRA_FLOORS = 2  # suelos de otro color además del primero (--suelos-extra)
MARK_MIN_FLOOR_SIGMA = 2.0  # una lectura es MARCA solo si se aleja del suelo >= k·s_suelo
MIN_SAMPLES = 5
MAX_SAMPLES = 200
FORMAT_VERSION = 1
SWEEP_DARKEST_FRACTION = 0.10
MIN_SWEEP_SAMPLES = 20
MAX_SWEEP_SAMPLES = 3000
MIN_SWEEP_S = 1.0
MAX_SWEEP_S = 30.0
DEFAULT_SWEEP_S = 4.0
DEFAULT_OUTPUT = "calibracion_grises.json"
_REL_TOL = 1e-6

SURFACE_FLOOR = "SUELO"
SURFACE_LINE = "LINEA"
SURFACE_MARK = "MARCA"

# Lectura simultánea de los tres canales: nombre -> valor (None si no es válida).
TripletReader = Callable[[], Mapping[str, float | None]]


class CalibrationError(ValueError):
    """Calibración imposible, rechazada o con fichero inválido."""


@dataclass(frozen=True)
class SurfaceStats:
    """Estadísticas de las lecturas de un canal sobre una superficie."""

    mean: float
    std: float
    minimum: float
    maximum: float
    n: int

    @classmethod
    def from_samples(cls, values: Sequence[float]) -> "SurfaceStats":
        if len(values) < MIN_SAMPLES:
            raise CalibrationError(f"se necesitan al menos {MIN_SAMPLES} lecturas")
        if not all(_valid_adc(v) for v in values):
            raise CalibrationError("lecturas fuera de 0..4095 o no finitas")
        n = len(values)
        mean = math.fsum(values) / n
        variance = math.fsum((v - mean) ** 2 for v in values) / (n - 1)
        return cls(mean, math.sqrt(variance), min(values), max(values), n)

    def to_dict(self) -> dict[str, float | int]:
        return {"media": self.mean, "desviacion": self.std, "minimo": self.minimum,
                "maximo": self.maximum, "n": self.n}

    @classmethod
    def from_dict(cls, data: object) -> "SurfaceStats":
        if not isinstance(data, dict):
            raise CalibrationError("estadísticas mal formadas")
        try:
            numbers = [data["media"], data["desviacion"], data["minimo"], data["maximo"]]
            n = data["n"]
        except KeyError as exc:
            raise CalibrationError(f"falta la clave {exc.args[0]} en estadísticas") from None
        if not all(_is_number(x) for x in numbers) or isinstance(n, bool) or not isinstance(n, int) or n < 2:
            raise CalibrationError("estadísticas con valores no numéricos")
        mean, std, low, high = (float(x) for x in numbers)
        if std < 0 or not low <= mean <= high or not _valid_adc(low) or not _valid_adc(high):
            raise CalibrationError("estadísticas incoherentes")
        return cls(mean, std, low, high, n)


def _is_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _valid_adc(value: object) -> bool:
    return _is_number(value) and 0.0 <= float(value) <= ADC_MAX  # type: ignore[arg-type]


def _separation_sigma(a: SurfaceStats, b: SurfaceStats) -> float:
    pooled = math.sqrt((max(a.std, MIN_STD) ** 2 + max(b.std, MIN_STD) ** 2) / 2.0)
    return abs(a.mean - b.mean) / pooled


@dataclass(frozen=True)
class ChannelCalibration:
    """Calibración de un canal: suelo, línea y (opcional) marca."""

    channel: str  # canal ADC, p. ej. "A0"
    floor: SurfaceStats
    line: SurfaceStats
    mark: SurfaceStats | None = None

    @property
    def floor_value(self) -> float:
        return self.floor.mean

    @property
    def line_value(self) -> float:
        return self.line.mean

    @property
    def mark_value(self) -> float | None:
        return self.mark.mean if self.mark else None

    @property
    def threshold(self) -> float:
        return (self.floor.mean + self.line.mean) / 2.0

    @property
    def polarity(self) -> int:
        """+1 si la línea da valores mayores que el suelo, -1 si menores."""
        return 1 if self.line.mean > self.floor.mean else -1

    @property
    def margin(self) -> float:
        return _separation_sigma(self.floor, self.line)

    def problems(self, min_margin: float = MIN_MARGIN_SIGMA) -> list[str]:
        found: list[str] = []
        separation = abs(self.line.mean - self.floor.mean)
        if separation < MIN_SEPARATION:
            found.append(f"separación suelo/línea de solo {separation:.0f} cuentas (mínimo {MIN_SEPARATION:.0f})")
        if self.margin < min_margin:
            found.append(f"margen {self.margin:.1f} desviaciones (mínimo {min_margin:g})")
        if self.mark is not None:
            for label, other in (("suelo", self.floor), ("línea", self.line)):
                sigma = _separation_sigma(self.mark, other)
                if sigma < min_margin or abs(self.mark.mean - other.mean) < MIN_SEPARATION:
                    found.append(f"la marca no se distingue de la {label} ({sigma:.1f} desviaciones)")
        return found

    def position(self, value: float) -> float:
        """Posición sobre la línea 0 (suelo) .. 1 (línea), respetando la polaridad."""
        span = self.line.mean - self.floor.mean
        return min(1.0, max(0.0, (value - self.floor.mean) / span))

    def classify(self, value: float, use_mark: bool) -> str:
        """Superficie cuyo valor medio está más cerca de ``value``.

        MARCA exige además alejarse del suelo, hacia el lado de la marca, al menos
        ``MARK_MIN_FLOOR_SIGMA`` desviaciones del suelo: una mancha clara de moqueta no
        basta. No descarta lecturas reales de la marca: una calibración válida separa
        marca y suelo >= 3 desviaciones combinadas, y 2·s_suelo <= 2,83 de ellas.
        """
        candidates = [(SURFACE_FLOOR, self.floor.mean), (SURFACE_LINE, self.line.mean)]
        if use_mark and self.mark is not None:
            candidates.append((SURFACE_MARK, self.mark.mean))
        surface = min(candidates, key=lambda item: abs(value - item[1]))[0]
        if surface == SURFACE_MARK and not self._beyond_floor(value, self.mark.mean):  # type: ignore[union-attr]
            return min(candidates[:2], key=lambda item: abs(value - item[1]))[0]
        return surface

    def beyond_floor_toward_line(self, value: float) -> bool:
        """True si ``value`` se aleja del suelo hacia la línea >= ``MARK_MIN_FLOOR_SIGMA`` desviaciones."""
        return self._beyond_floor(value, self.line.mean)

    def _beyond_floor(self, value: float, target: float) -> bool:
        direction = 1.0 if target > self.floor.mean else -1.0
        return (value - self.floor.mean) * direction >= MARK_MIN_FLOOR_SIGMA * max(self.floor.std, MIN_STD)

    def to_dict(self) -> dict[str, object]:
        stats = {"suelo": self.floor.to_dict(), "linea": self.line.to_dict()}
        if self.mark is not None:
            stats["marca"] = self.mark.to_dict()
        return {
            "canal": self.channel, "valor_suelo": self.floor_value, "valor_linea": self.line_value,
            "valor_marca": self.mark_value, "umbral": self.threshold, "polaridad": self.polarity,
            "margen": self.margin, "estadisticas": stats,
        }

    @classmethod
    def from_dict(cls, data: object) -> "ChannelCalibration":
        if not isinstance(data, dict) or not isinstance(data.get("estadisticas"), dict):
            raise CalibrationError("canal de calibración mal formado")
        stats = data["estadisticas"]
        channel = data.get("canal")
        if not isinstance(channel, str):
            raise CalibrationError("falta el canal ADC")
        try:
            _adc_channel(channel)
            floor = SurfaceStats.from_dict(stats.get("suelo"))
            line = SurfaceStats.from_dict(stats.get("linea"))
            mark = SurfaceStats.from_dict(stats["marca"]) if stats.get("marca") is not None else None
        except Exception as exc:  # argparse.ArgumentTypeError o CalibrationError
            raise CalibrationError(f"canal {channel!r}: {exc}") from None
        result = cls(channel, floor, line, mark)
        result._check_derived(data)
        return result

    def _check_derived(self, data: dict) -> None:
        expected = self.to_dict()
        for key in ("valor_suelo", "valor_linea", "umbral", "margen"):
            if not _close(data.get(key), expected[key]):
                raise CalibrationError(f"canal {self.channel}: {key} no coincide con las estadísticas")
        if data.get("polaridad") != self.polarity:
            raise CalibrationError(f"canal {self.channel}: polaridad no coincide con las estadísticas")
        stored_mark = data.get("valor_marca")
        if (stored_mark is None) != (self.mark is None) or (
                stored_mark is not None and not _close(stored_mark, self.mark_value)):
            raise CalibrationError(f"canal {self.channel}: valor_marca no coincide con las estadísticas")


def _close(a: object, b: object) -> bool:
    return _is_number(a) and _is_number(b) and math.isclose(float(a), float(b), rel_tol=_REL_TOL, abs_tol=1e-9)


@dataclass(frozen=True)
class GrayscaleCalibration:
    left: ChannelCalibration
    center: ChannelCalibration
    right: ChannelCalibration

    @property
    def channels(self) -> tuple[ChannelCalibration, ChannelCalibration, ChannelCalibration]:
        return (self.left, self.center, self.right)

    @property
    def has_mark(self) -> bool:
        return all(c.mark is not None for c in self.channels)

    def problems(self, min_margin: float = MIN_MARGIN_SIGMA) -> list[str]:
        return [f"{name} ({channel.channel}): {problem}"
                for name, channel in zip(CHANNEL_NAMES, self.channels)
                for problem in channel.problems(min_margin)]

    def require_valid(self, min_margin: float = MIN_MARGIN_SIGMA) -> None:
        problems = self.problems(min_margin)
        if problems:
            raise CalibrationError("calibración rechazada: " + "; ".join(problems))

    def to_dict(self, created: datetime | None = None) -> dict[str, object]:
        stamp = (created or datetime.now(timezone.utc)).isoformat()
        return {"version": FORMAT_VERSION, "creado": stamp,
                "canales": {name: ch.to_dict() for name, ch in zip(CHANNEL_NAMES, self.channels)}}

    @classmethod
    def from_dict(cls, data: object) -> "GrayscaleCalibration":
        if not isinstance(data, dict) or data.get("version") != FORMAT_VERSION:
            raise CalibrationError(f"formato de calibración no soportado (se espera version {FORMAT_VERSION})")
        channels = data.get("canales")
        if not isinstance(channels, dict) or set(channels) != set(CHANNEL_NAMES):
            raise CalibrationError("la calibración debe tener los canales izquierdo, central y derecho")
        left, center, right = (ChannelCalibration.from_dict(channels[n]) for n in CHANNEL_NAMES)
        if len({left.channel, center.channel, right.channel}) != 3:
            raise CalibrationError("dos sensores comparten el mismo canal ADC")
        return cls(left, center, right)


def save_calibration(path: str | os.PathLike[str], calibration: GrayscaleCalibration) -> None:
    """Escritura atómica del JSON (fichero temporal + reemplazo)."""
    target = Path(path)
    payload = json.dumps(calibration.to_dict(), ensure_ascii=False, indent=2) + "\n"
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(dir=target.parent, prefix=".calib_", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(payload)
        os.replace(tmp_name, target)
    except BaseException:
        Path(tmp_name).unlink(missing_ok=True)
        raise


BLACK_FRACTION_RANGE = (0.1, 0.5)


def focus_on_black(calibration: GrayscaleCalibration, fraction: float) -> GrayscaleCalibration:
    """Copia en la que solo cuenta como LÍNEA lo muy parecido al negro de la cinta (suelos de varios colores).

    El suelo efectivo de cada canal se acerca a la línea: ``línea + (suelo - línea)·2·fraction``. Con
    ``fraction`` 0,5 no cambia nada; con 0,25 el umbral queda a un cuarto del camino entre la cinta y el
    suelo calibrado, y cualquier suelo más claro que ese umbral (gris, madera...) cuenta como SUELO.
    No modifica ``calibration``.
    """
    low, high = BLACK_FRACTION_RANGE
    if isinstance(fraction, bool) or not _is_number(fraction) or not low <= fraction <= high:
        raise CalibrationError(f"la fracción de negro debe estar entre {low:g} y {high:g}")

    def channel(ch: ChannelCalibration) -> ChannelCalibration:
        mean = ch.line.mean + (ch.floor.mean - ch.line.mean) * 2.0 * fraction
        floor = replace(ch.floor, mean=mean, minimum=min(ch.floor.minimum, mean), maximum=max(ch.floor.maximum, mean))
        return replace(ch, floor=floor)

    return GrayscaleCalibration(channel(calibration.left), channel(calibration.center), channel(calibration.right))


def load_calibration(path: str | os.PathLike[str]) -> GrayscaleCalibration:
    """Carga y valida un JSON de calibración; exige márgenes suficientes."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise CalibrationError(f"no se pudo leer la calibración {path}: {exc}") from None
    calibration = GrayscaleCalibration.from_dict(data)
    calibration.require_valid()
    return calibration


def collect_surface(read_triplet: TripletReader, *, samples: int, interval_s: float,
                    sleep: Callable[[float], None], surface: str) -> dict[str, SurfaceStats]:
    """Toma ``samples`` lecturas de los tres canales; cualquier lectura inválida aborta."""
    if not MIN_SAMPLES <= samples <= MAX_SAMPLES:
        raise CalibrationError(f"samples debe estar entre {MIN_SAMPLES} y {MAX_SAMPLES}")
    values: dict[str, list[float]] = {name: [] for name in CHANNEL_NAMES}
    for index in range(samples):
        reading = read_triplet()
        for name in CHANNEL_NAMES:
            value = reading.get(name)
            if not _valid_adc(value):
                raise CalibrationError(f"lectura inválida en el sensor {name} sobre {surface} (muestra {index + 1})")
            values[name].append(float(value))  # type: ignore[arg-type]
        if index < samples - 1:
            sleep(interval_s)
    return {name: SurfaceStats.from_samples(values[name]) for name in CHANNEL_NAMES}


def collect_line_sweep(read_triplet: TripletReader, *, samples: int, interval_s: float,
                       sleep: Callable[[float], None], floor: Mapping[str, SurfaceStats],
                       names: Sequence[str] = CHANNEL_NAMES) -> dict[str, SurfaceStats]:
    """Barrido cruzando la cinta: por canal, estadísticas de las muestras más alejadas del suelo.

    El lado (más oscuro o más claro que el suelo) lo decide la muestra más alejada, así la
    polaridad sigue siendo por canal. Cualquier lectura inválida aborta.
    """
    if not MIN_SWEEP_SAMPLES <= samples <= MAX_SWEEP_SAMPLES:
        raise CalibrationError(f"el barrido necesita entre {MIN_SWEEP_SAMPLES} y {MAX_SWEEP_SAMPLES} lecturas")
    values: dict[str, list[float]] = {name: [] for name in names}
    for index in range(samples):
        reading = read_triplet()
        for name in names:
            value = reading.get(name)
            if not _valid_adc(value):
                raise CalibrationError(f"lectura inválida en el sensor {name} durante el barrido (muestra {index + 1})")
            values[name].append(float(value))  # type: ignore[arg-type]
        if index < samples - 1:
            sleep(interval_s)
    keep = max(MIN_SAMPLES, math.ceil(SWEEP_DARKEST_FRACTION * samples))
    result: dict[str, SurfaceStats] = {}
    for name in names:
        base = floor[name].mean
        extreme = max(values[name], key=lambda v: abs(v - base))
        side = 1.0 if extreme >= base else -1.0
        ranked = sorted(values[name], key=lambda v: (v - base) * side, reverse=True)
        result[name] = SurfaceStats.from_samples(ranked[:keep])
    return result


def calibrate(read_triplet: TripletReader, adc_channels: Mapping[str, str], *, samples: int = 20,
              interval_s: float = 0.05, with_mark: bool = False,
              prompt: Callable[[str], None] = lambda surface: None,
              sleep: Callable[[float], None] = time.sleep,
              min_margin: float = MIN_MARGIN_SIGMA,
              line_sweep_s: float | None = None, extra_floors: int = 0) -> GrayscaleCalibration:
    """Ejecuta la secuencia suelo -> línea (-> marca) y devuelve una calibración válida o falla.

    ``line_sweep_s``: si se indica, la LÍNEA se calibra por barrido durante esos segundos
    (``round(line_sweep_s / interval_s)`` lecturas; ver ``collect_line_sweep``).
    ``extra_floors``: suelos de otro color (0-``MAX_EXTRA_FLOORS``) tras el primero. Cada sensor usa como
    suelo el MÁS PARECIDO a la línea (el umbral queda entre ese suelo y la cinta; los suelos más claros
    siguen clasificándose como suelo); si alguno no se separa de la línea, se rechaza por margen.
    """
    if not isinstance(extra_floors, int) or not 0 <= extra_floors <= MAX_EXTRA_FLOORS:
        raise CalibrationError(f"extra_floors debe estar entre 0 y {MAX_EXTRA_FLOORS}")
    floors = [SURFACE_FLOOR] + [f"{SURFACE_FLOOR}{n}" for n in range(2, extra_floors + 2)]
    surfaces = floors + [SURFACE_LINE] + ([SURFACE_MARK] if with_mark else [])
    stats: dict[str, dict[str, SurfaceStats]] = {}
    for surface in surfaces:
        prompt(surface)
        if surface == SURFACE_LINE and line_sweep_s is not None:
            stats[surface] = collect_line_sweep(read_triplet, samples=round(line_sweep_s / interval_s),
                                                interval_s=interval_s, sleep=sleep, floor=stats[SURFACE_FLOOR])
            continue
        stats[surface] = collect_surface(read_triplet, samples=samples, interval_s=interval_s,
                                         sleep=sleep, surface=surface)
    def floor_for(name: str) -> SurfaceStats:
        line_mean = stats[SURFACE_LINE][name].mean
        return min((stats[f][name] for f in floors), key=lambda s: abs(s.mean - line_mean))

    channels = [ChannelCalibration(adc_channels[name], floor_for(name), stats[SURFACE_LINE][name],
                                   stats[SURFACE_MARK][name] if with_mark else None)
                for name in CHANNEL_NAMES]
    calibration = GrayscaleCalibration(*channels)
    calibration.require_valid(min_margin)
    return calibration


def add_floors(calibration: GrayscaleCalibration, read_triplet: TripletReader, count: int, *, samples: int = 20,
               interval_s: float = 0.05, prompt: Callable[[str], None] = lambda surface: None,
               sleep: Callable[[float], None] = time.sleep,
               min_margin: float = MIN_MARGIN_SIGMA) -> tuple[GrayscaleCalibration, list[dict[str, SurfaceStats]]]:
    """Mantiene la línea (y marca) ya calibradas y mide ``count`` suelos más. Cada canal se queda con el
    suelo más parecido a la línea (el de antes o uno nuevo); falla si alguno no se distingue de la cinta.
    Devuelve la calibración nueva (sin modificar la original) y las lecturas de cada suelo nuevo."""
    if isinstance(count, bool) or not isinstance(count, int) or not 1 <= count <= MAX_EXTRA_FLOORS:
        raise CalibrationError(f"hay que añadir entre 1 y {MAX_EXTRA_FLOORS} suelos")
    measured = []
    for n in range(2, count + 2):
        surface = f"{SURFACE_FLOOR}{n}"
        prompt(surface)
        measured.append(collect_surface(read_triplet, samples=samples, interval_s=interval_s, sleep=sleep,
                                        surface=surface))

    def merged(name: str, ch: ChannelCalibration) -> ChannelCalibration:
        floors = [ch.floor] + [m[name] for m in measured]
        for floor in floors:  # cada suelo, por sí solo, debe separarse de la cinta
            problems = replace(ch, floor=floor, mark=None).problems(min_margin)
            if problems:
                raise CalibrationError(f"un suelo se confunde con la cinta en el sensor {name}: {'; '.join(problems)}")
        return replace(ch, floor=min(floors, key=lambda s: abs(s.mean - ch.line.mean)))

    result = GrayscaleCalibration(*(merged(name, ch) for name, ch in zip(CHANNEL_NAMES, calibration.channels)))
    result.require_valid(min_margin)
    return result, measured


def describe(calibration: GrayscaleCalibration) -> str:
    lines = []
    for name, ch in zip(CHANNEL_NAMES, calibration.channels):
        sense = "mayor" if ch.polarity > 0 else "menor"
        mark = f" marca={ch.mark_value:.0f}" if ch.mark is not None else ""
        lines.append(
            f"{name:<9} {ch.channel}: suelo={ch.floor_value:.0f}±{ch.floor.std:.1f} "
            f"[{ch.floor.minimum:.0f}-{ch.floor.maximum:.0f}] línea={ch.line_value:.0f}±{ch.line.std:.1f} "
            f"[{ch.line.minimum:.0f}-{ch.line.maximum:.0f}]{mark} umbral={ch.threshold:.0f} "
            f"polaridad=línea {sense} que suelo margen={ch.margin:.1f}σ")
    return "\n".join(lines)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="calibrate_grayscale.sh",
        description=("Calibra en solo lectura los sensores de grises (suelo, línea y marca opcional). "
                     "Robot detenido: nunca mueve motores."))
    parser.add_argument("--izquierdo", type=_adc_channel, default="A0", metavar="AN",
                        help="Canal ADC del sensor izquierdo (por defecto A0)")
    parser.add_argument("--central", type=_adc_channel, default="A1", metavar="AN",
                        help="Canal ADC del sensor central (por defecto A1)")
    parser.add_argument("--derecho", type=_adc_channel, default="A2", metavar="AN",
                        help="Canal ADC del sensor derecho (por defecto A2)")
    parser.add_argument("--con-marca", action="store_true", help="Calibra también la marca de la bahía")
    parser.add_argument("--linea-barrido", action="store_true",
                        help="cinta estrecha: la LÍNEA se calibra deslizando el robot de lado, cruzando la cinta "
                             "(cada sensor guarda sus lecturas más oscuras); suelo y marca, igual que siempre")
    parser.add_argument("--barrido-s", type=float, default=DEFAULT_SWEEP_S,
                        help=f"segundos del barrido de la línea ({MIN_SWEEP_S:g}-{MAX_SWEEP_S:g}; por defecto "
                             f"{DEFAULT_SWEEP_S:g}); solo con --linea-barrido")
    parser.add_argument("--suelos-extra", type=int, default=0, choices=range(0, MAX_EXTRA_FLOORS + 1),
                        metavar="N", help=f"suelos de otro color además del primero (0-{MAX_EXTRA_FLOORS}): "
                                          "la cinta se distingue de todos")
    parser.add_argument("--anadir-suelos", type=int, default=0, choices=range(0, MAX_EXTRA_FLOORS + 1),
                        metavar="N", help="mantiene la calibración guardada (suelo y cinta) y solo mide N suelos "
                                          "más (1-2); guarda copia en .bak")
    parser.add_argument("--muestras", type=int, default=20, help=f"Lecturas por superficie ({MIN_SAMPLES}-{MAX_SAMPLES})")
    parser.add_argument("--intervalo", type=float, default=0.05, help="Segundos entre lecturas (0.01-2)")
    parser.add_argument("--salida", default=DEFAULT_OUTPUT, help=f"JSON de salida (por defecto {DEFAULT_OUTPUT})")
    parser.add_argument("--sobrescribir", action="store_true", help="Permite reemplazar un fichero existente")
    parser.add_argument("--cableado-verificado", action="store_true",
                        help="Declaración de quien ejecuta de haber comprobado cada canal (sin ella no se accede a la HAT)")
    return parser


def _make_triplet_reader(args: argparse.Namespace, backend: ReadOnlySensorBackend,
                         clock: Callable[[], datetime]) -> TripletReader:
    grayscale = {SENSOR_ID_BY_NAME[name]: getattr(args, name) for name in CHANNEL_NAMES}
    bindings = build_bindings(ultrasonic=None, grayscale=grayscale, verified=args.cableado_verificado)
    reader = ReadOnlyHardwareSensorReader(backend, bindings, clock=clock)

    def read_triplet() -> dict[str, float | None]:
        out: dict[str, float | None] = {}
        for name in CHANNEL_NAMES:
            obs = reader.read(SENSOR_ID_BY_NAME[name])
            out[name] = obs.value if obs.quality is ObservationQuality.VALID else None
        return out

    return read_triplet


def _prompt_text(surface: str, sweep_s: float | None, input_fn: Callable[[str], str]) -> None:
    """Pide colocar el robot (o, con barrido, deslizarlo cruzando la cinta) y espera Enter."""
    if surface == SURFACE_LINE and sweep_s is not None:
        input_fn(f"Robot con los motores PARADOS. Ponlo con los tres sensores sobre el SUELO a un lado de la "
                 f"cinta; al pulsar Enter deslízalo a mano, de lado y despacio, cruzando la cinta entera "
                 f"hasta el otro lado durante {sweep_s:g} s... ")
        return
    where = {SURFACE_FLOOR: "el SUELO (sin línea)", SURFACE_LINE: "la LÍNEA",
             SURFACE_MARK: "la MARCA de la bahía"}.get(surface)
    if where is None:  # suelo extra: suelo2, suelo3
        where = f"el SUELO nº {surface[len(SURFACE_FLOOR):]} (el de otro color, sin línea)"
    input_fn(f"Robot DETENIDO. Coloca los tres sensores sobre {where} y pulsa Enter... ")


def main(argv: Sequence[str] | None = None, *, module_loader: Callable[[], object] | None = None,
         clock: Callable[[], datetime] | None = None, sleep: Callable[[float], None] = time.sleep,
         stdout: TextIO | None = None, input_fn: Callable[[str], str] = input,
         backend: ReadOnlySensorBackend | None = None) -> int:
    """0 = calibración guardada; 1 = rechazada o fallo de lectura; 2 = uso incorrecto."""
    out = stdout if stdout is not None else sys.stdout
    parser = _parser()
    args = parser.parse_args(argv)
    if not MIN_SAMPLES <= args.muestras <= MAX_SAMPLES:
        parser.error(f"--muestras debe estar entre {MIN_SAMPLES} y {MAX_SAMPLES}")
    if not (math.isfinite(args.intervalo) and 0.01 <= args.intervalo <= 2.0):
        parser.error("--intervalo debe estar entre 0.01 y 2 segundos")
    if not (math.isfinite(args.barrido_s) and MIN_SWEEP_S <= args.barrido_s <= MAX_SWEEP_S):
        parser.error(f"--barrido-s debe estar entre {MIN_SWEEP_S:g} y {MAX_SWEEP_S:g} segundos")
    sweep_samples = round(args.barrido_s / args.intervalo)
    if args.linea_barrido and not MIN_SWEEP_SAMPLES <= sweep_samples <= MAX_SWEEP_SAMPLES:
        parser.error(f"--barrido-s/--intervalo dan {sweep_samples} lecturas (entre {MIN_SWEEP_SAMPLES} y "
                     f"{MAX_SWEEP_SAMPLES})")
    if not args.cableado_verificado:
        parser.error("falta --cableado-verificado: sin esa declaración no se accede a la HAT")
    adc_channels = {name: getattr(args, name) for name in CHANNEL_NAMES}
    if len(set(adc_channels.values())) != 3:
        parser.error("los tres sensores deben usar canales ADC distintos")
    target = Path(args.salida)

    if args.anadir_suelos:
        if not target.exists():
            parser.error(f"{target} no existe: calibra primero suelo y cinta")
    elif target.exists() and not args.sobrescribir:
        parser.error(f"{target} ya existe; usa --sobrescribir para reemplazarlo")
    clock = clock or (lambda: datetime.now(timezone.utc))
    if backend is None:
        options: dict[str, object] = {"clock": clock}
        if module_loader is not None:
            options["module_loader"] = module_loader
        backend = RobotHatV4ReadOnlyBackend(**options)
    read_triplet = _make_triplet_reader(args, backend, clock)

    sweep_s = args.barrido_s if args.linea_barrido else None

    def prompt(surface: str) -> None:
        _prompt_text(surface, sweep_s, input_fn)

    print("Calibración de solo lectura: no crea Picarx(), PWM, servos ni motores.", file=out)
    if args.anadir_suelos:
        return _add_floors_main(args, target, read_triplet, prompt, sleep, out)
    try:
        calibration = calibrate(read_triplet, adc_channels, samples=args.muestras, interval_s=args.intervalo,
                                with_mark=args.con_marca, prompt=prompt, sleep=sleep, line_sweep_s=sweep_s,
                                extra_floors=args.suelos_extra)
    except CalibrationError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        print("No se guardó ningún fichero.", file=sys.stderr)
        return 1
    except (KeyboardInterrupt, EOFError):
        print("Calibración interrumpida: no se guardó nada.", file=sys.stderr)
        return 130
    print(describe(calibration), file=out)
    save_calibration(target, calibration)
    print(f"Calibración guardada en {target} (no subir a Git).", file=out)
    return 0


def _add_floors_main(args: argparse.Namespace, target: Path, read_triplet: TripletReader,
                     prompt: Callable[[str], None], sleep: Callable[[float], None], out: TextIO) -> int:
    try:
        previous = load_calibration(target)
        calibration, measured = add_floors(previous, read_triplet, args.anadir_suelos, samples=args.muestras,
                                           interval_s=args.intervalo, prompt=prompt, sleep=sleep)
    except CalibrationError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        print("No se cambió la calibración.", file=sys.stderr)
        return 1
    except (KeyboardInterrupt, EOFError):
        print("Interrumpido: no se cambió la calibración.", file=sys.stderr)
        return 130
    for n, floor in enumerate(measured, start=2):
        values = " ".join(f"{name}={floor[name].mean:.0f}±{floor[name].std:.1f}" for name in CHANNEL_NAMES)
        print(f"suelo {n}: {values}", file=out)
    backup = target.with_name(target.name + ".bak")
    backup.write_bytes(target.read_bytes())
    print(describe(calibration), file=out)
    save_calibration(target, calibration)
    print(f"Suelos añadidos en {target} (copia anterior en {backup.name}; no subir a Git).", file=out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
