"""Patrón de barrido de la cámara hacia el suelo (puro: no mueve nada).

La cámara apunta al suelo con una inclinación fija y hace un barrido lateral
(pan) por una lista de posiciones, con una pausa en cada una. Si el robot va
rápido el barrido se desactiva (pan fijo a 0) para no emborronar las fotos ni
mover el servo en plena marcha. Una velocidad desconocida cuenta como rápida.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterator, NamedTuple

MAX_ANGLE_DEG = 90.0
MAX_DWELL_S = 10.0


class Pose(NamedTuple):
    pan_deg: float
    tilt_deg: float
    dwell_s: float


def _finite(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


@dataclass(frozen=True)
class ScanConfig:
    tilt_deg: float = -30.0
    pan_positions: tuple[float, ...] = (-30.0, 0.0, 30.0, 0.0)
    dwell_s: float = 0.6
    fixed_pan_above_speed: float = 0.5

    def __post_init__(self) -> None:
        if not _finite(self.tilt_deg) or abs(self.tilt_deg) > MAX_ANGLE_DEG:
            raise ValueError(f"tilt_deg debe ser un número entre -{MAX_ANGLE_DEG:g} y {MAX_ANGLE_DEG:g}")
        positions = self.pan_positions
        if not isinstance(positions, tuple) or not positions:
            raise ValueError("pan_positions debe ser una tupla no vacía")
        if not all(_finite(p) and abs(p) <= MAX_ANGLE_DEG for p in positions):
            raise ValueError(f"cada pan debe ser un número entre -{MAX_ANGLE_DEG:g} y {MAX_ANGLE_DEG:g}")
        if not _finite(self.dwell_s) or not 0 < self.dwell_s <= MAX_DWELL_S:
            raise ValueError(f"dwell_s debe estar en (0, {MAX_DWELL_S:g}]")
        if not _finite(self.fixed_pan_above_speed) or self.fixed_pan_above_speed < 0:
            raise ValueError("fixed_pan_above_speed debe ser un número >= 0")


class ScanPattern:
    """Secuencia cíclica de poses; sin estado, así que es segura entre hilos."""

    def __init__(self, config: ScanConfig | None = None) -> None:
        self.config = config or ScanConfig()

    def is_fixed(self, speed: float | None) -> bool:
        """True si hay que mantener pan 0 (velocidad alta o desconocida)."""
        if speed is None or not _finite(speed):
            return True
        return abs(speed) > self.config.fixed_pan_above_speed

    def pose_at(self, index: int, speed: float | None) -> Pose:
        cfg = self.config
        pan = 0.0 if self.is_fixed(speed) else float(cfg.pan_positions[index % len(cfg.pan_positions)])
        return Pose(pan, float(cfg.tilt_deg), float(cfg.dwell_s))

    def poses(self, speed: float | None) -> Iterator[Pose]:
        """Secuencia infinita de poses para una velocidad dada."""
        index = 0
        while True:
            yield self.pose_at(index, speed)
            index += 1
