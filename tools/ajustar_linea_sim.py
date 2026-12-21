"""Barrido determinista de kp, kd y velocidad del modo línea en la simulación.

    PYTHONPATH=src python -B tools/ajustar_linea_sim.py [--rapido]

Usa la política REAL (``LineDrivePolicy`` + ``LineFollowPolicy``) sobre ``SimWorld`` con
pistas de 2-2,5 m (recta + curva de radio 40, 60 y 100 cm + recta final con la banda
de bahía), con y sin ruido en los grises y con salida centrada o con un pequeño desvío
lateral/de ángulo. Por combinación mide: tasa de éxito (llega a la bahía sin perder la
línea), error lateral medio y máximo, tiempo hasta la bahía y nº de ciclos con la
dirección saturada. Escribe una tabla Markdown ordenada y una recomendación.

Es un ensayo de LÓGICA sobre una cinemática sencilla: lo que salga hay que validarlo en la
pista real (velocidad real, retardo de la dirección, altura de los sensores, ancho de línea).
Solo escribe en la salida estándar.
"""

from __future__ import annotations

import argparse
import math
import sys
import tempfile
from dataclasses import dataclass
from itertools import product
from pathlib import Path
from typing import Sequence, TextIO

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotica.autonomy import AutonomyConfig, DriveMode, MotionState  # noqa: E402
from robotica.grayscale_calibration import GrayscaleCalibration, load_calibration  # noqa: E402
from robotica.line_drive import LineDrivePolicy  # noqa: E402
from robotica.line_follow import LineFollowConfig, LineFollowPolicy  # noqa: E402
from robotica.simulation import (  # noqa: E402
    ADC_NOISE_STD, SimConfig, SimWorld, Track, write_sim_calibration,
)

TICK_S = 0.1  # igual que MissionConfig.tick_s
MAX_RUN_S = 120.0
WALL_CM = 300.0  # pared lejana: da lecturas válidas de ultrasonido sin obstáculo cercano
LEAD_CM = 60.0
ARC_DEG = 60.0
SATURATION_MARGIN_DEG = 0.01

KP_GRID = (12.0, 22.0, 28.0, 34.0)
KD_GRID = (0.0, 1.5, 3.0)
SPEED_GRID = (0.20, 0.25, 0.30)
RADII_CM = (40.0, 60.0, 100.0)
LENGTHS_CM = (200.0, 250.0)
NOISES = (0.0, ADC_NOISE_STD)
# (desvío lateral cm, ángulo grados): con la línea de 1,9 cm y sensores a +-2 cm, mayor desvío
# deja la línea fuera de los tres sensores desde el primer ciclo.
STARTS = ((0.0, 0.0), (1.0, 3.0), (-1.0, -3.0))
FAST = {"kp": (16.0, 22.0, 28.0), "kd": (0.0, 1.5), "speed": (0.25, 0.30), "lengths": (225.0,)}


class SimClock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


@dataclass(frozen=True)
class Scenario:
    radius_cm: float
    length_cm: float
    noise_std: float
    start_lateral_cm: float
    start_heading_deg: float
    seed: int = 1

    def track(self) -> Track:
        arc_cm = self.radius_cm * math.radians(ARC_DEG)
        return Track(lead_cm=LEAD_CM, radius_cm=self.radius_cm, arc_deg=ARC_DEG,
                     tail_cm=self.length_cm - LEAD_CM - arc_cm)


@dataclass(frozen=True)
class RunResult:
    success: bool
    mean_error_cm: float
    max_error_cm: float
    time_s: float
    saturations: int
    outcome: str


@dataclass(frozen=True)
class ComboResult:
    kp: float
    kd: float
    speed: float
    runs: int
    successes: int
    mean_error_cm: float
    max_error_cm: float
    mean_time_s: float | None
    mean_saturations: float

    @property
    def success_rate(self) -> float:
        return self.successes / self.runs


def build_scenarios(lengths: Sequence[float] = LENGTHS_CM) -> list[Scenario]:
    return [Scenario(r, length, noise, lateral, heading)
            for r, length, noise, (lateral, heading) in product(RADII_CM, lengths, NOISES, STARTS)]


def run_scenario(calibration: GrayscaleCalibration, config: LineFollowConfig, speed: float,
                 scenario: Scenario, recover_line_s: float = 0.0) -> RunResult:
    clock = SimClock()
    world = SimWorld(SimConfig(box_cm=0.0, wall_cm=WALL_CM, seed=scenario.seed,
                               start_lateral_cm=scenario.start_lateral_cm,
                               start_heading_deg=scenario.start_heading_deg,
                               adc_noise_std=scenario.noise_std),
                     clock=clock, track=scenario.track())
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=25.0, avoid_cm=45.0, clear_cm=60.0,
                              cruise_speed=speed, avoid_speed=speed)
    policy = LineDrivePolicy(autonomy, LineFollowPolicy(calibration, config), recover_line_s)
    errors: list[float] = []
    saturations = 0
    outcome, elapsed = "TIMEOUT", 0.0
    while elapsed < MAX_RUN_S:
        distance = world.read_distance().value
        command = policy.step(distance, elapsed, world.read_grayscale())
        if command.state is MotionState.STATION:
            outcome = "STATION"
            break
        if command.state is MotionState.BLOCKED:
            outcome = "BLOCKED"
            break
        if command.speed > 0:
            world.set_steering(command.steer_deg)
            world.drive_forward(command.speed)
            saturations += abs(command.steer_deg) >= config.max_steer_deg - SATURATION_MARGIN_DEG
        else:
            world.stop()
            world.center()
        x, y = world.sensor_xy()
        if command.speed > 0:
            errors.append(world.track.distance(x, y))
        clock.now += TICK_S
        elapsed += TICK_S
    mean_error = sum(errors) / len(errors) if errors else 0.0
    return RunResult(outcome == "STATION", mean_error, max(errors, default=0.0), elapsed, saturations, outcome)


def evaluate_combo(calibration: GrayscaleCalibration, kp: float, kd: float, speed: float,
                   scenarios: Sequence[Scenario], recover_line_s: float = 0.0) -> ComboResult:
    config = LineFollowConfig(kp_deg=kp, kd_deg_s=kd)
    results = [run_scenario(calibration, config, speed, s, recover_line_s) for s in scenarios]
    ok = [r for r in results if r.success]
    return ComboResult(
        kp, kd, speed, len(results), len(ok),
        sum(r.mean_error_cm for r in results) / len(results),
        max(r.max_error_cm for r in results),
        sum(r.time_s for r in ok) / len(ok) if ok else None,
        sum(r.saturations for r in results) / len(results),
    )


def sweep(calibration: GrayscaleCalibration, kps: Sequence[float], kds: Sequence[float],
          speeds: Sequence[float], scenarios: Sequence[Scenario]) -> list[ComboResult]:
    combos = [evaluate_combo(calibration, kp, kd, speed, scenarios)
              for kp, kd, speed in product(kps, kds, speeds)]
    return sorted(combos, key=_rank_key)


def _rank_key(c: ComboResult) -> tuple:
    return (-c.success_rate, c.mean_error_cm, c.mean_saturations, c.mean_time_s if c.mean_time_s is not None else math.inf)


def robust_pairs(combos: Sequence[ComboResult]) -> list[tuple[float, float, float, float, float]]:
    """(kp, kd, peor éxito entre velocidades, error medio, saturaciones) ordenado de mejor a peor."""
    pairs: dict[tuple[float, float], list[ComboResult]] = {}
    for combo in combos:
        pairs.setdefault((combo.kp, combo.kd), []).append(combo)
    rows = [(kp, kd, min(c.success_rate for c in group), sum(c.mean_error_cm for c in group) / len(group),
             sum(c.mean_saturations for c in group) / len(group)) for (kp, kd), group in pairs.items()]
    return sorted(rows, key=lambda r: (-r[2], r[3], r[4]))


def format_table(combos: Sequence[ComboResult], limit: int | None = None) -> str:
    lines = ["| # | kp | kd | velocidad | éxito | error medio cm | error máx cm | tiempo s | saturaciones |",
             "|--:|--:|--:|--:|--:|--:|--:|--:|--:|"]
    for index, c in enumerate(combos[:limit], start=1):
        time_text = "-" if c.mean_time_s is None else f"{c.mean_time_s:.1f}"
        lines.append(f"| {index} | {c.kp:g} | {c.kd:g} | {c.speed:.2f} | {c.successes}/{c.runs} "
                     f"({c.success_rate:.0%}) | {c.mean_error_cm:.2f} | {c.max_error_cm:.2f} | {time_text} "
                     f"| {c.mean_saturations:.1f} |")
    return "\n".join(lines)


def recommendation(combos: Sequence[ComboResult]) -> str:
    rows = robust_pairs(combos)
    kp, kd, worst, error, saturations = rows[0]
    current = LineFollowConfig()
    now = next((r for r in rows if r[0] == current.kp_deg and r[1] == current.kd_deg_s), None)
    text = [f"Recomendación (kp, kd que mejor funcionan en TODAS las velocidades): kp={kp:g}, kd={kd:g} "
            f"(peor éxito {worst:.0%}, error medio {error:.2f} cm, {saturations:.1f} saturaciones/ruta)."]
    if now is not None:
        text.append(f"Actuales (kp={now[0]:g}, kd={now[1]:g}): peor éxito {now[2]:.0%}, error medio "
                    f"{now[3]:.2f} cm, {now[4]:.1f} saturaciones/ruta.")
    if worst < 1.0:
        text.append("Ninguna pareja llega al 100 % en todas las pistas: no hay mejora robusta que adoptar.")
    elif now is not None and now[2] >= 1.0 and (now[3] - error) < 0.25 * now[3]:
        text.append("Mejora < 25 % sobre los actuales: conservar los valores por defecto.")
    else:
        text.append("Mejora clara y robusta: candidata a valor por defecto (pendiente de validar en pista real).")
    return "\n".join(text)


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Barrido de kp, kd y velocidad del modo línea en la simulación.")
    p.add_argument("--rapido", action="store_true", help="rejilla reducida (pruebas y vistazo rápido)")
    p.add_argument("--filas", type=int, default=15, help="filas de la tabla a mostrar (0 = todas)")
    return p


def main(argv: Sequence[str] | None = None, out: TextIO | None = None) -> int:
    args = _parser().parse_args(argv)
    out = out or sys.stdout
    if out is sys.stdout and hasattr(out, "reconfigure"):
        out.reconfigure(encoding="utf-8")  # Windows: la consola puede usar cp1252
    if args.filas < 0:
        print("--filas no puede ser negativo", file=sys.stderr)
        return 2
    grid = FAST if args.rapido else {"kp": KP_GRID, "kd": KD_GRID, "speed": SPEED_GRID, "lengths": LENGTHS_CM}
    with tempfile.TemporaryDirectory(prefix="uax-ajuste-") as tmp:
        path = Path(tmp) / "calibracion_grises_sim.json"
        write_sim_calibration(path)
        calibration = load_calibration(path)
    scenarios = build_scenarios(grid["lengths"])
    combos = sweep(calibration, grid["kp"], grid["kd"], grid["speed"], scenarios)
    print(f"# Ajuste del seguimiento de línea en simulación\n\n{len(combos)} combinaciones x {len(scenarios)} "
          f"pistas (radio {', '.join(f'{r:g}' for r in RADII_CM)} cm; longitud "
          f"{', '.join(f'{x:g}' for x in grid['lengths'])} cm; con/sin ruido; salida centrada o desviada). "
          f"Éxito = llega a la bahía sin perder la línea.\n", file=out)
    print(format_table(combos, args.filas or None), file=out)
    print(f"\n{recommendation(combos)}", file=out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
