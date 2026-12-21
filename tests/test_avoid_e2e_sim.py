"""Sorteo del bloque en la pista simulada (SimWorld): política real de línea + AvoidManeuverPolicy.

Ensayo de LÓGICA con cinemática sencilla (Ackermann, ~6 cm/s a 0,25): no sustituye al previo en el robot. Muestra
que con los tiempos por defecto un bloque ancho NO se rodea (parada segura) y que con tiempos calibrados para un
bloque estrecho el robot encuentra la línea y llega a la bahía. El bloque simulado se estrecha parcheando
``BOX_HALF_WIDTH_CM``.
"""

from __future__ import annotations

import unittest
from unittest import mock

import robotica.simulation as simulation
from robotica.autonomy import AutonomyConfig, DriveMode, MotionState
from robotica.avoid_maneuver import AvoidConfig, AvoidManeuverPolicy
from robotica.line_drive import LineDrivePolicy
from robotica.line_follow import LineFollowPolicy
from robotica.simulation import SimConfig, SimWorld
from test_line_e2e_sim import BLOCK_TRACK, LIMIT_S, STOP_CM, TICK_S, calibration

NARROW_BLOCK_HALF_CM = 8.0
CALIBRATED = AvoidConfig(exit_s=2.0, parallel_s=1.0, return_max_s=5.0)


def run(config: AvoidConfig):
    """Línea hasta parar ante el bloque, sorteo y línea nueva. Devuelve (resultado, mundo, distancia mínima)."""
    now = [1000.0]
    world = SimWorld(SimConfig(box_cm=100.0, wall_cm=300.0, adc_noise_std=0.0), clock=lambda: now[0],
                     track=BLOCK_TRACK)
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=STOP_CM, avoid_cm=45.0, clear_cm=60.0,
                              cruise_speed=0.30, avoid_speed=0.30, clear_confirm_s=0.3)

    def new_line():
        return LineDrivePolicy(autonomy, LineFollowPolicy(calibration()))

    line, maneuver, started, elapsed, closest, result = new_line(), None, 0.0, 0.0, float("inf"), None
    leg_start = 0.0
    while elapsed < LIMIT_S:
        distance = world.read_distance().value
        gray = world.read_grayscale()
        if maneuver is None:
            command = line.step(distance, elapsed - leg_start, gray)
            if command.state is MotionState.HOLD and command.reason == "OBSTACLE_STOP_DISTANCE" and elapsed > 1.0:
                world.stop()
                maneuver = AvoidManeuverPolicy(config, stop_cm=STOP_CM, avoid_speed=0.25,
                                               classify_gray=line.classify_gray)
                started = elapsed
                continue
        else:
            if distance is not None:
                closest = min(closest, distance)
            command = maneuver.step(distance, elapsed - started, gray)
            if maneuver.finished:  # tramo de maniobra cerrado: línea nueva
                maneuver, line, leg_start = None, new_line(), elapsed
                result = "AVOID_DONE"
                world.stop()
                continue
        if command.state in (MotionState.STATION, MotionState.BLOCKED):
            world.stop()  # como el bucle de la misión: BLOCKED/STATION = motores a 0
            result = result if command.state is MotionState.STATION else command.reason
            return (command.state, command.reason, result), world, closest
        if command.speed > 0:
            world.set_steering(command.steer_deg)
            if command.reverse:  # 17-dic: la esquiva empieza marcha atrás
                world.drive_backward(command.speed)
            else:
                world.drive_forward(command.speed)
        else:
            world.stop()
        now[0] += TICK_S
        elapsed += TICK_S
    return (None, None, result), world, closest


# El simulador no modela la rueda que se clava a poca potencia con la dirección girada (16-dic): estos
# tiempos se calibraron con la potencia antigua de la esquiva (MIN_SPEED); se fijan a ella.
@mock.patch("robotica.avoid_maneuver.AVOID_MIN_POWER", 0.2)
class AvoidSimTests(unittest.TestCase):
    def test_calibrated_times_clear_a_narrow_block_find_the_line_and_reach_the_bay(self):
        with mock.patch.object(simulation, "BOX_HALF_WIDTH_CM", NARROW_BLOCK_HALF_CM):
            (state, _, result), world, closest = run(CALIBRATED)
        self.assertEqual((state, result), (MotionState.STATION, "AVOID_DONE"))
        self.assertTrue(BLOCK_TRACK.in_bay(*world.sensor_xy()))
        self.assertGreater(closest, 10.0, "se acercó demasiado al bloque durante el sorteo")

    def test_default_times_do_not_clear_the_block_and_stop_safely(self):
        with mock.patch.object(simulation, "BOX_HALF_WIDTH_CM", NARROW_BLOCK_HALF_CM):
            (state, reason, result), world, _ = run(AvoidConfig())
        self.assertEqual(state, MotionState.BLOCKED)
        self.assertIn(reason, ("AVOID_BLOCKED", "AVOID_LINE_NOT_FOUND"))
        self.assertNotEqual(result, "AVOID_DONE")
        self.assertEqual(world.speed_cm_s, 0.0)  # termina parado

    def test_wide_block_is_never_touched_the_maneuver_gives_up_first(self):
        (state, reason, _), world, closest = run(CALIBRATED)  # bloque de 30 cm: no cabe por el costado
        self.assertEqual(state, MotionState.BLOCKED)
        self.assertGreater(closest, 1.5)
        self.assertEqual(world.speed_cm_s, 0.0)


if __name__ == "__main__":
    unittest.main()
