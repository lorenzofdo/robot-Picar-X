"""Modo línea de punta a punta en la pista simulada: curva, bloque con ultrasonido y bahía.

Usa la política real (LineDrivePolicy + LineFollowPolicy + AutonomyPolicy) sobre SimWorld.
Es un ensayo de LÓGICA con cinemática sencilla: no sustituye a la prueba en el robot.
"""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from robotica.autonomy import AutonomyConfig, DriveMode, MotionState
from robotica.grayscale_calibration import load_calibration
from robotica.line_drive import LINE_MAX_SPEED, LineDrivePolicy
from robotica.line_follow import LineFollowPolicy
from robotica.simulation import SimConfig, SimWorld, Track, write_sim_calibration

TICK_S = 0.1
STOP_CM = 25.0
LIMIT_S = 90.0
# Pista de ~2,3 m: recta de 60 cm, curva suave de radio 80 cm (60 grados) y recta final con la bahía.
TRACK = Track(lead_cm=60.0, radius_cm=80.0, arc_deg=60.0, tail_cm=90.0)
# Con bloque: recta larga para que el bloque (a 1 m) quede en la recta, como en la pista.
BLOCK_TRACK = Track(lead_cm=130.0, radius_cm=80.0, arc_deg=60.0, tail_cm=60.0)


def calibration():
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "cal.json"
        write_sim_calibration(path)
        return load_calibration(path)


def run_track(config: SimConfig, speed: float = 0.30, track: Track = TRACK, policy=None):
    """Conduce con el bucle de la misión; devuelve (ordenes, ultima orden, mundo, distancia mínima)."""
    now = [1000.0]
    world = SimWorld(config, clock=lambda: now[0], track=track)
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=STOP_CM, avoid_cm=45.0, clear_cm=60.0,
                              cruise_speed=speed, avoid_speed=speed, clear_confirm_s=0.3)
    policy = policy or LineDrivePolicy(autonomy, LineFollowPolicy(calibration()))
    commands, elapsed, closest = [], 0.0, float("inf")
    while elapsed < LIMIT_S:
        distance = world.read_distance().value
        command = policy.step(distance, elapsed, world.read_grayscale())
        commands.append((elapsed, command, distance))
        if distance is not None:
            closest = min(closest, distance)
        if command.state in (MotionState.STATION, MotionState.BLOCKED):
            break
        if command.speed > 0:
            world.set_steering(command.steer_deg)
            world.drive_forward(command.speed)
        else:
            world.stop()
        now[0] += TICK_S
        elapsed += TICK_S
    return commands, world, closest


class LineModeEndToEndTests(unittest.TestCase):
    def test_clear_track_reaches_the_bay_through_the_curve(self):
        commands, world, _ = run_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0))
        self.assertEqual(commands[-1][1].state, MotionState.STATION)
        self.assertTrue(TRACK.in_bay(*world.sensor_xy()))
        self.assertTrue(all(c.speed <= LINE_MAX_SPEED for _, c, _ in commands))

    def test_noisy_track_reaches_the_bay(self):
        commands, _, _ = run_track(SimConfig(box_cm=0.0, wall_cm=300.0))
        self.assertEqual(commands[-1][1].state, MotionState.STATION)

    def test_stops_before_the_block_without_touching_it_and_resumes_when_removed(self):
        config = SimConfig(box_cm=100.0, wall_cm=300.0, remove_box_s=3.0, adc_noise_std=0.0)
        commands, world, closest = run_track(config, track=BLOCK_TRACK)
        self.assertGreater(closest, 18.0, "se acercó demasiado al bloque")
        self.assertFalse(world.box_present)
        waits = [c for _, c, _ in commands if c.state is MotionState.HOLD]
        self.assertTrue(waits, "no hubo parada ante el bloque")
        self.assertTrue(all(c.speed == 0.0 for c in waits))
        self.assertEqual(commands[-1][1].state, MotionState.STATION)

    def test_never_moves_while_the_block_is_still_there(self):
        config = SimConfig(box_cm=100.0, wall_cm=300.0, remove_box_s=None, adc_noise_std=0.0)
        commands, world, closest = run_track(config, track=BLOCK_TRACK)
        self.assertTrue(world.box_present)
        self.assertGreater(closest, 18.0)
        self.assertNotEqual(commands[-1][1].state, MotionState.STATION)
        # Tras parar ante el bloque no vuelve a avanzar jamás (sin histéresis rota).
        moved_at = next(i for i, (_, c, _) in enumerate(commands) if c.speed > 0)
        stopped_at = next(i for i, (_, c, _) in enumerate(commands) if i > moved_at and c.speed == 0)
        self.assertTrue(all(c.speed == 0.0 for _, c, _ in commands[stopped_at:]))

    def test_no_ultrasound_never_drives_blind(self):
        config = SimConfig(box_cm=0.0, wall_cm=0.0, adc_noise_std=0.0)  # sin eco: lectura inválida
        commands, _, _ = run_track(config, track=BLOCK_TRACK)
        self.assertTrue(all(c.speed == 0.0 for _, c, _ in commands))

    def test_curve_too_sharp_stops_safely_without_recovery(self):
        sharp = Track(lead_cm=40.0, radius_cm=12.0, arc_deg=75.0, tail_cm=50.0)
        commands, _, _ = run_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0), track=sharp)
        self.assertEqual(commands[-1][1].state, MotionState.BLOCKED)
        self.assertEqual(commands[-1][1].speed, 0.0)

    def test_cruise_speed_above_the_line_cap_is_limited(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=STOP_CM, avoid_cm=45.0, clear_cm=60.0,
                                  cruise_speed=0.70, avoid_speed=0.70)
        policy = LineDrivePolicy(autonomy, LineFollowPolicy(calibration()))
        commands, _, _ = run_track(SimConfig(box_cm=0.0, wall_cm=300.0, adc_noise_std=0.0), policy=policy)
        self.assertTrue(all(c.speed <= LINE_MAX_SPEED + 1e-9 for _, c, _ in commands))
        self.assertLessEqual(LINE_MAX_SPEED, 1.0)  # decisión del equipo del 15-12 (00b45ed)


class ResumeHysteresisTests(unittest.TestCase):
    def _policy(self):
        autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=STOP_CM, avoid_cm=45.0, clear_cm=60.0,
                                  clear_confirm_s=0.3)
        return LineDrivePolicy(autonomy, LineFollowPolicy(calibration()))

    def test_flickering_clear_readings_do_not_resume(self):
        policy, now = self._policy(), 0.0
        gray = SimWorld(SimConfig(), clock=lambda: 0.0, track=TRACK).read_grayscale()
        for distance in (20.0, 20.0, 80.0, 20.0, 80.0, 80.0, 20.0, 80.0, 30.0, 80.0):
            command = policy.step(distance, now, gray)
            self.assertEqual(command.speed, 0.0, (now, distance))
            now += 0.1

    def test_resumes_only_after_the_clear_confirmation_time(self):
        policy, now = self._policy(), 0.0
        gray = SimWorld(SimConfig(box_cm=0.0), clock=lambda: 0.0, track=TRACK).read_grayscale()
        policy.step(20.0, now, gray)
        speeds = []
        for _ in range(8):
            now += 0.1
            speeds.append(policy.step(90.0, now, gray).speed)
        self.assertEqual(speeds[0], 0.0)
        self.assertGreater(speeds[-1], 0.0)

    def test_invalid_ultrasound_stops_and_needs_confirmation_to_resume(self):
        policy, now = self._policy(), 0.0
        gray = SimWorld(SimConfig(box_cm=0.0), clock=lambda: 0.0, track=TRACK).read_grayscale()
        for distance in (90.0,) * 5:
            policy.step(distance, now, gray)
            now += 0.1
        # Un hueco breve se tolera (max_blind_s = 0,6 s); sostenido, para.
        speeds = []
        for bad in (None, float("nan")) * 5:
            speeds.append(policy.step(bad, now, gray).speed)
            now += 0.1
        self.assertEqual(speeds[-1], 0.0)
        self.assertEqual(policy.step(90.0, now, gray).speed, 0.0)


if __name__ == "__main__":
    unittest.main()
