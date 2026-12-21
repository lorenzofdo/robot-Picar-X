"""Revisión H4 (cierre) del bucle de la misión: espera ante el bloque y reloj de pared."""

from __future__ import annotations

import unittest
from datetime import timedelta

from test_mission_runner import BASE, World, build, start_at

from robotica.autonomy import (
    AutonomyConfig,
    AutonomyPolicy,
    DriveCommand,
    DriveMode,
    MotionState,
)
from robotica.contracts import ObservationQuality, SensorObservation
from robotica.mission_runner import MissionConfig

BLOCK_CM = 10.0


class FakeLinePolicy:
    """Recto con prioridad del obstáculo; llega a la bahía tras ``cruise_to_bay_s`` en marcha."""

    def __init__(self, cruise_to_bay_s: float = 5.0) -> None:
        self._inner = AutonomyPolicy(AutonomyConfig(mode=DriveMode.ESPERAR, stop_cm=20, avoid_cm=40,
                                                    clear_cm=60, clear_confirm_s=0.5))
        self._to_bay = cruise_to_bay_s
        self._cruised = 0.0
        self._last: float | None = None

    def step(self, distance, now, gray=None):
        command = self._inner.step(distance, now)
        if command.speed > 0 and self._last is not None:
            self._cruised += now - self._last
        self._last = now
        if self._cruised >= self._to_bay:
            return DriveCommand(0.0, 0.0, MotionState.STATION, "STATION_REACHED_MARK")
        return command


def line_runner(world, *, drive_s=60.0, **config):
    runner = build(world, drive_s=drive_s)
    runner._config = MissionConfig(drive_s=drive_s, require_station=True, **config)
    runner._policy_factory = FakeLinePolicy
    return runner


class DriveBudgetPausedWhileHoldingTests(unittest.TestCase):
    def test_block_removed_at_40_s_with_drive_s_60_still_reaches_the_bay(self):
        world = World(distances=lambda t: BLOCK_CM if 3.0 <= t < 43.0 else 150.0)
        runner = line_runner(world, drive_s=60.0)
        runner._policy_factory = lambda: FakeLinePolicy(cruise_to_bay_s=25.0)  # 25 s de pista + 40 s de bloque
        start_at(world, 0.2)
        world.exit_at = 120.0
        self.assertEqual(runner.run(), "ROUTE_COMPLETED")
        self.assertIsNone(world.arbiter.latched)
        self.assertEqual(world.bus.latest()["local_decision"], "OK")

    def test_budget_still_counts_while_moving(self):
        world = World(distances=lambda t: BLOCK_CM if 1.0 <= t < 3.0 else 150.0)
        runner = line_runner(world, drive_s=4.0)
        runner._policy_factory = lambda: FakeLinePolicy(cruise_to_bay_s=30.0)
        start_at(world, 0.2)
        world.exit_at = 30.0
        self.assertEqual(runner.run(), "STOPPED:MISSION")
        self.assertEqual(world.arbiter.latched.reason, "STATION_NOT_REACHED")
        # 4 s de marcha + la espera ante el bloque (pausada), no antes.
        self.assertGreater(world.arbiter.latched.at_monotonic, 0.2 + 4.0 + 1.5)

    def test_block_never_removed_stops_with_its_own_reason(self):
        world = World(distances=lambda t: BLOCK_CM if t >= 2.0 else 150.0)
        runner = line_runner(world, drive_s=60.0, max_obstacle_hold_s=10.0)
        start_at(world, 0.2)
        world.exit_at = 200.0
        self.assertEqual(runner.run(), "STOPPED:MISSION")
        self.assertEqual(world.arbiter.latched.reason, "OBSTACLE_HOLD_TIMEOUT")
        self.assertLess(world.arbiter.latched.at_monotonic, 2.0 + 10.0 + 1.0)
        self.assertEqual(world.bus.latest()["local_decision"], "UNKNOWN")

    def test_default_max_hold_and_validation(self):
        self.assertEqual(MissionConfig(drive_s=5).max_obstacle_hold_s, 120.0)
        for bad in (0, 0.5, 3601, float("nan"), True):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                MissionConfig(drive_s=5, max_obstacle_hold_s=bad)


class WallClockJumpTests(unittest.TestCase):
    def _jumping_world(self, jump_s: float):
        world = World()
        world.offset = timedelta(0)

        def wall():
            return BASE + timedelta(seconds=world.t) + world.offset

        def read():
            observation = SensorObservation("ultrasonic_front", 150.0, "cm", wall(), ObservationQuality.VALID)
            if 1.0 <= world.t < 1.05:
                world.offset += timedelta(seconds=jump_s)  # NTP salta justo tras la lectura
            return observation

        world.wall = wall
        world.read = read
        return world

    def test_ntp_jump_does_not_make_a_fresh_reading_stale(self):
        for jump in (-3600.0, 3600.0):
            with self.subTest(jump=jump):
                world = self._jumping_world(jump)
                runner = build(world, drive_s=3.0)
                start_at(world, 0.2)
                world.exit_at = 6.0
                self.assertEqual(runner.run(), "ROUTE_COMPLETED")
                self.assertFalse([m for m in runner.logs if "caducada" in m])
                speeds = [e[1] for e in world.events if e[0] == "forward"]
                self.assertTrue(speeds)

    def test_repeated_old_observation_is_stale_by_monotonic_age(self):
        world = World()
        frozen = SensorObservation("ultrasonic_front", 150.0, "cm", BASE, ObservationQuality.VALID)
        world.read = lambda: frozen  # el lector devuelve siempre la misma lectura
        runner = build(world, drive_s=3.0)
        start_at(world, 0.2)
        world.exit_at = 6.0
        runner.run()
        self.assertTrue([m for m in runner.logs if "caducada" in m])

    def test_with_blind_tolerance_a_repeated_reading_expires_at_0_3_s(self):
        # Modo línea (--max-ciego-s > 0): la lectura congelada caduca a 0,3 s, no a 0,5 s,
        # para que el total sin distancia nueva sea ≈0,3 + max_blind_s (revisión H4).
        from types import SimpleNamespace

        for blind, fresh_until in ((0.5, 0.3), (0.0, 0.5)):
            with self.subTest(blind=blind):
                world = World()
                frozen = SensorObservation("ultrasonic_front", 150.0, "cm", BASE, ObservationQuality.VALID)
                world.read = lambda: frozen
                runner = build(world, drive_s=3.0)
                runner._autonomy = SimpleNamespace(max_blind_s=blind)
                clock = {"t": 10.0}
                runner._monotonic = lambda: clock["t"]
                self.assertEqual(runner._read_distance_cm(), 150.0)
                clock["t"] = 10.0 + fresh_until - 0.05
                self.assertEqual(runner._read_distance_cm(), 150.0)
                clock["t"] = 10.0 + fresh_until + 0.05
                self.assertIsNone(runner._read_distance_cm())


if __name__ == "__main__":
    unittest.main()
