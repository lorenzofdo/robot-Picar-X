"""Velocidad adaptativa del modo línea: curva + cercanía al obstáculo, nunca por encima de la configurada."""

from __future__ import annotations

import unittest
from unittest import mock

from robotica import line_drive
from robotica.autonomy import MIN_SPEED, AutonomyConfig, DriveMode
from robotica.line_drive import LineDrivePolicy
from robotica.line_follow import LineFollowConfig, LineFollowPolicy, StationMode
from test_line_drive import drive_policy, run
from test_line_follow import make_calibration, readings
from test_mission_runner import World, start_at

CENTERED = readings(0.0, 1.0, 0.0)
AVOID_CM = 40  # el de drive_policy


def moving_policy(speed=0.30):
    autonomy = AutonomyConfig(mode=DriveMode.LINEA, stop_cm=20, avoid_cm=AVOID_CM, clear_cm=60,
                              clear_confirm_s=0.3, cruise_speed=speed, avoid_speed=speed)
    policy = LineDrivePolicy(autonomy, LineFollowPolicy(make_calibration(),
                                                        LineFollowConfig(station_mode=StationMode.OFF)))
    run(policy, [(150, CENTERED)] * 8)  # vía libre confirmada
    return policy


def speed_at(policy, distance, now=1.0):
    return policy.step(distance, now, CENTERED)


class NoNearSlowdownByDefaultTests(unittest.TestCase):
    """17-dic: algo lejos no frena (a 0,2 en pasos no se movía): crucero hasta la distancia de parada."""

    def test_obstacle_between_avoid_and_twice_avoid_keeps_cruise(self):
        for distance in (AVOID_CM + 1, 1.5 * AVOID_CM, 2 * AVOID_CM - 1):
            policy = moving_policy()
            command = speed_at(policy, distance)
            self.assertEqual((command.speed, policy.speed_reason), (0.30, "CRUCERO"))

    def test_still_stops_at_stop_distance(self):
        policy = moving_policy()
        command = speed_at(policy, 15)
        self.assertEqual(command.speed, 0.0)


@mock.patch.object(line_drive, "NEAR_OBSTACLE_SLOWDOWN", True)
class AdaptiveSpeedTests(unittest.TestCase):
    def test_far_obstacle_keeps_cruise_speed_and_reason(self):
        policy = moving_policy()
        command = speed_at(policy, 2 * AVOID_CM + 20)
        self.assertEqual((command.speed, policy.speed_reason), (0.30, "CRUCERO"))

    def test_speed_drops_proportionally_between_two_avoid_and_avoid(self):
        policy = moving_policy()
        halfway = speed_at(policy, 1.5 * AVOID_CM, now=1.0)
        self.assertAlmostEqual(halfway.speed, MIN_SPEED + (0.30 - MIN_SPEED) * 0.5, places=6)
        self.assertEqual(policy.speed_reason, "OBSTACULO_CERCA")

    def test_at_and_below_avoid_distance_speed_is_min_speed(self):
        policy = moving_policy()
        command = speed_at(policy, AVOID_CM + 1)
        self.assertAlmostEqual(command.speed, MIN_SPEED, delta=0.005)
        self.assertGreaterEqual(command.speed, MIN_SPEED)

    def test_speed_is_monotonic_as_the_obstacle_approaches(self):
        policy = moving_policy()
        speeds = [speed_at(policy, d, now=1.0 + i * 0.05).speed for i, d in enumerate(range(120, 40, -10))]
        self.assertEqual(speeds, sorted(speeds, reverse=True))

    def test_never_exceeds_configured_speed(self):
        policy = moving_policy(0.25)
        for distance in (400, 150, 100, 70, 50):
            self.assertLessEqual(speed_at(policy, distance, now=1.0 + distance / 1000).speed, 0.25)

    def test_obstacle_inside_stop_distance_still_stops(self):
        policy = moving_policy()
        command = speed_at(policy, 15)
        self.assertEqual(command.speed, 0.0)
        self.assertEqual(policy.speed_reason, "PARADO")

    def test_curve_reason_when_steering_reduces_speed(self):
        policy = moving_policy()
        sharp = readings(1.0, 0.3, 0.0)
        command = policy.step(150, 1.0, sharp)
        self.assertLess(command.speed, 0.30)
        self.assertEqual(policy.speed_reason, "CURVA")

    def test_cruise_at_or_below_min_speed_is_never_reduced(self):
        policy = moving_policy(MIN_SPEED)
        self.assertEqual(speed_at(policy, AVOID_CM + 1).speed, MIN_SPEED)

    def test_invalid_distance_does_not_crash_the_adaptation(self):
        policy = moving_policy()
        command = policy.step(None, 1.0, CENTERED)
        self.assertIn(policy.speed_reason, ("PARADO", "CRUCERO"))
        self.assertGreaterEqual(command.speed, 0.0)

    def test_none_or_invalid_distance_holds_and_never_advances(self):
        for bad in (None, float("nan"), -5.0):
            policy = moving_policy()
            command = policy.step(bad, 1.0, CENTERED)
            self.assertEqual(command.speed, 0.0, msg=repr(bad))


class GrayClassTests(unittest.TestCase):
    def test_classify_gray_names_each_channel(self):
        policy = drive_policy()
        self.assertEqual(policy.classify_gray(readings(0.0, 1.0, 0.0)), ("FLOOR", "LINE", "FLOOR"))

    def test_invalid_gray_is_marked_invalid(self):
        policy = drive_policy()
        self.assertEqual(policy.classify_gray((None, 99999.0, float("nan"))), ("INVALID", "INVALID", "INVALID"))

    def test_wrong_length_gives_none(self):
        self.assertIsNone(drive_policy().classify_gray((1.0, 2.0)))


class MissionSensorsLineModeTests(unittest.TestCase):
    def _runner(self, world, gray_of_t):
        from test_mission_runner import build

        runner = build(world, drive_s=10.0, require_station=True)
        runner._policy_factory = lambda: drive_policy(station_confirm_s=0.1)
        runner._hooks.read_grayscale = lambda: gray_of_t(world.t)
        return runner

    def test_snapshot_publishes_gray_values_classes_and_speed_reason(self):
        world = World()
        runner = self._runner(world, lambda t: CENTERED)
        start_at(world, 0.2)
        marks = {}
        world.script.append((1.5, lambda: marks.update(sensors=runner.snapshot()["sensors"])))
        world.exit_at = 2.0
        runner.run()
        sensors = marks["sensors"]
        self.assertEqual(sensors["gray_class"], ["FLOOR", "LINE", "FLOOR"])
        self.assertEqual(len(sensors["gray"]), 3)
        self.assertEqual((sensors["speed"], sensors["speed_reason"]), (0.30, "CRUCERO"))


if __name__ == "__main__":
    unittest.main()
