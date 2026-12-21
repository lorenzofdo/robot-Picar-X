from __future__ import annotations

import unittest

from robotica.autonomy import AutonomyConfig, AutonomyPolicy, DriveMode, MotionState
from robotica.steering_backend import NullSteering, RobotHatV4SteeringBackend

CONFIRM = 0.5


def config(mode=DriveMode.ESPERAR, **overrides):
    values = {"mode": mode, "stop_cm": 20.0, "avoid_cm": 40.0, "clear_cm": 60.0, "clear_confirm_s": CONFIRM}
    values.update(overrides)
    return AutonomyConfig(**values)


def run(policy, readings, *, start=0.0, dt=0.1):
    commands = []
    now = start
    for distance in readings:
        commands.append(policy.step(distance, now))
        now = round(now + dt, 6)
    return commands


def started(cfg=None):
    """Política ya en marcha: vía libre confirmada durante CONFIRM (+ margen)."""
    policy = AutonomyPolicy(cfg or config())
    commands = run(policy, [150] * 7)
    assert commands[-1].state is MotionState.CRUISE, commands[-1]
    return policy, 0.7


class AutonomyConfigTests(unittest.TestCase):
    def test_rejects_unsafe_or_incoherent_values(self):
        for overrides in (
            {"stop_cm": 5.0}, {"stop_cm": 50.0}, {"clear_cm": 30.0}, {"cruise_speed": 1.1},
            {"avoid_speed": 0.1}, {"avoid_side": "UP"}, {"avoid_steer_deg": 40.0},
            {"max_blind_s": 2.0}, {"max_avoid_s": 0.0}, {"clear_cm": float("nan")},
            {"max_avoid_total_s": 30.0}, {"max_avoid_attempts": 0}, {"max_avoid_attempts": True},
        ):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                config(**overrides)


class StartupTests(unittest.TestCase):
    def test_starts_stopped_until_path_confirmed_clear(self):
        policy = AutonomyPolicy(config())
        first = policy.step(150.0, 0.0)
        self.assertEqual((first.speed, first.state), (0.0, MotionState.HOLD))
        self.assertEqual(first.reason, "CONFIRMING_PATH_CLEAR")
        commands = run(policy, [150] * 6, start=0.1)
        self.assertEqual(commands[-1].speed, 0.30)
        self.assertIn("RESUME_PATH_CLEAR", [c.reason for c in commands])
        self.assertEqual(commands[0].speed, 0.0)

    def test_never_moves_without_any_valid_reading(self):
        policy = AutonomyPolicy(config())
        self.assertTrue(all(c.speed == 0.0 for c in run(policy, [None] * 20)))

    def test_does_not_start_with_obstacle_inside_clear_distance(self):
        policy = AutonomyPolicy(config())
        self.assertTrue(all(c.speed == 0.0 for c in run(policy, [50] * 20)))


class WaitModeTests(unittest.TestCase):
    def test_cruises_straight_when_clear(self):
        policy, t = started()
        command = policy.step(150.0, t)
        self.assertEqual((command.speed, command.steer_deg, command.state), (0.30, 0.0, MotionState.CRUISE))

    def test_never_avoids_in_wait_mode_and_stops_at_stop_distance(self):
        policy, t = started()
        commands = run(policy, [150, 35, 25, 20], start=t)
        self.assertEqual([c.steer_deg for c in commands], [0.0, 0.0, 0.0, 0.0])
        self.assertEqual(commands[-1].speed, 0.0)
        self.assertEqual(commands[-1].state, MotionState.HOLD)
        self.assertEqual(commands[-1].reason, "OBSTACLE_STOP_DISTANCE")

    def test_resumes_only_after_path_clear_for_confirmation_time(self):
        policy, t = started()
        run(policy, [15], start=t)
        waiting = run(policy, [45] * 3, start=t + 0.1)
        self.assertTrue(all(c.speed == 0.0 for c in waiting))
        confirming = run(policy, [100] * 5, start=t + 0.4)
        self.assertTrue(all(c.speed == 0.0 for c in confirming))
        resumed = policy.step(100, t + 0.95)
        self.assertEqual(resumed.speed, 0.30)
        self.assertEqual(resumed.reason, "RESUME_PATH_CLEAR")

    def test_obstacle_back_during_confirmation_restarts_wait(self):
        policy, t = started()
        run(policy, [15], start=t)
        run(policy, [100] * 3, start=t + 0.1)
        policy.step(30, t + 0.4)
        self.assertEqual(policy.step(100, t + 0.8).speed, 0.0)

    def test_short_sensor_gap_is_tolerated_but_long_gap_stops(self):
        policy, t = started(config(max_blind_s=0.6))
        self.assertEqual(run(policy, [150, None, None], start=t)[-1].speed, 0.30)
        stopped = run(policy, [None] * 6, start=t + 0.3)
        self.assertEqual(stopped[-1].speed, 0.0)
        self.assertEqual(stopped[-1].reason, "SENSOR_INVALID")

    def test_invalid_values_count_as_missing(self):
        policy, t = started(config(max_blind_s=0.3))
        commands = run(policy, [150, -1, float("nan"), True, 0, None], start=t)
        self.assertEqual(commands[-1].speed, 0.0)

    def test_speed_is_never_negative(self):
        policy = AutonomyPolicy(config(mode=DriveMode.SORTEAR))
        for command in run(policy, [150] * 7 + [150, 80, 39, 30, 70, 90, 15, None, 200] * 4):
            self.assertGreaterEqual(command.speed, 0.0)


class AvoidModeTests(unittest.TestCase):
    def test_full_avoidance_cycle_left(self):
        policy, t = started(config(mode=DriveMode.SORTEAR, avoid_steer_deg=20))
        start = run(policy, [150, 38], start=t)
        self.assertEqual(start[-1].state, MotionState.AVOID_OUT)
        self.assertEqual(start[-1].steer_deg, -20.0)
        self.assertGreater(start[-1].speed, 0)
        out = run(policy, [45, 50, 70, 70, 70], start=t + 0.2)
        self.assertEqual(out[-1].state, MotionState.AVOID_BACK)
        self.assertEqual(out[-1].steer_deg, 20.0)
        back = run(policy, [90] * 12, start=t + 0.7)
        self.assertEqual(back[-1].state, MotionState.CRUISE)
        self.assertEqual(back[-1].steer_deg, 0.0)

    def test_right_side_mirrors_angle(self):
        policy, t = started(config(mode=DriveMode.SORTEAR, avoid_side="RIGHT"))
        self.assertEqual(run(policy, [150, 38], start=t)[-1].steer_deg, 20.0)

    def test_avoid_timeout_blocks_without_resuming(self):
        policy, t = started(config(mode=DriveMode.SORTEAR, max_avoid_s=1.0))
        commands = run(policy, [150] + [35] * 15, start=t)
        self.assertEqual(commands[-1].state, MotionState.BLOCKED)
        self.assertEqual(commands[-1].speed, 0.0)
        later = run(policy, [200] * 40, start=t + 2.0)
        self.assertTrue(all(c.speed == 0.0 and c.state is MotionState.BLOCKED for c in later))

    def test_too_many_avoid_attempts_block(self):
        policy, t = started(config(mode=DriveMode.SORTEAR, max_avoid_attempts=1))
        # primer intento completo
        run(policy, [38, 70, 70, 70] + [90] * 10, start=t)
        command = run(policy, [38], start=t + 1.5)[-1]
        self.assertEqual(command.state, MotionState.BLOCKED)
        self.assertEqual(command.reason, "AVOID_TOO_MANY_ATTEMPTS")

    def test_stop_distance_overrides_avoidance(self):
        policy, t = started(config(mode=DriveMode.SORTEAR))
        commands = run(policy, [150, 38, 18], start=t)
        self.assertEqual(commands[-1].speed, 0.0)
        self.assertEqual(commands[-1].steer_deg, 0.0)


class FakeServo:
    def __init__(self, channel):
        self.channel = channel
        self.angles = []

    def angle(self, value):
        self.angles.append(value)


class FakeSdk:
    def __init__(self):
        self.servos = []

    def Servo(self, channel):  # noqa: N802 - nombre del SDK
        servo = FakeServo(channel)
        self.servos.append(servo)
        return servo


class SteeringBackendTests(unittest.TestCase):
    def test_lazy_sdk_and_physical_angle_clamped_after_offset(self):
        sdk = FakeSdk()
        loads = []
        backend = RobotHatV4SteeringBackend(offset_deg=3, sdk_loader=lambda: loads.append(1) or sdk)
        self.assertEqual(loads, [])
        backend.set_steering(90)
        backend.set_steering(-90)
        backend.center()
        self.assertEqual(sdk.servos[0].channel, "P1")
        self.assertEqual(sdk.servos[0].angles, [25.0, -22.0, 3.0])
        self.assertEqual(loads, [1])

    def test_invert_flips_sign(self):
        sdk = FakeSdk()
        backend = RobotHatV4SteeringBackend(invert=True, sdk_loader=lambda: sdk)
        backend.set_steering(10)
        self.assertEqual(sdk.servos[0].angles, [-10.0])

    def test_rejects_bad_configuration(self):
        for kwargs in ({"channel": "D2"}, {"channel": "P12"}, {"offset_deg": 20}, {"offset_deg": float("inf")}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                RobotHatV4SteeringBackend(**kwargs)
        with self.assertRaises(ValueError):
            RobotHatV4SteeringBackend(sdk_loader=FakeSdk).set_steering(float("nan"))

    def test_null_steering_refuses_to_turn(self):
        steering = NullSteering()
        steering.center()
        steering.set_steering(0.0)
        with self.assertRaises(RuntimeError):
            steering.set_steering(10.0)


if __name__ == "__main__":
    unittest.main()


class LineModeApproachTests(unittest.TestCase):
    """Modo línea (16-dic): algo lejos (entre stop_cm y clear_cm) no lo deja parado sin preguntar."""

    def test_far_object_approaches_until_stop_distance(self):
        policy = AutonomyPolicy(config(DriveMode.LINEA))
        commands = run(policy, [40] * 8)  # arranca con algo a 40 cm (stop 20, vía libre 60)
        self.assertGreater(commands[-1].speed, 0)  # avanza hacia ello
        stop = run(policy, [19], start=1.0)[0]
        self.assertEqual((stop.speed, stop.reason), (0.0, "OBSTACLE_STOP_DISTANCE"))  # se para y pregunta
        held = run(policy, [23] * 8, start=1.1)  # a menos de stop+5: sigue quieto
        self.assertTrue(all(c.speed == 0 for c in held))

    def test_other_modes_keep_clear_distance(self):
        policy = AutonomyPolicy(config(DriveMode.ESPERAR))
        commands = run(policy, [40] * 8)
        self.assertTrue(all(c.speed == 0 for c in commands))


class ApproachFlagTests(unittest.TestCase):
    def test_flag_applies_in_wait_mode_used_by_line_following(self):
        policy = AutonomyPolicy(config(DriveMode.ESPERAR, approach_to_stop=True))
        commands = run(policy, [40] * 8)
        self.assertGreater(commands[-1].speed, 0)

    def test_line_drive_obstacle_policy_approaches(self):
        from robotica.line_drive import LineDrivePolicy
        from test_line_follow import make_calibration
        from robotica.line_follow import LineFollowConfig, LineFollowPolicy, StationMode
        drive = LineDrivePolicy(config(DriveMode.LINEA), LineFollowPolicy(make_calibration(),
                                LineFollowConfig(station_mode=StationMode.OFF)))
        self.assertTrue(drive._obstacle._config.approach_to_stop)
