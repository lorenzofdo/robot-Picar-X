"""Modo rampa: subida solo confirmada por una persona, con potencia y tiempo acotados."""
import unittest
from datetime import timedelta

from robotica.autonomy import AutonomyConfig, AutonomyPolicy, DriveMode, MotionState
from robotica.control_bus import ControlBus
from robotica.ramp import RampAssist, RampConfig
from robotica.stop_arbiter import StopArbiter
from robotica.terminal_drive import TerminalDriveLimits

AUTONOMY = AutonomyConfig(mode=DriveMode.ESPERAR, stop_cm=25, avoid_cm=40, clear_cm=60, clear_confirm_s=0.5)


def assist(**config):
    return RampAssist(AutonomyPolicy(AUTONOMY), RampConfig(**config))


def held(policy, t=0.0):
    """Arranca con vía libre y se para ante algo a 20 cm; devuelve el instante siguiente."""
    for i in range(10):
        policy.step(150.0, t + i * 0.1)
    command = policy.step(20.0, t + 1.0)
    assert (command.state, command.reason) == (MotionState.HOLD, "OBSTACLE_STOP_DISTANCE"), command
    return t + 1.1


class RampAssistTests(unittest.TestCase):
    def test_offered_only_while_held_in_front_of_something(self):
        policy = assist()
        self.assertFalse(policy.ramp_offered)
        for i in range(10):
            policy.step(150.0, i * 0.1)
        self.assertEqual(policy.step(150.0, 1.0).state, MotionState.CRUISE)
        self.assertFalse(policy.ramp_offered)
        self.assertEqual(policy.request_climb(1.0), (False, "RAMP_NOT_AVAILABLE"))
        policy.step(20.0, 1.1)
        self.assertTrue(policy.ramp_offered)

    def test_sensor_invalid_hold_is_not_offered(self):
        policy = assist()
        held(policy)
        policy.step(None, 2.0)
        self.assertFalse(policy.ramp_offered)

    def test_confirmed_climb_uses_ramp_power_then_normal_cruise(self):
        policy = assist(speed=0.45, max_s=2.0)
        t = held(policy)
        self.assertEqual(policy.request_climb(t), (True, "RAMP_ACCEPTED"))
        self.assertFalse(policy.ramp_offered)
        self.assertEqual(policy.state, MotionState.RAMP)
        speeds = []
        for i in range(25):  # 2,5 s: la rampa ve ~18 cm al principio y luego vía libre
            distance = 18.0 if i < 5 else 200.0
            command = policy.step(distance, t + i * 0.1)
            speeds.append((round(command.speed, 2), command.state))
        ramp = [s for s in speeds if s[1] is MotionState.RAMP]
        self.assertEqual({s[0] for s in ramp}, {0.45})
        self.assertLessEqual(len(ramp), 21)  # como mucho max_s
        self.assertEqual(speeds[-1], (0.30, MotionState.CRUISE))  # sigue sin parar en la pendiente
        self.assertEqual(policy.climbs, 1)

    def test_something_close_during_climb_stops(self):
        policy = assist(stop_cm=10)
        t = held(policy)
        policy.request_climb(t)
        self.assertEqual(policy.step(15.0, t + 0.1).speed, 0.40)
        command = policy.step(9.0, t + 0.2)
        self.assertEqual((command.speed, command.reason), (0.0, "RAMP_OBSTACLE"))
        self.assertFalse(policy.climbing)
        self.assertEqual(policy.step(9.0, t + 0.3).speed, 0.0)  # sigue parado (política normal)

    def test_sensor_lost_during_climb_stops_after_blind_time(self):
        policy = assist()
        t = held(policy)
        policy.request_climb(t)
        self.assertEqual(policy.step(None, t + 0.3).speed, 0.40)  # hueco tolerado
        command = policy.step(None, t + 0.8)
        self.assertEqual((command.speed, command.reason), (0.0, "RAMP_SENSOR_INVALID"))

    def test_after_climb_with_something_near_it_holds(self):
        policy = assist(max_s=1.0)
        t = held(policy)
        policy.request_climb(t)
        for i in range(10):
            policy.step(18.0, t + i * 0.1)
        command = policy.step(18.0, t + 1.05)
        self.assertEqual(command.speed, 0.0)  # 18 cm <= 25: la política normal para
        self.assertTrue(policy.ramp_offered)  # y se puede volver a confirmar

    def test_second_request_while_climbing_is_rejected(self):
        policy = assist()
        t = held(policy)
        policy.request_climb(t)
        self.assertEqual(policy.request_climb(t + 0.1), (False, "RAMP_ALREADY_CLIMBING"))

    def test_config_limits(self):
        for bad in ({"speed": 0.30}, {"speed": 0.80}, {"max_s": 6}, {"max_s": 0.1}, {"stop_cm": 5},
                    {"stop_cm": 30}, {"max_blind_s": 2}):
            with self.assertRaises(ValueError):
                RampConfig(**bad)
        with self.assertRaises(ValueError):
            RampAssist(AutonomyPolicy(AUTONOMY), {"speed": 0.4})


class ResumeCruiseTests(unittest.TestCase):
    def test_blocked_is_never_lifted(self):
        config = AutonomyConfig(mode=DriveMode.SORTEAR, stop_cm=25, avoid_cm=40, clear_cm=60,
                                max_avoid_attempts=1, max_avoid_s=0.5)
        policy = AutonomyPolicy(config)
        t = 0.0
        while policy.state is not MotionState.BLOCKED and t < 30:
            policy.step(150.0 if t < 3 else 35.0, t)
            t += 0.1
        self.assertIs(policy.state, MotionState.BLOCKED)
        policy.resume_cruise(t)
        self.assertIs(policy.state, MotionState.BLOCKED)


class RampBusTests(unittest.TestCase):
    def test_only_accepted_while_offered_and_taken_once(self):
        bus = ControlBus(arbiter=StopArbiter())
        self.assertEqual(bus.post_ramp().reason, "RAMP_NOT_AVAILABLE")
        bus.expect_ramp(True)
        self.assertTrue(bus.post_ramp().accepted)
        self.assertTrue(bus.take_ramp())
        self.assertFalse(bus.take_ramp())

    def test_withdrawn_offer_discards_pending(self):
        bus = ControlBus(arbiter=StopArbiter())
        bus.expect_ramp(True)
        bus.post_ramp()
        bus.expect_ramp(False)
        bus.expect_ramp(True)
        self.assertFalse(bus.take_ramp())


class RampBenchLimitsTests(unittest.TestCase):
    def test_ramp_power_only_in_ramp_test_and_max_3_s(self):
        with self.assertRaises(ValueError):
            TerminalDriveLimits(0.40, timedelta(seconds=2), 10)
        TerminalDriveLimits(0.40, timedelta(seconds=3), 10, ramp_test=True)
        with self.assertRaises(ValueError):
            TerminalDriveLimits(0.40, timedelta(seconds=4), 10, ramp_test=True)
        with self.assertRaises(ValueError):
            TerminalDriveLimits(0.35, timedelta(seconds=2), 10, ramp_test=True)


if __name__ == "__main__":
    unittest.main()
