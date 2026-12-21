from __future__ import annotations

from datetime import datetime, timedelta, timezone
import unittest

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.terminal_drive import (
    TerminalDriveLimits, TerminalDriveOutcome, execute_terminal_drive,
)

NOW = datetime(2026, 11, 17, tzinfo=timezone.utc)


def valid(cm: float) -> SensorObservation:
    return SensorObservation("ultrasonic_front", cm, "cm", NOW, ObservationQuality.VALID)


def invalid() -> SensorObservation:
    return SensorObservation(
        "ultrasonic_front", None, "cm", NOW, ObservationQuality.INVALID, "NON_POSITIVE_DISTANCE",
    )


class FakeReader:
    def __init__(self, observations):
        self._observations = list(observations)
        self.calls = 0

    def read(self, sensor_id):
        self.calls += 1
        if len(self._observations) > 1:
            return self._observations.pop(0)
        return self._observations[0]


class FakeBackend:
    def __init__(self, *, fail_drive=False, fail_stop=False):
        self.events = []
        self._fail_drive = fail_drive
        self._fail_stop = fail_stop

    def drive_forward(self, speed_fraction):
        self.events.append(("forward", speed_fraction))
        if self._fail_drive:
            raise OSError("i2c")

    def stop(self):
        self.events.append(("stop",))
        if self._fail_stop:
            raise OSError("i2c")


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def wait(self, seconds):
        self.now += seconds


def limits(seconds=15.0, obstacle=25.0):
    return TerminalDriveLimits(0.30, timedelta(seconds=seconds), obstacle)


def run(reader, backend, *, stop_after_waits=None, seconds=15.0, clock=None):
    clock = clock or FakeClock()
    waits = {"n": 0}

    def wait(s):
        waits["n"] += 1
        clock.wait(s)

    def stop_requested():
        return stop_after_waits is not None and waits["n"] >= stop_after_waits

    samples = []
    result = execute_terminal_drive(
        reader=reader, backend=backend, limits=limits(seconds), monotonic=clock.monotonic,
        wait=wait, stop_requested=stop_requested, report=samples.append,
    )
    return result, samples


class TerminalDriveTests(unittest.TestCase):
    def test_operator_stop_halts_and_always_orders_zero_speed(self):
        backend = FakeBackend()
        result, samples = run(FakeReader([valid(100)]), backend, stop_after_waits=20)
        self.assertEqual(result.outcome, TerminalDriveOutcome.OPERATOR_STOP)
        self.assertAlmostEqual(result.driven_s, 2.0, places=6)
        self.assertEqual(backend.events, [("forward", 0.30), ("stop",)])
        self.assertTrue(all(s.distance_cm == 100 for s in samples))

    def test_time_limit_stops_route_at_requested_duration(self):
        backend = FakeBackend()
        result, _ = run(FakeReader([valid(100)]), backend, seconds=3.0)
        self.assertEqual(result.outcome, TerminalDriveOutcome.TIME_LIMIT)
        self.assertGreaterEqual(result.driven_s, 3.0)
        self.assertLess(result.driven_s, 3.2)
        self.assertEqual(backend.events[-1], ("stop",))

    def test_fifteen_second_watchdog_without_operator(self):
        result, _ = run(FakeReader([valid(100)]), FakeBackend())
        self.assertEqual(result.outcome, TerminalDriveOutcome.TIME_LIMIT)
        self.assertLess(result.driven_s, 15.2)

    def test_obstacle_inside_threshold_stops(self):
        reader = FakeReader([valid(100), valid(80), valid(24)])
        backend = FakeBackend()
        result, _ = run(reader, backend)
        self.assertEqual(result.outcome, TerminalDriveOutcome.OBSTACLE)
        self.assertEqual(result.last_distance_cm, 24)
        self.assertEqual(backend.events[-1], ("stop",))

    def test_obstacle_at_start_never_drives(self):
        backend = FakeBackend()
        result, _ = run(FakeReader([valid(20)]), backend)
        self.assertEqual(result.outcome, TerminalDriveOutcome.BLOCKED_AT_START)
        self.assertNotIn(("forward", 0.30), backend.events)

    def test_invalid_sensor_at_start_never_drives(self):
        backend = FakeBackend()
        result, _ = run(FakeReader([invalid()]), backend)
        self.assertEqual(result.outcome, TerminalDriveOutcome.BLOCKED_AT_START)
        self.assertEqual(result.reason, "NON_POSITIVE_DISTANCE")
        self.assertEqual(backend.events, [("stop",)])

    def test_isolated_invalid_reading_is_tolerated_but_repeated_ones_stop(self):
        tolerated, _ = run(FakeReader([valid(100), invalid(), valid(90), invalid(), valid(90)]),
                           FakeBackend(), seconds=1.0)
        self.assertEqual(tolerated.outcome, TerminalDriveOutcome.TIME_LIMIT)
        stopped, _ = run(FakeReader([valid(100), invalid(), invalid(), invalid()]), FakeBackend())
        self.assertEqual(stopped.outcome, TerminalDriveOutcome.SENSOR_INVALID)

    def test_actuation_error_still_orders_stop(self):
        backend = FakeBackend(fail_drive=True)
        result, _ = run(FakeReader([valid(100)]), backend)
        self.assertEqual(result.outcome, TerminalDriveOutcome.ACTUATION_ERROR)
        self.assertEqual(backend.events[-1], ("stop",))

    def test_stop_failure_is_reported(self):
        result, _ = run(FakeReader([valid(100)]), FakeBackend(fail_stop=True), seconds=1.0)
        self.assertEqual(result.outcome, TerminalDriveOutcome.STOP_ERROR)

    def test_keyboard_interrupt_inside_loop_stops_and_propagates(self):
        backend = FakeBackend()

        def wait(_):
            raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            execute_terminal_drive(
                reader=FakeReader([valid(100)]), backend=backend, limits=limits(),
                monotonic=lambda: 0.0, wait=wait, stop_requested=lambda: False, report=lambda s: None,
            )
        self.assertEqual(backend.events[-1], ("stop",))

    def test_slow_reader_does_not_read_again_after_time_limit(self):
        clock = FakeClock()

        class SlowReader(FakeReader):
            def read(self, sensor_id):
                clock.wait(0.25)
                return super().read(sensor_id)

        result, _ = run(SlowReader([valid(100)]), FakeBackend(), seconds=3.0, clock=clock)
        self.assertEqual(result.outcome, TerminalDriveOutcome.TIME_LIMIT)
        self.assertLess(result.driven_s, 3.0 + 0.1 + 0.25 + 1e-6)

    def test_blind_time_limits_slow_invalid_readings(self):
        clock = FakeClock()

        class SlowReader(FakeReader):
            def read(self, sensor_id):
                clock.wait(0.25)
                return super().read(sensor_id)

        result, _ = run(SlowReader([valid(100), invalid()]), FakeBackend(), clock=clock)
        self.assertEqual(result.outcome, TerminalDriveOutcome.SENSOR_INVALID)
        self.assertLess(result.driven_s, 0.6 + 0.35 + 1e-6)

    def test_stop_before_start_never_drives(self):
        backend = FakeBackend()
        result, _ = run(FakeReader([valid(100)]), backend, stop_after_waits=0)
        self.assertEqual(result.reason, "STOP_BEFORE_START")
        self.assertEqual(backend.events, [("stop",)])

    def test_obstacle_exactly_at_threshold_stops(self):
        result, _ = run(FakeReader([valid(100), valid(25)]), FakeBackend())
        self.assertEqual(result.outcome, TerminalDriveOutcome.OBSTACLE)

    def test_keyboard_interrupt_inside_sensor_read_while_driving_stops(self):
        backend = FakeBackend()

        class InterruptingReader(FakeReader):
            def read(self, sensor_id):
                if self.calls >= 1:
                    raise KeyboardInterrupt
                return super().read(sensor_id)

        with self.assertRaises(KeyboardInterrupt):
            run(InterruptingReader([valid(100)]), backend)
        self.assertEqual(backend.events, [("forward", 0.30), ("stop",)])

    def test_limits_reject_unsafe_values(self):
        for kwargs in (
            {"speed_fraction": 0.5}, {"speed_fraction": 0.1},
            {"max_duration": timedelta(seconds=16)}, {"max_duration": timedelta(0)},
            {"obstacle_cm": 0}, {"poll_interval_s": 1.0}, {"max_consecutive_invalid": 0},
            {"max_blind_s": 0}, {"max_blind_s": 2.0},
        ):
            base = {"speed_fraction": 0.30, "max_duration": timedelta(seconds=5), "obstacle_cm": 25.0}
            base.update(kwargs)
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                TerminalDriveLimits(**base)


if __name__ == "__main__":
    unittest.main()
