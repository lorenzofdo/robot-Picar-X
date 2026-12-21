from __future__ import annotations

from datetime import datetime, timedelta, timezone
import unittest

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.supervised_advance import (
    SupervisedAdvanceLimits,
    SupervisedAdvanceOutcome,
    execute_supervised_advance,
)


NOW = datetime(2026, 11, 17, 12, 0, tzinfo=timezone.utc)


class Reader:
    def __init__(self, values):
        self.values = iter(values)

    def read(self, sensor_id):
        return next(self.values)


class Backend:
    def __init__(self, fail=False, stop_fail=False):
        self.fail, self.stop_fail, self.drives, self.stops = fail, stop_fail, [], 0

    def drive_forward(self, speed):
        self.drives.append(speed)
        if self.fail:
            raise RuntimeError("motor")

    def stop(self):
        self.stops += 1
        if self.stop_fail:
            raise RuntimeError("stop")


def obs(value, sequence, *, quality=ObservationQuality.VALID):
    return SensorObservation("ultrasonic_front", value if quality is ObservationQuality.VALID else None,
                             "cm", NOW, quality, None if quality is ObservationQuality.VALID else "TEST", sequence)


class SupervisedAdvanceTests(unittest.TestCase):
    def attempt(self, readings, backend=None, **overrides):
        elapsed = [0.0]
        limits = SupervisedAdvanceLimits(
            speed_fraction=0.30, target_progress_cm=20.0, minimum_obstacle_cm=25.0,
            initial_clearance_margin_cm=5.0, max_duration=timedelta(seconds=2), poll_interval_s=0.1,
        )
        options = dict(
            reader=Reader(readings), backend=backend or Backend(), limits=limits,
            now=lambda: NOW, monotonic=lambda: elapsed[0], wait=lambda seconds: elapsed.__setitem__(0, elapsed[0] + seconds),
        )
        options.update(overrides)
        return execute_supervised_advance(**options)

    def test_target_is_reached_from_ultrasonic_reference_then_stopped(self):
        backend = Backend()
        result = self.attempt([obs(60, 1), obs(52, 2), obs(40, 3)], backend)
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.TARGET_REACHED)
        self.assertEqual((backend.drives, backend.stops), ([0.30], 1))
        self.assertEqual(result.estimated_progress_cm, 20.0)

    def test_ten_centimetre_target_is_allowed_for_first_ground_calibration(self):
        limits = SupervisedAdvanceLimits(
            speed_fraction=0.30, target_progress_cm=10.0, minimum_obstacle_cm=25.0,
            initial_clearance_margin_cm=5.0, max_duration=timedelta(seconds=2), poll_interval_s=0.1,
        )
        backend = Backend()
        elapsed = [0.0]
        result = execute_supervised_advance(
            reader=Reader([obs(50, 1), obs(40, 2)]), backend=backend, limits=limits,
            now=lambda: NOW, monotonic=lambda: elapsed[0], wait=lambda seconds: elapsed.__setitem__(0, elapsed[0] + seconds),
        )
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.TARGET_REACHED)

    def test_initial_read_created_immediately_after_now_is_accepted(self):
        backend = Backend()
        elapsed = [0.0]
        just_read = SensorObservation("ultrasonic_front", 50.0, "cm", NOW + timedelta(milliseconds=20), ObservationQuality.VALID, sequence=1)
        result = execute_supervised_advance(
            reader=Reader([just_read, obs(40, 2)]), backend=backend,
            limits=SupervisedAdvanceLimits(0.30, 10.0, 25.0, 5.0, timedelta(seconds=2), 0.1),
            now=lambda: NOW, monotonic=lambda: elapsed[0], wait=lambda seconds: elapsed.__setitem__(0, elapsed[0] + seconds),
        )
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.TARGET_REACHED)

    def test_target_outside_ten_to_twenty_centimetres_is_rejected(self):
        for target in (9.9, 20.1):
            with self.subTest(target=target):
                with self.assertRaises(ValueError):
                    SupervisedAdvanceLimits(0.30, target, 25.0, 5.0, timedelta(seconds=2), 0.1)

    def test_four_second_limit_is_allowed_but_above_is_rejected(self):
        SupervisedAdvanceLimits(0.30, 20.0, 25.0, 5.0, timedelta(seconds=4), 0.1)
        with self.assertRaises(ValueError):
            SupervisedAdvanceLimits(0.30, 20.0, 25.0, 5.0, timedelta(seconds=4.1), 0.1)

    def test_obstacle_during_motion_stops_before_target(self):
        backend = Backend()
        result = self.attempt([obs(60, 1), obs(24, 2)], backend)
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.OBSTACLE_STOP)
        self.assertEqual((backend.drives, backend.stops), ([0.30], 1))

    def test_invalid_reading_during_motion_stops(self):
        backend = Backend()
        result = self.attempt([obs(60, 1), obs(None, 2, quality=ObservationQuality.INVALID)], backend)
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.SENSOR_BLOCKED)
        self.assertEqual(backend.stops, 1)

    def test_repeated_sequence_during_motion_blocks_as_frozen_sensor(self):
        backend = Backend()
        result = self.attempt([obs(60, 1), obs(58, 1)], backend)
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.SENSOR_BLOCKED)
        self.assertEqual(backend.stops, 1)

    def test_stale_or_wrong_source_reading_during_motion_blocks(self):
        stale = SensorObservation("ultrasonic_front", 58.0, "cm", NOW - timedelta(seconds=2), ObservationQuality.VALID, sequence=2)
        wrong_source = SensorObservation("grayscale_left", 58.0, "cm", NOW, ObservationQuality.VALID, sequence=2)
        for reading in (stale, wrong_source):
            with self.subTest(reading=reading):
                backend = Backend()
                result = self.attempt([obs(60, 1), reading], backend)
                self.assertEqual(result.outcome, SupervisedAdvanceOutcome.SENSOR_BLOCKED)
                self.assertEqual(backend.stops, 1)

    def test_timeout_stops_when_reference_does_not_change(self):
        backend = Backend()
        result = self.attempt([obs(60, index) for index in range(1, 30)], backend)
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.TIMEOUT)
        self.assertEqual(backend.stops, 1)

    def test_insufficient_initial_clearance_never_drives(self):
        backend = Backend()
        result = self.attempt([obs(49, 1)], backend)
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.PRECHECK_BLOCKED)
        self.assertEqual(backend.drives, [])
        self.assertEqual(backend.stops, 1)

    def test_motor_error_still_requests_stop(self):
        backend = Backend(fail=True)
        result = self.attempt([obs(60, 1)], backend)
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.ACTUATION_ERROR)
        self.assertEqual(backend.stops, 1)

    def test_stop_error_overrides_result(self):
        backend = Backend(stop_fail=True)
        result = self.attempt([obs(60, 1), obs(40, 2)], backend)
        self.assertEqual(result.outcome, SupervisedAdvanceOutcome.STOP_ERROR)
