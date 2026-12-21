from __future__ import annotations

from datetime import timedelta
import unittest

from robotica.controlled_drive import (
    ControlledDriveLimits,
    ControlledDriveOutcome,
    execute_controlled_drive,
)


class Backend:
    def __init__(self, fail: bool = False) -> None:
        self.fail = fail
        self.drives: list[float] = []
        self.stops = 0

    def drive_forward(self, speed_fraction: float) -> None:
        self.drives.append(speed_fraction)
        if self.fail:
            raise RuntimeError("motor")

    def stop(self) -> None:
        self.stops += 1


class ControlledDriveTests(unittest.TestCase):
    def test_operator_stop_is_detected_and_stops_the_same_backend(self):
        elapsed = [0.0]
        backend = Backend()

        result = execute_controlled_drive(
            backend=backend, limits=ControlledDriveLimits(0.15, timedelta(seconds=5), 0.1),
            monotonic=lambda: elapsed[0], wait=lambda seconds: elapsed.__setitem__(0, elapsed[0] + seconds),
            stop_requested=lambda: elapsed[0] >= 0.2,
        )

        self.assertEqual(result.outcome, ControlledDriveOutcome.OPERATOR_STOP)
        self.assertEqual((backend.drives, backend.stops), ([0.15], 1))

    def test_watchdog_stops_at_the_bounded_duration(self):
        elapsed = [0.0]
        backend = Backend()
        result = execute_controlled_drive(
            backend=backend, limits=ControlledDriveLimits(0.15, timedelta(seconds=1), 0.1),
            monotonic=lambda: elapsed[0], wait=lambda seconds: elapsed.__setitem__(0, elapsed[0] + seconds),
            stop_requested=lambda: False,
        )
        self.assertEqual(result.outcome, ControlledDriveOutcome.WATCHDOG_STOP)
        self.assertEqual(backend.stops, 1)

    def test_actuation_error_still_requests_stop(self):
        result = execute_controlled_drive(
            backend=Backend(fail=True), limits=ControlledDriveLimits(0.15, timedelta(seconds=1), 0.1),
            monotonic=lambda: 0.0, wait=lambda _: None, stop_requested=lambda: False,
        )
        self.assertEqual(result.outcome, ControlledDriveOutcome.ACTUATION_ERROR)

    def test_limits_reject_unbounded_or_fast_drive(self):
        with self.assertRaises(ValueError):
            ControlledDriveLimits(0.16, timedelta(seconds=5), 0.1)
        with self.assertRaises(ValueError):
            ControlledDriveLimits(0.15, timedelta(seconds=5.1), 0.1)

