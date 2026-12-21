from __future__ import annotations

from datetime import timedelta
import unittest

from robotica.supervised_turn import (
    SupervisedTurnLimits,
    SupervisedTurnOutcome,
    execute_supervised_turn,
)


class Backend:
    def __init__(self, *, fail: bool = False, stop_fail: bool = False) -> None:
        self.fail = fail
        self.stop_fail = stop_fail
        self.turns: list[tuple[str, float]] = []
        self.stops = 0

    def drive_turn(self, direction: str, speed_fraction: float) -> None:
        self.turns.append((direction, speed_fraction))
        if self.fail:
            raise RuntimeError("turn failed")

    def stop(self) -> None:
        self.stops += 1
        if self.stop_fail:
            raise RuntimeError("stop failed")


class SupervisedTurnTests(unittest.TestCase):
    def test_short_left_pulse_completes_then_stops(self):
        backend = Backend()
        waits: list[float] = []

        result = execute_supervised_turn(
            backend=backend,
            direction="LEFT",
            limits=SupervisedTurnLimits(0.10, timedelta(milliseconds=200)),
            wait=waits.append,
        )

        self.assertEqual(result.outcome, SupervisedTurnOutcome.COMPLETED)
        self.assertEqual(backend.turns, [("LEFT", 0.10)])
        self.assertEqual((waits, backend.stops), ([0.2], 1))

    def test_actuation_failure_still_stops(self):
        backend = Backend(fail=True)
        result = execute_supervised_turn(
            backend=backend, direction="RIGHT",
            limits=SupervisedTurnLimits(0.10, timedelta(milliseconds=200)), wait=lambda _: None,
        )
        self.assertEqual(result.outcome, SupervisedTurnOutcome.ACTUATION_ERROR)
        self.assertEqual(backend.stops, 1)

    def test_stop_error_overrides_completed_turn(self):
        result = execute_supervised_turn(
            backend=Backend(stop_fail=True), direction="LEFT",
            limits=SupervisedTurnLimits(0.10, timedelta(milliseconds=200)), wait=lambda _: None,
        )
        self.assertEqual(result.outcome, SupervisedTurnOutcome.STOP_ERROR)

    def test_limits_reject_unvalidated_speed_or_duration(self):
        with self.assertRaises(ValueError):
            SupervisedTurnLimits(0.16, timedelta(milliseconds=200))
        with self.assertRaises(ValueError):
            SupervisedTurnLimits(0.10, timedelta(milliseconds=1001))

    def test_one_second_calibration_pulse_is_allowed(self):
        SupervisedTurnLimits(0.15, timedelta(seconds=1))

