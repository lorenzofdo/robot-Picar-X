from __future__ import annotations

from datetime import datetime, timedelta, timezone
import unittest

from robotica.contracts import ObservationQuality, SensorObservation
from robotica.guarded_motion import (
    GuardedMotionLimits,
    GuardedMotionOutcome,
    execute_guarded_forward_pulse,
)
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend


NOW = datetime(2026, 11, 17, 12, 0, tzinfo=timezone.utc)


class StaticReader:
    def __init__(self, observation: SensorObservation | Exception) -> None:
        self.observation = observation
        self.calls = 0

    def read(self, sensor_id: str) -> SensorObservation:
        self.calls += 1
        if isinstance(self.observation, Exception):
            raise self.observation
        return self.observation


class RecordingBackend:
    def __init__(self, *, drive_error: Exception | None = None, stop_error: Exception | None = None) -> None:
        self.drive_error = drive_error
        self.stop_error = stop_error
        self.speeds: list[float] = []
        self.stop_calls = 0

    def drive_forward(self, speed_fraction: float) -> None:
        self.speeds.append(speed_fraction)
        if self.drive_error is not None:
            raise self.drive_error

    def stop(self) -> None:
        self.stop_calls += 1
        if self.stop_error is not None:
            raise self.stop_error


class GuardedMotionTests(unittest.TestCase):
    def observation(self, distance_cm: float | None = 80.0, *, quality=ObservationQuality.VALID) -> SensorObservation:
        if quality is ObservationQuality.VALID:
            return SensorObservation("ultrasonic_front", distance_cm, "cm", NOW, quality, sequence=1)
        return SensorObservation("ultrasonic_front", None, "cm", NOW, quality, "TEST_FAILURE", sequence=1)

    def attempt(self, reader, backend, **overrides):
        options = {
            "reader": reader,
            "backend": backend,
            "limits": GuardedMotionLimits(max_speed_fraction=0.30, max_duration=timedelta(seconds=1)),
            "speed_fraction": 0.30,
            "duration": timedelta(milliseconds=200),
            "now": NOW,
            "max_observation_age": timedelta(seconds=1),
            "previous_ultrasonic_sequence": None,
            "emergency_stop": False,
            "network_connected": True,
            "minimum_obstacle_cm": 25,
            "max_obstacle_age_s": 1,
            "wait": lambda seconds: None,
        }
        options.update(overrides)
        return execute_guarded_forward_pulse(**options)

    def test_valid_fresh_clear_reading_drives_once_then_stops(self):
        backend = RecordingBackend()
        result = self.attempt(StaticReader(self.observation()), backend)

        self.assertEqual(result.outcome, GuardedMotionOutcome.COMPLETED)
        self.assertEqual(result.reason, "COMPLETED")
        self.assertEqual(backend.speeds, [0.30])
        self.assertEqual(backend.stop_calls, 1)

    def test_observation_created_immediately_after_captured_now_is_not_rejected_as_future(self):
        backend = RecordingBackend()
        just_read = SensorObservation(
            "ultrasonic_front", 80.0, "cm", NOW + timedelta(milliseconds=20),
            ObservationQuality.VALID, sequence=1,
        )
        result = self.attempt(StaticReader(just_read), backend)
        self.assertEqual(result.outcome, GuardedMotionOutcome.COMPLETED)
        self.assertEqual(backend.speeds, [0.30])

    def test_invalid_or_near_observation_never_drives_and_stops(self):
        cases = (
            StaticReader(self.observation(quality=ObservationQuality.INVALID)),
            StaticReader(self.observation(25.0)),
            StaticReader(self.observation(10.0)),
            StaticReader(RuntimeError("sensor unavailable")),
        )
        for reader in cases:
            with self.subTest(reader=reader):
                backend = RecordingBackend()
                result = self.attempt(reader, backend)
                self.assertEqual(result.outcome, GuardedMotionOutcome.BLOCKED)
                self.assertEqual(backend.speeds, [])
                self.assertEqual(backend.stop_calls, 1)

    def test_stop_and_network_conditions_block_before_drive(self):
        for overrides in ({"emergency_stop": True}, {"network_connected": False}):
            with self.subTest(overrides=overrides):
                backend = RecordingBackend()
                result = self.attempt(StaticReader(self.observation()), backend, **overrides)
                self.assertEqual(result.outcome, GuardedMotionOutcome.BLOCKED)
                self.assertEqual(backend.speeds, [])
                self.assertEqual(backend.stop_calls, 1)

    def test_backend_or_wait_error_stops_and_returns_error(self):
        cases = (
            (RecordingBackend(drive_error=RuntimeError("drive failed")), lambda seconds: None),
            (RecordingBackend(), lambda seconds: (_ for _ in ()).throw(RuntimeError("wait failed"))),
        )
        for backend, wait in cases:
            with self.subTest(backend=backend):
                result = self.attempt(StaticReader(self.observation()), backend, wait=wait)
                self.assertEqual(result.outcome, GuardedMotionOutcome.ERROR)
                self.assertEqual(backend.stop_calls, 1)

    def test_invalid_limits_or_speed_do_not_drive_and_attempt_stop(self):
        backend = RecordingBackend()
        result = self.attempt(StaticReader(self.observation()), backend, speed_fraction=0.31)
        self.assertEqual(result.outcome, GuardedMotionOutcome.BLOCKED)
        self.assertEqual(result.reason, "LIMIT_EXCEEDED")
        self.assertEqual(backend.speeds, [])
        self.assertEqual(backend.stop_calls, 1)

    def test_stop_failure_is_reported(self):
        backend = RecordingBackend(stop_error=RuntimeError("stop failed"))
        result = self.attempt(StaticReader(self.observation()), backend)
        self.assertEqual(result.outcome, GuardedMotionOutcome.ERROR)
        self.assertEqual(result.reason, "STOP_ERROR")

    def test_blocked_reading_does_not_load_or_create_robot_hat_motors(self):
        loads: list[str] = []

        def loader():
            loads.append("sdk")
            raise AssertionError("el SDK no debe cargarse al bloquear")

        backend = RobotHatV4MotionBackend(sdk_loader=loader)
        result = self.attempt(StaticReader(self.observation(10.0)), backend)
        self.assertEqual(result.outcome, GuardedMotionOutcome.BLOCKED)
        self.assertEqual(loads, [])


if __name__ == "__main__":
    unittest.main()
