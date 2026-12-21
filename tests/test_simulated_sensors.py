"""Pruebas deterministas de los sensores simulados H2; no usan hardware."""

from datetime import datetime, timedelta, timezone
import unittest

from robotica.contracts import ObservationQuality
from robotica.simulated_sensors import (
    GRAYSCALE_CENTER,
    GRAYSCALE_LEFT,
    GRAYSCALE_RIGHT,
    ULTRASONIC_FRONT,
    ScriptedSensorReader,
    SensorSample,
)


NOW = datetime(2026, 11, 9, 10, 0, tzinfo=timezone.utc)


class ScriptedSensorReaderTests(unittest.TestCase):
    def test_reader_exposes_the_sensor_reader_operation(self):
        reader = ScriptedSensorReader({}, clock=lambda: NOW)
        self.assertTrue(callable(reader.read))

    def test_ultrasonic_valid_reading_keeps_distance_and_unit(self):
        reader = ScriptedSensorReader(
            {ULTRASONIC_FRONT: [SensorSample(42.5, NOW, sequence=1)]},
            clock=lambda: NOW,
        )

        observation = reader.read(ULTRASONIC_FRONT)

        self.assertEqual(observation.quality, ObservationQuality.VALID)
        self.assertEqual(observation.value, 42.5)
        self.assertEqual(observation.unit, "cm")
        self.assertEqual(observation.sequence, 1)

    def test_absent_zero_and_negative_ultrasonic_readings_are_invalid(self):
        reader = ScriptedSensorReader(
            {
                ULTRASONIC_FRONT: [
                    SensorSample(None, NOW, sequence=1),
                    SensorSample(0.0, NOW, sequence=2),
                    SensorSample(-3.0, NOW, sequence=3),
                ]
            },
            clock=lambda: NOW,
        )

        observations = [reader.read(ULTRASONIC_FRONT) for _ in range(3)]

        self.assertEqual(
            [observation.quality for observation in observations],
            [ObservationQuality.INVALID] * 3,
        )
        self.assertEqual([observation.value for observation in observations], [None] * 3)
        self.assertEqual(
            [observation.reason for observation in observations],
            ["ABSENT_READING", "NON_POSITIVE_DISTANCE", "NON_POSITIVE_DISTANCE"],
        )

    def test_grayscale_channels_are_independent_scalar_readers(self):
        reader = ScriptedSensorReader(
            {
                GRAYSCALE_LEFT: [SensorSample(0.1, NOW, sequence=1)],
                GRAYSCALE_CENTER: [SensorSample(0.5, NOW, sequence=1)],
                GRAYSCALE_RIGHT: [SensorSample(0.9, NOW, sequence=1)],
            },
            clock=lambda: NOW,
        )

        values = [
            reader.read(sensor_id).value
            for sensor_id in (GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT)
        ]

        self.assertEqual(values, [0.1, 0.5, 0.9])

    def test_script_can_express_unknown_and_invalid_quality(self):
        reader = ScriptedSensorReader(
            {
                GRAYSCALE_LEFT: [
                    SensorSample(
                        1.0,
                        NOW,
                        sequence=1,
                        quality=ObservationQuality.UNKNOWN,
                        reason="CABLE_UNVERIFIED",
                    ),
                    SensorSample(
                        1.0,
                        NOW,
                        sequence=2,
                        quality=ObservationQuality.INVALID,
                        reason="OUT_OF_RANGE",
                    ),
                ]
            },
            clock=lambda: NOW,
        )

        unknown = reader.read(GRAYSCALE_LEFT)
        invalid = reader.read(GRAYSCALE_LEFT)

        self.assertEqual((unknown.quality, unknown.value, unknown.reason), (ObservationQuality.UNKNOWN, None, "CABLE_UNVERIFIED"))
        self.assertEqual((invalid.quality, invalid.value, invalid.reason), (ObservationQuality.INVALID, None, "OUT_OF_RANGE"))

    def test_absent_unknown_reading_keeps_its_declared_quality(self):
        reader = ScriptedSensorReader(
            {
                GRAYSCALE_LEFT: [
                    SensorSample(
                        None,
                        NOW,
                        sequence=1,
                        quality=ObservationQuality.UNKNOWN,
                        reason="SENSOR_NOT_CONNECTED",
                    )
                ]
            },
            clock=lambda: NOW,
        )

        observation = reader.read(GRAYSCALE_LEFT)

        self.assertEqual(observation.quality, ObservationQuality.UNKNOWN)
        self.assertEqual(observation.reason, "SENSOR_NOT_CONNECTED")

    def test_old_timestamp_stays_observable_for_the_freshness_policy(self):
        reader = ScriptedSensorReader(
            {ULTRASONIC_FRONT: [SensorSample(20.0, NOW - timedelta(seconds=8), sequence=5)]},
            clock=lambda: NOW,
        )

        observation = reader.read(ULTRASONIC_FRONT)

        self.assertFalse(observation.is_fresh(max_age=timedelta(seconds=5), now=NOW))

    def test_repeated_sequence_models_frozen_reading_without_deciding_policy(self):
        reader = ScriptedSensorReader(
            {
                ULTRASONIC_FRONT: [
                    SensorSample(20.0, NOW, sequence=7),
                    SensorSample(20.0, NOW + timedelta(seconds=1), sequence=7),
                ]
            },
            clock=lambda: NOW + timedelta(seconds=2),
        )

        first = reader.read(ULTRASONIC_FRONT)
        second = reader.read(ULTRASONIC_FRONT)

        self.assertEqual((first.sequence, second.sequence), (7, 7))
        self.assertLess(first.observed_at, second.observed_at)
        self.assertEqual(first.quality, ObservationQuality.VALID)
        self.assertEqual(second.quality, ObservationQuality.VALID)

    def test_exhausted_script_returns_unknown_instead_of_a_measurement(self):
        reader = ScriptedSensorReader({}, clock=lambda: NOW)

        observation = reader.read(ULTRASONIC_FRONT)

        self.assertEqual(observation.quality, ObservationQuality.UNKNOWN)
        self.assertIsNone(observation.value)
        self.assertEqual(observation.reason, "SCRIPT_EXHAUSTED")


if __name__ == "__main__":
    unittest.main()
