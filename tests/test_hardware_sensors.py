"""Contrato del puente de solo lectura; no importa SDK ni usa hardware."""

from datetime import datetime, timedelta, timezone
import math
from pathlib import Path
import subprocess
import sys
import unittest

from robotica.contracts import ControllerPhase, ObservationQuality, RoundRequest
from robotica.hardware_sensors import RawSensorReading, ReadOnlyHardwareSensorReader, SensorBinding
from robotica.sensor_ids import GRAYSCALE_CENTER, GRAYSCALE_LEFT, GRAYSCALE_RIGHT, ULTRASONIC_FRONT
from robotica.simulated_controller import SimulatedRoundController
from robotica.simulation_flow import request_round_if_not_blocked


NOW = datetime(2026, 11, 10, 10, 0, tzinfo=timezone.utc)


class FakeBackend:
    def __init__(self, responses=None, *, error=False):
        self.responses = responses or {}
        self.error = error
        self.calls = []

    def read(self, binding):
        self.calls.append(binding)
        if self.error:
            raise RuntimeError("I2C no disponible")
        return self.responses.get(binding.backend_key)


def binding(sensor_id=ULTRASONIC_FRONT, *, key="front", unit="cm", verified=True):
    return SensorBinding(sensor_id, key, unit, verified)


class ReadOnlyHardwareSensorReaderTests(unittest.TestCase):
    def reader(self, backend, *bindings):
        return ReadOnlyHardwareSensorReader(backend, bindings, clock=lambda: NOW)

    def test_import_does_not_load_hardware_or_manufacturer_modules(self):
        src = Path(__file__).resolve().parents[1] / "src"
        code = (
            "import sys; sys.path.insert(0, sys.argv[1]); import robotica.hardware_sensors; "
            "blocked={'picarx','robot_hat','RPi','gpiozero','smbus','smbus2','spidev','pigpio'}; "
            "print(sorted(name for name in sys.modules if name.split('.')[0] in blocked))"
        )
        result = subprocess.run(
            [sys.executable, "-B", "-c", code, str(src)], check=True, capture_output=True, text=True
        )
        self.assertEqual(result.stdout.strip(), "[]")

    def test_missing_or_unverified_binding_never_calls_backend(self):
        backend = FakeBackend()
        reader = self.reader(backend, binding(verified=False))

        unverified = reader.read(ULTRASONIC_FRONT)
        absent = reader.read(GRAYSCALE_LEFT)

        self.assertEqual(backend.calls, [])
        self.assertEqual(unverified.reason, "PHYSICAL_CONFIGURATION_UNVERIFIED")
        self.assertEqual(absent.reason, "SENSOR_NOT_CONFIGURED")
        self.assertEqual(unverified.quality, ObservationQuality.UNKNOWN)
        self.assertEqual(absent.quality, ObservationQuality.UNKNOWN)

    def test_valid_ultrasonic_keeps_backend_timestamp_sequence_and_unit(self):
        observed = NOW - timedelta(milliseconds=50)
        backend = FakeBackend({"front": RawSensorReading(48, observed, 12)})

        observation = self.reader(backend, binding()).read(ULTRASONIC_FRONT)

        self.assertEqual(
            (observation.value, observation.unit, observation.observed_at, observation.sequence),
            (48.0, "cm", observed, 12),
        )
        self.assertEqual(observation.quality, ObservationQuality.VALID)

    def test_each_verified_grayscale_channel_keeps_its_configured_unit(self):
        backend = FakeBackend(
            {
                "a0": RawSensorReading(108, NOW, 1),
                "a1": RawSensorReading(2048, NOW, 2),
                "a2": RawSensorReading(4010, NOW, 3),
            }
        )
        reader = self.reader(
            backend,
            binding(GRAYSCALE_LEFT, key="a0", unit="adc_raw"),
            binding(GRAYSCALE_CENTER, key="a1", unit="adc_raw"),
            binding(GRAYSCALE_RIGHT, key="a2", unit="adc_raw"),
        )

        observations = [reader.read(sensor_id) for sensor_id in (GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT)]

        self.assertEqual([item.value for item in observations], [108.0, 2048.0, 4010.0])
        self.assertEqual([item.unit for item in observations], ["adc_raw"] * 3)
        self.assertEqual([item.sequence for item in observations], [1, 2, 3])

    def test_none_and_backend_error_become_unknown(self):
        no_reading = self.reader(FakeBackend({"front": None}), binding()).read(ULTRASONIC_FRONT)
        backend_error = self.reader(FakeBackend(error=True), binding()).read(ULTRASONIC_FRONT)

        self.assertEqual((no_reading.quality, no_reading.reason), (ObservationQuality.UNKNOWN, "NO_READING"))
        self.assertEqual((backend_error.quality, backend_error.reason), (ObservationQuality.UNKNOWN, "BACKEND_READ_ERROR"))

    def test_bad_readings_become_invalid_without_retaining_a_value(self):
        cases = (
            (object(), "MALFORMED_BACKEND_READING"),
            (RawSensorReading(1, datetime(2026, 11, 10, 10, 0), 1), "INVALID_TIMESTAMP"),
            (RawSensorReading(1, NOW, -1), "INVALID_SEQUENCE"),
            (RawSensorReading(True, NOW, 1), "INVALID_VALUE"),
            (RawSensorReading("40", NOW, 1), "INVALID_VALUE"),
            (RawSensorReading(math.nan, NOW, 1), "INVALID_VALUE"),
            (RawSensorReading(math.inf, NOW, 1), "INVALID_VALUE"),
            (RawSensorReading(0, NOW, 1), "NON_POSITIVE_DISTANCE"),
        )
        for raw, reason in cases:
            with self.subTest(reason=reason):
                observation = self.reader(FakeBackend({"front": raw}), binding()).read(ULTRASONIC_FRONT)
                self.assertEqual(
                    (observation.quality, observation.value, observation.reason),
                    (ObservationQuality.INVALID, None, reason),
                )

    def test_unknown_sensor_does_not_reach_backend(self):
        backend = FakeBackend()
        observation = self.reader(backend, binding()).read("temperature")

        self.assertEqual(
            (observation.quality, observation.reason, backend.calls),
            (ObservationQuality.UNKNOWN, "SENSOR_NOT_CONFIGURED", []),
        )

    def test_unknown_hardware_reading_blocks_logical_round(self):
        backend = FakeBackend()
        reader = self.reader(backend, binding(verified=False))
        controller = SimulatedRoundController(clock=lambda: NOW)

        result = request_round_if_not_blocked(
            reader=reader,
            controller=controller,
            request=RoundRequest("real-reader-gate", "route-1", timedelta(seconds=10)),
            now=NOW,
            max_observation_age=timedelta(seconds=1),
            previous_ultrasonic_sequence=None,
            emergency_stop=False,
            network_connected=True,
            minimum_obstacle_cm=25,
            max_obstacle_age_s=1,
        )

        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "SAFETY_BLOCKED")
        self.assertEqual(controller.get_status().phase, ControllerPhase.IDLE)
        self.assertEqual(backend.calls, [])


if __name__ == "__main__":
    unittest.main()
