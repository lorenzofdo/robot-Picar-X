"""Pruebas aisladas del backend Robot HAT; no requieren SDK ni HAT."""

from datetime import datetime, timezone
from pathlib import Path
import subprocess
import sys
import unittest

from robotica.hardware_sensors import ReadOnlyHardwareSensorReader, SensorBinding
from robotica.robot_hat_backend import RobotHatV4ReadOnlyBackend, adc_key, ultrasonic_key
from robotica.sensor_ids import GRAYSCALE_LEFT, ULTRASONIC_FRONT


NOW = datetime(2026, 11, 10, 12, 0, tzinfo=timezone.utc)


class FakeADC:
    def __init__(self, channel, events):
        self.channel = channel
        self.events = events
        events.append(("ADC", channel))

    def read(self):
        self.events.append(("ADC.read", self.channel))
        return 1234


class FakePin:
    def __init__(self, pin, events):
        self.pin = pin
        events.append(("Pin", pin))


class FakeUltrasonic:
    def __init__(self, trigger, echo, events):
        self.events = events
        events.append(("Ultrasonic", trigger.pin, echo.pin))

    def read(self):
        self.events.append(("Ultrasonic.read",))
        return 42.5


class FakeRobotHat:
    def __init__(self, events):
        self.events = events

    def ADC(self, channel):
        return FakeADC(channel, self.events)

    def Pin(self, pin):
        return FakePin(pin, self.events)

    def Ultrasonic(self, trigger, echo):
        return FakeUltrasonic(trigger, echo, self.events)


class RobotHatV4ReadOnlyBackendTests(unittest.TestCase):
    def backend(self, events, load_count):
        def load():
            load_count.append("load")
            return FakeRobotHat(events)

        return RobotHatV4ReadOnlyBackend(module_loader=load, clock=lambda: NOW)

    def test_module_import_does_not_load_robot_hat(self):
        src = Path(__file__).resolve().parents[1] / "src"
        code = (
            "import sys; sys.path.insert(0, sys.argv[1]); import robotica.robot_hat_backend; "
            "print('robot_hat' in sys.modules)"
        )
        result = subprocess.run(
            [sys.executable, "-B", "-c", code, str(src)], check=True, capture_output=True, text=True
        )
        self.assertEqual(result.stdout.strip(), "False")

    def test_constructor_does_not_load_or_create_a_hardware_object(self):
        events, loads = [], []
        self.backend(events, loads)

        self.assertEqual((events, loads), ([], []))

    def test_adc_is_lazy_cached_and_keeps_a_per_channel_sequence(self):
        events, loads = [], []
        backend = self.backend(events, loads)
        binding = SensorBinding(GRAYSCALE_LEFT, adc_key("A0"), "adc_raw", True)

        first = backend.read(binding)
        second = backend.read(binding)

        self.assertEqual((first.value, first.observed_at, first.sequence), (1234, NOW, 1))
        self.assertEqual((second.value, second.sequence), (1234, 2))
        self.assertEqual(loads, ["load"])
        self.assertEqual(events, [("ADC", "A0"), ("ADC.read", "A0"), ("ADC.read", "A0")])

    def test_ultrasonic_uses_only_explicit_digital_pair(self):
        events, loads = [], []
        backend = self.backend(events, loads)
        binding = SensorBinding(ULTRASONIC_FRONT, ultrasonic_key("D2", "D3"), "cm", True)

        reading = backend.read(binding)

        self.assertEqual((reading.value, reading.sequence), (42.5, 1))
        self.assertEqual(loads, ["load"])
        self.assertEqual(
            events,
            [("Pin", "D2"), ("Pin", "D3"), ("Ultrasonic", "D2", "D3"), ("Ultrasonic.read",)],
        )

    def test_rejects_implicit_invalid_or_mismatched_configuration(self):
        events, loads = [], []
        backend = self.backend(events, loads)
        cases = (
            SensorBinding(GRAYSCALE_LEFT, "adc:A8", "adc_raw", True),
            SensorBinding(ULTRASONIC_FRONT, adc_key("A0"), "cm", True),
            SensorBinding(ULTRASONIC_FRONT, ultrasonic_key("D2", "D3"), "adc_raw", True),
            SensorBinding(GRAYSCALE_LEFT, ultrasonic_key("D2", "D3"), "cm", True),
        )
        for binding in cases:
            with self.subTest(binding=binding):
                with self.assertRaises(ValueError):
                    backend.read(binding)
        self.assertEqual((events, loads), ([], []))

    def test_direct_backend_call_rejects_unverified_binding_before_loading_sdk(self):
        events, loads = [], []
        backend = self.backend(events, loads)

        with self.assertRaises(ValueError):
            backend.read(SensorBinding(GRAYSCALE_LEFT, adc_key("A0"), "adc_raw", False))

        self.assertEqual((events, loads), ([], []))

    def test_unverified_binding_never_loads_sdk_through_outer_reader(self):
        events, loads = [], []
        backend = self.backend(events, loads)
        reader = ReadOnlyHardwareSensorReader(
            backend,
            [SensorBinding(GRAYSCALE_LEFT, adc_key("A0"), "adc_raw", False)],
            clock=lambda: NOW,
        )

        observation = reader.read(GRAYSCALE_LEFT)

        self.assertEqual(observation.reason, "PHYSICAL_CONFIGURATION_UNVERIFIED")
        self.assertEqual((events, loads), ([], []))


if __name__ == "__main__":
    unittest.main()
