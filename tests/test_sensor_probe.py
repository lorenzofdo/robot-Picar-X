"""Pruebas de la sonda de sensores con un SDK falso; no usan la HAT ni actuadores."""

import ast
import contextlib
from datetime import datetime, timezone
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from robotica import sensor_probe
from robotica.sensor_ids import GRAYSCALE_CENTER, GRAYSCALE_LEFT, GRAYSCALE_RIGHT, ULTRASONIC_FRONT


ROOT = Path(__file__).resolve().parents[1]
NOW = datetime(2026, 11, 12, 18, 0, tzinfo=timezone.utc)
ALL_CHANNELS = [
    "--ultrasonido", "D2:D3",
    "--gris-izquierdo", "A0",
    "--gris-central", "A1",
    "--gris-derecho", "A2",
]
FORBIDDEN = ("Picarx", "PWM", "Servo", "Motor")


class FakeRobotHat:
    """SDK falso: registra cada objeto creado y falla si se pide un actuador."""

    def __init__(self, events, *, distance=42.5, adc_values=None, read_error=None):
        self.events = events
        self.distance = distance
        self.adc_values = adc_values or {"A0": 108, "A1": 2048, "A2": 4010}
        self.read_error = read_error

    def ADC(self, channel):
        sdk = self
        sdk.events.append(("ADC", channel))

        class Device:
            def read(self):
                sdk.events.append(("ADC.read", channel))
                if sdk.read_error is not None:
                    raise sdk.read_error
                return sdk.adc_values[channel]

        return Device()

    def Pin(self, name):
        self.events.append(("Pin", name))
        return name

    def Ultrasonic(self, trigger, echo):
        sdk = self
        sdk.events.append(("Ultrasonic", trigger, echo))

        class Device:
            def read(self):
                sdk.events.append(("Ultrasonic.read",))
                return sdk.distance

        return Device()

    def __getattr__(self, name):
        if name in FORBIDDEN:
            self.events.append(("FORBIDDEN", name))
            raise AssertionError(f"la sonda no debe usar {name}")
        raise AttributeError(name)


class SensorProbeTests(unittest.TestCase):
    def run_main(self, argv, *, sdk=None, loader_error=None):
        events, loads, sleeps = [], [], []

        def loader():
            loads.append("load")
            if loader_error is not None:
                raise loader_error
            return sdk if sdk is not None else FakeRobotHat(events)

        if sdk is not None:
            sdk.events = events
        out = io.StringIO()
        with contextlib.redirect_stderr(io.StringIO()):
            code = sensor_probe.main(
                argv, module_loader=loader, clock=lambda: NOW, sleep=sleeps.append, stdout=out
            )
        return code, out.getvalue(), events, loads, sleeps

    def readings(self, output):
        return {item["sensor_id"]: item for item in json.loads(output)["readings"]}

    def test_module_import_does_not_load_sdk_or_hardware_libraries(self):
        code = (
            "import sys; sys.path.insert(0, sys.argv[1]); import robotica.sensor_probe; "
            "blocked={'picarx','robot_hat','RPi','gpiozero','smbus','smbus2','spidev','pigpio','lgpio'}; "
            "print(sorted(name for name in sys.modules if name.split('.')[0] in blocked))"
        )
        result = subprocess.run(
            [sys.executable, "-B", "-c", code, str(ROOT / "src")],
            check=True, capture_output=True, text=True, timeout=10,
        )
        self.assertEqual(result.stdout.strip(), "[]")

    def test_source_never_references_actuators(self):
        tree = ast.parse((ROOT / "src" / "robotica" / "sensor_probe.py").read_text(encoding="utf-8"))
        names = {node.id for node in ast.walk(tree) if isinstance(node, ast.Name)}
        names |= {node.attr for node in ast.walk(tree) if isinstance(node, ast.Attribute)}
        self.assertFalse(names & set(FORBIDDEN))

    def test_unverified_channels_are_unknown_and_never_load_the_sdk(self):
        code, output, events, loads, _ = self.run_main([*ALL_CHANNELS, "--json"])

        self.assertEqual(code, 1)
        self.assertEqual((events, loads), ([], []))
        for item in self.readings(output).values():
            self.assertEqual(item["quality"], "UNKNOWN")
            self.assertEqual(item["reason"], "PHYSICAL_CONFIGURATION_UNVERIFIED")
            self.assertIsNone(item["value"])

    def test_verified_channels_return_valid_readings_without_actuators(self):
        code, output, events, loads, _ = self.run_main([*ALL_CHANNELS, "--cableado-verificado", "--json"])

        self.assertEqual(code, 0)
        self.assertEqual(loads, ["load"] * 4)
        document = json.loads(output)
        self.assertTrue(document["read_only"])
        self.assertTrue(document["all_requested_valid"])
        readings = self.readings(output)
        self.assertEqual(
            {sensor: (item["quality"], item["value"], item["unit"], item["channel"]) for sensor, item in readings.items()},
            {
                ULTRASONIC_FRONT: ("VALID", 42.5, "cm", "ultrasonic:D2:D3"),
                GRAYSCALE_LEFT: ("VALID", 108.0, "adc_raw", "adc:A0"),
                GRAYSCALE_CENTER: ("VALID", 2048.0, "adc_raw", "adc:A1"),
                GRAYSCALE_RIGHT: ("VALID", 4010.0, "adc_raw", "adc:A2"),
            },
        )
        self.assertEqual(readings[ULTRASONIC_FRONT]["observed_at"], NOW.isoformat())
        self.assertFalse([event for event in events if event[0] == "FORBIDDEN"])
        self.assertEqual(
            {event[0] for event in events}, {"Pin", "Ultrasonic", "Ultrasonic.read", "ADC", "ADC.read"}
        )

    def test_non_positive_distance_is_invalid(self):
        for distance in (-1, -2, 0):
            with self.subTest(distance=distance):
                sdk = FakeRobotHat([], distance=distance)
                code, output, *_ = self.run_main(
                    ["--ultrasonido", "D2:D3", "--cableado-verificado", "--json"], sdk=sdk
                )
                item = self.readings(output)[ULTRASONIC_FRONT]
                self.assertEqual(code, 1)
                self.assertEqual((item["quality"], item["value"], item["reason"]),
                                 ("INVALID", None, "NON_POSITIVE_DISTANCE"))

    def test_missing_sdk_is_unknown_with_explicit_detail(self):
        code, output, *_ = self.run_main(
            ["--gris-izquierdo", "A0", "--cableado-verificado", "--json"],
            loader_error=ModuleNotFoundError("No module named 'robot_hat'"),
        )

        item = self.readings(output)[GRAYSCALE_LEFT]
        self.assertEqual(code, 1)
        self.assertEqual(
            (item["quality"], item["reason"], item["detail"]),
            ("UNKNOWN", "BACKEND_READ_ERROR", "SDK_IMPORT_ERROR:ModuleNotFoundError"),
        )

    def test_device_read_error_is_unknown_with_error_type(self):
        sdk = FakeRobotHat([], read_error=OSError("I2C no responde"))
        code, output, *_ = self.run_main(
            ["--gris-central", "A1", "--cableado-verificado", "--json"], sdk=sdk
        )

        item = self.readings(output)[GRAYSCALE_CENTER]
        self.assertEqual(code, 1)
        self.assertEqual((item["quality"], item["detail"]), ("UNKNOWN", "OSError"))

    def test_undeclared_sensors_are_reported_but_do_not_change_the_result(self):
        code, output, *_ = self.run_main(["--ultrasonido", "D2:D3", "--cableado-verificado", "--json"])

        readings = self.readings(output)
        self.assertEqual(code, 0)
        self.assertEqual(list(readings), [ULTRASONIC_FRONT, GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT])
        for sensor in (GRAYSCALE_LEFT, GRAYSCALE_CENTER, GRAYSCALE_RIGHT):
            self.assertEqual((readings[sensor]["quality"], readings[sensor]["reason"]),
                             ("UNKNOWN", "SENSOR_NOT_CONFIGURED"))

    def test_no_declared_channel_never_reports_success(self):
        code, output, events, loads, _ = self.run_main(["--cableado-verificado"])

        self.assertEqual(code, 1)
        self.assertEqual((events, loads), ([], []))
        self.assertIn("No se declaró ningún canal", output)

    def test_samples_are_ordered_spaced_and_sequenced(self):
        code, output, _, _, sleeps = self.run_main(
            [*ALL_CHANNELS, "--cableado-verificado", "--muestras", "3", "--intervalo", "0.2", "--json"]
        )

        readings = json.loads(output)["readings"]
        self.assertEqual(code, 0)
        self.assertEqual(len(readings), 12)
        self.assertEqual(sleeps, [0.2, 0.2])
        ultrasonic = [item for item in readings if item["sensor_id"] == ULTRASONIC_FRONT]
        self.assertEqual([(item["sample"], item["sequence"]) for item in ultrasonic], [(1, 1), (2, 2), (3, 3)])

    def test_same_inputs_give_identical_output(self):
        argv = [*ALL_CHANNELS, "--cableado-verificado", "--muestras", "2"]
        first = self.run_main(argv)[1]
        second = self.run_main(argv)[1]

        self.assertEqual(first, second)

    def test_text_output_shows_quality_reason_and_limits(self):
        code, output, *_ = self.run_main([*ALL_CHANNELS])

        self.assertEqual(code, 1)
        self.assertIn("no crea Picarx(), PWM, servos ni motores", output)
        self.assertIn("Sin --cableado-verificado no se importa el SDK", output)
        self.assertIn("declaración de quien ejecuta", output)
        self.assertIn("no es una verificación automática", output)
        self.assertIn("UNKNOWN", output)
        self.assertIn("motivo=PHYSICAL_CONFIGURATION_UNVERIFIED", output)
        self.assertIn("no autoriza movimiento", output)

    def test_invalid_arguments_stop_before_touching_the_sdk(self):
        cases = (
            ["--ultrasonido", "D2"],
            ["--ultrasonido", "D9:D3"],
            ["--gris-izquierdo", "A8"],
            ["--gris-izquierdo", "A0", "--gris-central", "A0"],
            ["--muestras", "0"],
            ["--muestras", "101"],
            ["--intervalo", "0"],
            ["--intervalo", "nan"],
            ["--intervalo", "11"],
        )
        for argv in cases:
            with self.subTest(argv=argv):
                with self.assertRaises(SystemExit) as raised:
                    self.run_main([*argv, "--cableado-verificado"])
                self.assertEqual(raised.exception.code, 2)


@unittest.skipUnless(os.name == "posix" and shutil.which("sh") and shutil.which("python3"),
                     "requiere sh y python3 nativos de POSIX")
class LauncherTests(unittest.TestCase):
    def test_launcher_runs_from_other_directory_without_touching_the_hat(self):
        with tempfile.TemporaryDirectory(prefix="sonda espacios ") as tmp:
            tmp = Path(tmp)
            project = tmp / "proyecto con espacios"
            (project / "scripts").mkdir(parents=True)
            shutil.copy2(ROOT / "scripts" / "read_sensors.sh", project / "scripts")
            shutil.copytree(ROOT / "src", project / "src", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
            foreign = tmp / "foreign"
            foreign.mkdir()
            marker = foreign / "marker"
            (foreign / "sitecustomize.py").write_text(f"open({str(marker)!r}, 'w').close()", encoding="utf-8")
            env = os.environ.copy()
            env["PYTHONPATH"] = str(foreign)

            result = subprocess.run(
                ["sh", str(project / "scripts" / "read_sensors.sh"), *ALL_CHANNELS, "--json"],
                cwd=tmp, env=env, capture_output=True, text=True, timeout=20,
            )

            self.assertEqual(result.returncode, 1, result.stderr)
            document = json.loads(result.stdout)
            self.assertEqual({item["quality"] for item in document["readings"]}, {"UNKNOWN"})
            self.assertFalse(marker.exists())
            self.assertFalse(list(project.rglob("__pycache__")))


if __name__ == "__main__":
    unittest.main()
