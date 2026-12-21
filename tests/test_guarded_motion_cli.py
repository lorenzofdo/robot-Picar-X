from __future__ import annotations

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

from robotica.contracts import ObservationQuality, SensorObservation
from robotica import guarded_motion_cli
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend


NOW = datetime(2026, 11, 17, 12, 0, tzinfo=timezone.utc)
BASE = ["--ultrasonido", "D2:D3", "--cableado-verificado", "--umbral-obstaculo-cm", "25"]
ROOT = Path(__file__).resolve().parents[1]


class StaticReader:
    def __init__(self, observation: SensorObservation) -> None:
        self.observation = observation

    def read(self, sensor_id: str) -> SensorObservation:
        return self.observation


class RecordingMotionBackend:
    def __init__(self) -> None:
        self.drives: list[float] = []
        self.stops = 0

    def drive_forward(self, speed: float) -> None:
        self.drives.append(speed)

    def stop(self) -> None:
        self.stops += 1


class GuardedMotionCliTests(unittest.TestCase):
    def observation(self, value: float | None, quality=ObservationQuality.VALID) -> SensorObservation:
        if quality is ObservationQuality.VALID:
            return SensorObservation("ultrasonic_front", value, "cm", NOW, quality, sequence=1)
        return SensorObservation("ultrasonic_front", None, "cm", NOW, quality, "TEST", sequence=1)

    def run_main(self, argv, observation, *, backend_factory=None):
        calls: list[str] = []
        out = io.StringIO()

        def reader_factory(pins, clock):
            calls.append("reader")
            return StaticReader(observation)

        def default_factory():
            calls.append("motor")
            return RecordingMotionBackend()

        code = guarded_motion_cli.main(
            argv,
            reader_factory=reader_factory,
            motion_backend_factory=backend_factory or default_factory,
            clock=lambda: NOW,
            wait=lambda _: None,
            stdout=out,
        )
        return code, json.loads(out.getvalue()), calls

    def test_check_only_clear_path_never_builds_motor_backend(self):
        code, document, calls = self.run_main([*BASE, "--enlace-local-confirmado"], self.observation(40.0))
        self.assertEqual(code, 0)
        self.assertEqual(document["outcome"], "ALLOW")
        self.assertEqual(calls, ["reader"])
        self.assertFalse(document["physical_pulse_requested"])

    def test_obstacle_blocks_without_building_motor_backend(self):
        code, document, calls = self.run_main([*BASE, "--enlace-local-confirmado"], self.observation(20.0))
        self.assertEqual(code, 1)
        self.assertEqual(document["outcome"], "BLOCKED")
        self.assertEqual(calls, ["reader"])

    def test_physical_mode_needs_both_explicit_confirmations_before_reader_or_motor(self):
        code, document, calls = self.run_main([*BASE, "--pulso-fisico"], self.observation(40.0))
        self.assertEqual(code, 2)
        self.assertEqual(document["reason"], "PHYSICAL_CONFIRMATION_REQUIRED")
        self.assertEqual(calls, [])

    def test_physical_mode_uses_compiled_limits_and_stops(self):
        backend = RecordingMotionBackend()
        code, document, calls = self.run_main(
            [*BASE, "--pulso-fisico", "--entiendo-limites-d5", "--enlace-local-confirmado"],
            self.observation(40.0), backend_factory=lambda: backend,
        )
        self.assertEqual(code, 0)
        self.assertEqual(document["duration_ms"], 300)
        self.assertEqual(backend.drives, [0.30])
        self.assertEqual(backend.stops, 1)
        self.assertEqual(calls, ["reader"])

    def test_physical_mode_with_obstacle_never_loads_sdk_or_creates_motors(self):
        loads: list[str] = []

        def loader():
            loads.append("sdk")
            raise AssertionError("un obstáculo no debe cargar el SDK de motores")

        backend = RobotHatV4MotionBackend(sdk_loader=loader)
        code, document, calls = self.run_main(
            [*BASE, "--pulso-fisico", "--entiendo-limites-d5", "--enlace-local-confirmado"],
            self.observation(20.0), backend_factory=lambda: backend,
        )
        self.assertEqual(code, 1)
        self.assertEqual(document["outcome"], "BLOCKED")
        self.assertEqual(calls, ["reader"])
        self.assertEqual(loads, [])

    def test_unverified_cable_stops_before_reader_or_motor(self):
        code, document, calls = self.run_main(
            ["--ultrasonido", "D2:D3", "--umbral-obstaculo-cm", "25"], self.observation(40.0)
        )
        self.assertEqual(code, 2)
        self.assertEqual(document["reason"], "CABLEADO_UNVERIFIED")
        self.assertEqual(calls, [])


@unittest.skipUnless(os.name == "posix" and shutil.which("sh") and shutil.which("python3"),
                     "requiere sh y python3 nativos de POSIX")
class GuardedForwardLauncherTests(unittest.TestCase):
    def test_launcher_ignores_pythonpath_and_blocks_before_hardware_without_cable_confirmation(self):
        """El envoltorio debe ser ejecutable desde fuera y no importar la HAT en modo bloqueado."""
        with tempfile.TemporaryDirectory(prefix="guardia espacios ") as tmp:
            temporary_root = Path(tmp)
            project = temporary_root / "proyecto con espacios"
            (project / "scripts").mkdir(parents=True)
            shutil.copy2(ROOT / "scripts" / "guarded_forward.sh", project / "scripts")
            shutil.copytree(ROOT / "src", project / "src", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
            foreign = temporary_root / "foreign"
            foreign.mkdir()
            marker = foreign / "sitecustomize-used"
            (foreign / "sitecustomize.py").write_text(
                f"open({str(marker)!r}, 'w').close()", encoding="utf-8"
            )
            environment = os.environ.copy()
            environment["PYTHONPATH"] = str(foreign)

            result = subprocess.run(
                ["sh", str(project / "scripts" / "guarded_forward.sh"), "--ultrasonido", "D2:D3",
                 "--umbral-obstaculo-cm", "25"],
                cwd=temporary_root, env=environment, capture_output=True, text=True, timeout=20,
            )

            self.assertEqual(result.returncode, 2, result.stderr)
            self.assertEqual(json.loads(result.stdout), {"outcome": "ERROR", "reason": "CABLEADO_UNVERIFIED"})
            self.assertFalse(marker.exists())
            self.assertFalse(list(project.rglob("__pycache__")))


if __name__ == "__main__":
    unittest.main()
