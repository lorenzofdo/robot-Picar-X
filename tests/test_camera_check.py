"""Pruebas de inventario con respuestas controladas; no validan hardware."""

import contextlib
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from robotica import camera_check


class CameraCheckTests(unittest.TestCase):
    def test_imports_do_not_load_hardware_libraries(self):
        root = Path(__file__).resolve().parents[1]
        script = (
            "import sys; sys.path.insert(0, sys.argv[1]); "
            "import robotica.camera_check, robotica.camera_capture; "
            "assert not any(m == 'picarx' or m.startswith('robot_hat') "
            "or m.startswith('gpiozero') for m in sys.modules)"
        )
        result = subprocess.run([sys.executable, "-I", "-S", "-B", "-c", script, str(root / "src")],
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)

    def call_main(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = camera_check.main()
        return code, output.getvalue()

    @patch("robotica.camera_check.subprocess.run")
    def test_lists_cameras_without_claiming_camera_works(self, run):
        run.return_value = subprocess.CompletedProcess([], 0, "Available cameras\n0 : imx219 [3280x2464]\n", "")
        code, output = self.call_main()
        self.assertEqual(code, 0)
        self.assertIn("0 : imx219", output)
        self.assertIn("no confirma captura", output)
        self.assertIn("No autoriza el movimiento", output)
        args, kwargs = run.call_args
        self.assertEqual(args[0], ["rpicam-hello", "--list-cameras"])
        self.assertEqual(kwargs["timeout"], 10)
        self.assertEqual(kwargs["stdin"], subprocess.DEVNULL)
        self.assertNotIn("shell", kwargs)

    @patch("robotica.camera_check.subprocess.run")
    def test_no_camera_or_unrecognised_output_is_unknown(self, run):
        for output in ("", "No cameras available!", "unexpected format", "0 : imx219\nNo cameras available!"):
            with self.subTest(output=output):
                run.return_value = subprocess.CompletedProcess([], 0, output, "")
                code, message = self.call_main()
                self.assertEqual(code, 1)
                self.assertIn("DESCONOCIDO", message)

    @patch("robotica.camera_check.subprocess.run")
    def test_nonzero_is_unknown_even_with_camera_text(self, run):
        run.return_value = subprocess.CompletedProcess([], 1, "0 : imx219", "error")
        code, output = self.call_main()
        self.assertEqual(code, 1)
        self.assertIn("DESCONOCIDO", output)
        self.assertIn("error", output)

    @patch("robotica.camera_check.subprocess.run")
    def test_missing_timeout_and_decode_error_are_unknown(self, run):
        failures = (FileNotFoundError(), PermissionError(), subprocess.TimeoutExpired("rpicam-hello", 10), UnicodeError())
        for failure in failures:
            with self.subTest(failure=failure):
                run.side_effect = failure
                code, output = self.call_main()
                self.assertEqual(code, 1)
                self.assertIn("DESCONOCIDO", output)


@unittest.skipUnless(os.name == "posix" and shutil.which("sh") and shutil.which("python3"),
                     "requiere sh y python3 nativos de POSIX")
class LauncherTests(unittest.TestCase):
    def test_launcher_path_and_python_isolation(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory(prefix="camara espacios ") as tmp:
            tmp = Path(tmp)
            project = tmp / "proyecto con espacios"
            (project / "scripts").mkdir(parents=True)
            shutil.copy2(root / "scripts" / "check_camera.sh", project / "scripts")
            shutil.copytree(root / "src", project / "src", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
            foreign = tmp / "foreign"
            foreign.mkdir()
            marker = foreign / "marker"
            (foreign / "sitecustomize.py").write_text(f"open({str(marker)!r}, 'w').close()", encoding="utf-8")
            env = os.environ.copy()
            env["PYTHONPATH"] = str(foreign)
            result = subprocess.run(["sh", str(project / "scripts" / "check_camera.sh")],
                                    cwd=tmp, env=env, capture_output=True, text=True, timeout=20)
            self.assertIn("Inventario de cámara", result.stdout)
            self.assertFalse(marker.exists())
            self.assertFalse(list(project.rglob("__pycache__")))


if __name__ == "__main__":
    unittest.main()
