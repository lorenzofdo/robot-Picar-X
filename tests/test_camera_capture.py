"""Pruebas del control de captura con respuestas controladas, sin cámara."""
import contextlib
import io
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from robotica import camera_capture
from robotica.camera_validation import CameraImageCheck


class CaptureTests(unittest.TestCase):
    def call(self, path):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = camera_capture.main([str(path)])
        return code, output.getvalue()

    @patch("robotica.camera_capture.validate_camera_image")
    @patch("robotica.camera_capture.subprocess.run")
    def test_capture_uses_temp_and_creates_new_file(self, run, validate):
        def fake(args, **kwargs):
            self.assertEqual(args[:5], ["rpicam-still", "--nopreview", "--timeout", "1000", "--output"])
            self.assertEqual(kwargs["timeout"], 15)
            Path(args[-1]).write_bytes(b"imagen de prueba")
            return subprocess.CompletedProcess(args, 0)
        run.side_effect = fake
        validate.return_value = CameraImageCheck(True, "ok", 16, 640, 480)
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "imagen.jpg"
            code, out = self.call(destination)
            self.assertEqual(code, 0)
            self.assertEqual(destination.read_bytes(), b"imagen de prueba")
            self.assertIn("no acredita", out)
            validate.assert_called_once()

    @patch("robotica.camera_capture.validate_camera_image")
    @patch("robotica.camera_capture.subprocess.run")
    def test_structurally_invalid_generated_image_is_not_preserved(self, run, validate):
        def fake(args, **kwargs):
            Path(args[-1]).write_bytes(b"imagen truncada")
            return subprocess.CompletedProcess(args, 0)

        run.side_effect = fake
        validate.return_value = CameraImageCheck(False, "JPEG truncado", 16)
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "imagen.jpg"

            code, output = self.call(destination)

            self.assertEqual(code, 1)
            self.assertIn("DESCONOCIDO", output)
            self.assertFalse(destination.exists())
            validate.assert_called_once()

    @patch("robotica.camera_capture.subprocess.run")
    def test_existing_destination_is_never_overwritten(self, run):
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "imagen.jpg"
            destination.write_bytes(b"previo")
            code, _ = self.call(destination)
            self.assertEqual(code, 1)
            self.assertEqual(destination.read_bytes(), b"previo")
            run.assert_not_called()

    @patch("robotica.camera_capture.subprocess.run")
    def test_failure_and_timeout_do_not_create_image(self, run):
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "imagen.jpg"
            for value in (subprocess.CompletedProcess([], 1), subprocess.TimeoutExpired("rpicam-still", 15)):
                if isinstance(value, Exception):
                    run.side_effect = value
                else:
                    run.return_value = value
                code, output = self.call(destination)
                self.assertEqual(code, 1)
                self.assertIn("DESCONOCIDO", output)
                self.assertFalse(destination.exists())

    @patch("robotica.camera_capture.subprocess.run")
    def test_missing_or_empty_image_is_unknown(self, run):
        run.return_value = subprocess.CompletedProcess([], 0)
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "imagen.jpg"
            self.assertEqual(self.call(destination)[0], 1)
            self.assertFalse(destination.exists())

    @patch("robotica.camera_capture.validate_camera_image")
    @patch("robotica.camera_capture.shutil.copyfileobj", side_effect=OSError("disco lleno"))
    @patch("robotica.camera_capture.subprocess.run")
    def test_copy_failure_removes_its_partial_destination(self, run, copyfileobj, validate):
        def fake(args, **kwargs):
            Path(args[-1]).write_bytes(b"imagen de prueba")
            return subprocess.CompletedProcess(args, 0)

        run.side_effect = fake
        validate.return_value = CameraImageCheck(True, "ok", 16, 640, 480)
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "imagen.jpg"
            code, output = self.call(destination)
            self.assertEqual(code, 1)
            self.assertIn("DESCONOCIDO", output)
            self.assertFalse(destination.exists())
            copyfileobj.assert_called_once()
            validate.assert_called_once()
