"""Pruebas de la captura de dataset con un capturador falso (sin cámara)."""
import contextlib
import io
import subprocess
import tempfile
import unittest
from datetime import datetime
from pathlib import Path

from robotica import dataset_capture as dc
from robotica.camera_validation import CameraImageCheck


class DatasetCaptureTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / "dataset"
        self.calls = []
        self.sleeps = []

    def capturer(self, destination, width, height):
        self.calls.append((destination, width, height))
        destination.write_bytes(b"jpg")

    def run_capture(self, label="plastico", count=3, **kwargs):
        kwargs.setdefault("group", "botella-01")
        return dc.capture_dataset(label, count, dataset_dir=self.root, capturer=self.capturer,
                                  sleep=self.sleeps.append, now=lambda: datetime(2026, 11, 18, 9, 5, 7),
                                  report=lambda m: None, **kwargs)

    def test_names_folders_and_pauses(self):
        paths = self.run_capture("Carton_Papel", 3, pause_s=2.5, resolution=(640, 480))
        self.assertEqual([p.name for p in paths],
                         [f"carton_papel_botella-01_20261118T090507_00{i}.jpg" for i in (1, 2, 3)])
        self.assertTrue(all(p.parent == self.root / "carton_papel" for p in paths))
        self.assertEqual(self.sleeps, [2.5, 2.5])
        self.assertEqual(self.calls[0][1:], (640, 480))

    def test_invalid_class_rejected_and_nothing_created(self):
        with self.assertRaises(ValueError):
            self.run_capture("persona")
        with self.assertRaises(ValueError):
            self.run_capture("../metal")
        self.assertFalse(self.root.exists())

    def test_classes_are_the_project_ones(self):
        self.assertEqual(dc.ALLOWED_CLASSES[0], "sin_residuo")
        self.assertEqual(len(dc.ALLOWED_CLASSES), 8)
        self.assertNotIn("ok", dc.ALLOWED_CLASSES)

    def test_invalid_group_rejected(self):
        for group in ("", "Mesa Grande", "a_b", "x" * 33, "../x"):
            with self.assertRaises(ValueError):
                self.run_capture(group=group)
        self.assertFalse(self.root.exists())

    def test_invalid_counts_and_pause(self):
        for kwargs in ({"count": 0}, {"count": dc.MAX_PHOTOS + 1}, {"pause_s": -1}, {"pause_s": 1000}):
            with self.assertRaises(ValueError):
                self.run_capture(**kwargs)

    def test_cli_rejects_bad_class_with_code_2(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = dc.main(["--clase", "gato", "--grupo", "g1", "--dataset", str(self.root)], capturer=self.capturer)
        self.assertEqual(code, 2)
        self.assertIn("personas", out.getvalue())  # el aviso se muestra siempre

    def test_cli_ok_and_capture_error(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = dc.main(["--clase", "metal", "--grupo", "lata-2", "--n", "2", "--pausa", "0", "--dataset", str(self.root)],
                           capturer=self.capturer, sleep=self.sleeps.append)
        self.assertEqual(code, 0)
        self.assertEqual(len(list((self.root / "metal").glob("*.jpg"))), 2)

        def failing(destination, w, h):
            raise dc.CaptureError("sin cámara")
        with contextlib.redirect_stdout(io.StringIO()):
            code = dc.main(["--clase", "metal", "--grupo", "lata-2", "--n", "1", "--dataset", str(self.root)], capturer=failing)
        self.assertEqual(code, 1)

    def test_cli_requires_group(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as raised:
            dc.main(["--clase", "metal", "--dataset", str(self.root)], capturer=self.capturer)
        self.assertEqual(raised.exception.code, 2)

    def test_parse_resolution(self):
        self.assertEqual(dc.parse_resolution("640x480"), (640, 480))
        for bad in ("640", "0x10", "axb"):
            with self.assertRaises(Exception):
                dc.parse_resolution(bad)


class CaptureJpegTests(unittest.TestCase):
    def test_uses_rpicam_with_size_and_validates(self):
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "a.jpg"
            seen = {}

            def runner(args, **kwargs):
                seen["args"] = args
                Path(args[-1]).write_bytes(b"datos")
                return subprocess.CompletedProcess(args, 0)

            dc.capture_jpeg(destination, 640, 480, runner=runner,
                            validator=lambda p: CameraImageCheck(True, "ok"))
            self.assertIn("--width", seen["args"])
            self.assertEqual(seen["args"][seen["args"].index("--height") + 1], "480")
            self.assertEqual(destination.read_bytes(), b"datos")

    def test_failures_raise_capture_error_and_create_nothing(self):
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "a.jpg"
            with self.assertRaises(dc.CaptureError):
                dc.capture_jpeg(destination, 1, 1, runner=lambda a, **k: subprocess.CompletedProcess(a, 1),
                                validator=lambda p: CameraImageCheck(True, "ok"))

            def writes(args, **kwargs):
                Path(args[-1]).write_bytes(b"x")
                return subprocess.CompletedProcess(args, 0)
            with self.assertRaises(dc.CaptureError):
                dc.capture_jpeg(destination, 1, 1, runner=writes,
                                validator=lambda p: CameraImageCheck(False, "mala"))

            def timeout(args, **kwargs):
                raise subprocess.TimeoutExpired(args, 1)
            with self.assertRaises(dc.CaptureError):
                dc.capture_jpeg(destination, 1, 1, runner=timeout)
            self.assertFalse(destination.exists())


if __name__ == "__main__":
    unittest.main()
