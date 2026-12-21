from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from robotica.grabador_sesion import SessionRecorder, read_records


class SessionRecorderTests(unittest.TestCase):
    def test_writes_compressed_records_and_rotates_before_exceeding_limit(self):
        with TemporaryDirectory() as directory:
            recorder = SessionRecorder(Path(directory), max_bytes=120, rotations=2)
            recorder.record({"distance": 20, "thumbnail": b"no"}, {"action": "PARAR"})
            recorder.record({"distance": 21}, {"action": "AVANZAR"})
            records = read_records(Path(directory))
            self.assertEqual(len(records), 2)
            self.assertNotIn("thumbnail", records[0]["inputs"])


class SessionRecorderFailureTests(unittest.TestCase):
    def test_os_error_disables_recording_without_raising(self):
        from unittest import mock
        with TemporaryDirectory() as directory:
            recorder = SessionRecorder(Path(directory))
            with mock.patch.object(Path, "mkdir", side_effect=OSError("disco lleno")):
                with self.assertLogs("robotica.grabador_sesion", level="WARNING"):
                    recorder.record({"a": 1}, {"b": 2})
            self.assertTrue(recorder.disabled)
            recorder.record({"a": 1}, {"b": 2})
            self.assertEqual(read_records(Path(directory)), [])

    def test_unwritable_path_does_not_raise(self):
        with TemporaryDirectory() as directory:
            blocker = Path(directory) / "archivo"
            blocker.write_text("x", encoding="utf-8")
            recorder = SessionRecorder(blocker / "sub")
            recorder.record({"a": 1}, {"b": 2})
            self.assertTrue(recorder.disabled)
