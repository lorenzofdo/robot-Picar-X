"""Pruebas de PersistentCamera (sin picamera2) y FakeGrabber."""
import sys
import unittest

from robotica.camera_grabber import FakeGrabber, Frame, PersistentCamera


class FakeArray:
    def __init__(self, data):
        self._data = data

    def tobytes(self):
        return self._data


class FakeCamera:
    def __init__(self, arrays):
        self.arrays = list(arrays)
        self.stopped = self.closed = 0

    def capture_array(self):
        item = self.arrays.pop(0)
        if isinstance(item, Exception):
            raise item
        return FakeArray(item)

    def stop(self):
        self.stopped += 1

    def close(self):
        self.closed += 1


class FrameTests(unittest.TestCase):
    def test_valid_and_frozen(self):
        frame = Frame(2, 1, bytes(6), 1.0)
        with self.assertRaises(Exception):
            frame.width = 3  # type: ignore[misc]

    def test_invalid_size_or_length(self):
        for args in ((0, 1, b""), (2, 1, bytes(5)), (-1, 1, b"")):
            with self.subTest(args=args), self.assertRaises(ValueError):
                Frame(*args)


class PersistentCameraTests(unittest.TestCase):
    def make(self, cameras):
        created = []

        def factory(size):
            cam = cameras.pop(0)
            if isinstance(cam, Exception):
                raise cam
            created.append((size, cam))
            return cam

        return PersistentCamera((2, 2), factory, clock=lambda: 7.0), created

    def test_does_not_import_picamera2_on_construction(self):
        PersistentCamera()
        self.assertNotIn("picamera2", sys.modules)

    def test_grab_returns_frame_and_opens_lazily(self):
        cam = FakeCamera([bytes(12)])
        grabber, created = self.make([cam])
        self.assertFalse(grabber.is_open)
        frame = grabber.grab()
        self.assertEqual((frame.width, frame.height, len(frame.rgb), frame.captured_at), (2, 2, 12, 7.0))
        self.assertEqual(created[0][0], (2, 2))
        self.assertTrue(grabber.is_open)

    def test_four_channel_arrays_drop_padding(self):
        data = bytes([1, 2, 3, 0] * 4)
        grabber, _ = self.make([FakeCamera([data])])
        self.assertEqual(grabber.grab().rgb, bytes([1, 2, 3] * 4))

    def test_reuses_camera_between_grabs(self):
        cam = FakeCamera([bytes(12), bytes(12)])
        grabber, created = self.make([cam])
        grabber.grab()
        grabber.grab()
        self.assertEqual(len(created), 1)

    def test_factory_failure_returns_none_and_never_raises(self):
        grabber, _ = self.make([RuntimeError("sin camara")])
        with self.assertLogs("robotica.camera_grabber", "ERROR"):
            self.assertIsNone(grabber.grab())
        self.assertFalse(grabber.is_open)

    def test_capture_failure_discards_camera_and_recovers(self):
        bad, good = FakeCamera([OSError("timeout")]), FakeCamera([bytes(12)])
        grabber, _ = self.make([bad, good])
        with self.assertLogs("robotica.camera_grabber", "ERROR"):
            self.assertIsNone(grabber.grab())
        self.assertEqual((bad.stopped, bad.closed), (1, 1))
        self.assertIsNotNone(grabber.grab())

    def test_wrong_size_array_returns_none(self):
        grabber, _ = self.make([FakeCamera([bytes(5)])])
        with self.assertLogs("robotica.camera_grabber", "ERROR"):
            self.assertIsNone(grabber.grab())

    def test_close_releases_and_is_idempotent_then_reopens(self):
        first, second = FakeCamera([bytes(12)]), FakeCamera([bytes(12)])
        grabber, created = self.make([first, second])
        grabber.grab()
        grabber.close()
        grabber.close()
        self.assertEqual((first.stopped, first.closed), (1, 1))
        self.assertFalse(grabber.is_open)
        grabber.grab()
        self.assertEqual(len(created), 2)

    def test_close_swallows_camera_errors(self):
        cam = FakeCamera([bytes(12)])

        def boom():
            raise RuntimeError("x")

        cam.stop = boom
        grabber, _ = self.make([cam])
        grabber.grab()
        with self.assertLogs("robotica.camera_grabber", "WARNING"):
            grabber.close()
        self.assertEqual(cam.closed, 1)

    def test_default_factory_without_picamera2_returns_none(self):
        try:
            import picamera2  # noqa: F401
        except ImportError:
            pass
        else:
            self.skipTest("picamera2 presente")
        with self.assertLogs("robotica.camera_grabber", "ERROR"):
            self.assertIsNone(PersistentCamera().grab())


class FakeGrabberTests(unittest.TestCase):
    def test_script_and_repeat_last(self):
        frame = Frame(1, 1, bytes(3))
        fake = FakeGrabber([frame, None])
        self.assertIs(fake.grab(), frame)
        self.assertIsNone(fake.grab())
        self.assertIsNone(fake.grab())
        self.assertEqual(fake.grab_calls, 3)

    def test_raises_scripted_exception_and_counts_close(self):
        fake = FakeGrabber([RuntimeError("x")])
        with self.assertRaises(RuntimeError):
            fake.grab()
        fake.close()
        self.assertEqual(fake.close_calls, 1)

    def test_empty_script_returns_none(self):
        self.assertIsNone(FakeGrabber().grab())


if __name__ == "__main__":
    unittest.main()
