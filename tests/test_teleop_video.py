"""Pruebas de FrameHub, SyntheticGrabber y el codificador de respaldo (sin PIL, sin cámara)."""

import unittest

from robotica.camera_grabber import FakeGrabber, Frame
from robotica.teleop_video import FrameHub, SyntheticGrabber, mosaic_encode


def _frame(value: int = 10) -> Frame:
    return Frame(16, 8, bytes([value]) * (16 * 8 * 3))


def _fake_encoder(frame: Frame, quality: int) -> bytes:
    return b"JPG" + bytes([frame.rgb[0], quality])


class FrameHubTests(unittest.TestCase):
    def test_latest_is_none_before_any_frame(self) -> None:
        hub = FrameHub(FakeGrabber([_frame()]), encoder=_fake_encoder)
        self.assertIsNone(hub.latest())
        self.assertIsNone(hub.failure())

    def test_step_publishes_increasing_sequence_and_quality(self) -> None:
        hub = FrameHub(FakeGrabber([_frame(1), _frame(2)]), encoder=_fake_encoder, quality=70)
        self.assertTrue(hub.step())
        self.assertEqual(hub.latest(), (1, b"JPG\x01\x46"))
        self.assertTrue(hub.step())
        self.assertEqual(hub.latest(), (2, b"JPG\x02\x46"))

    def test_failure_is_reported_after_consecutive_misses_and_recovers(self) -> None:
        hub = FrameHub(FakeGrabber([None, None, _frame()]), encoder=_fake_encoder, max_failures=2)
        self.assertFalse(hub.step())
        self.assertIsNone(hub.failure())
        self.assertFalse(hub.step())
        self.assertEqual(hub.failure(), "CAMARA_SIN_IMAGEN")
        self.assertTrue(hub.step())
        self.assertIsNone(hub.failure())

    def test_grabber_and_encoder_exceptions_never_propagate(self) -> None:
        hub = FrameHub(FakeGrabber([RuntimeError("x")]), encoder=_fake_encoder, max_failures=1)
        self.assertFalse(hub.step())
        self.assertEqual(hub.failure(), "CAMARA_SIN_IMAGEN")

        def boom(frame: Frame, quality: int) -> bytes:
            raise ValueError("no")

        hub = FrameHub(FakeGrabber([_frame()]), encoder=boom, max_failures=1)
        self.assertFalse(hub.step())
        self.assertEqual(hub.failure(), "CODIFICADOR_FALLA")
        self.assertIsNone(hub.latest())

    def test_thread_produces_frames_and_close_closes_grabber(self) -> None:
        grabber = FakeGrabber([_frame()])
        hub = FrameHub(grabber, encoder=_fake_encoder, max_fps=30)
        hub.start()
        for _ in range(100):
            if hub.latest() is not None:
                break
            hub._stop.wait(0.02)
        hub.close()
        self.assertIsNotNone(hub.latest())
        self.assertEqual(grabber.close_calls, 1)

    def test_invalid_fps_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            FrameHub(FakeGrabber(), max_fps=0)


class SyntheticTests(unittest.TestCase):
    def test_frames_are_valid_and_move(self) -> None:
        grabber = SyntheticGrabber(64, 48)
        first, second = grabber.grab(), grabber.grab()
        self.assertEqual((first.width, first.height), (64, 48))
        self.assertNotEqual(first.rgb, second.rgb)
        grabber.close()
        self.assertIsNone(grabber.grab())

    def test_mosaic_encode_is_a_jpeg_with_expected_size(self) -> None:
        data = mosaic_encode(SyntheticGrabber(64, 48).grab(), 70)
        self.assertEqual(data[:2], b"\xff\xd8")
        self.assertEqual(data[-2:], b"\xff\xd9")
        self.assertIn(b"\xff\xc0\x00\x11\x08\x00\x30\x00\x40", data)  # SOF0 48x64
        self.assertLess(len(data), 2000)

    def test_mosaic_stuffs_ff_bytes(self) -> None:
        body = mosaic_encode(Frame(8, 8, b"\xff" * 192))
        scan = body[body.index(b"\xff\xda") + 14:-2]
        for index, byte in enumerate(scan[:-1]):
            if byte == 0xFF:
                self.assertEqual(scan[index + 1], 0)


if __name__ == "__main__":
    unittest.main()
