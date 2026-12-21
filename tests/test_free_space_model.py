from __future__ import annotations

import unittest

from robotica.camera_grabber import Frame
from robotica.free_space_model import FreeSpaceModel, predict_free_space


def frame(level: int) -> Frame:
    return Frame(8, 8, bytes((level, level, level)) * 64)


class FreeSpaceModelTests(unittest.TestCase):
    def test_without_model_is_inconclusive(self) -> None:
        self.assertEqual(predict_free_space(frame(80), None), (None, 0.0))

    def test_centroid_model_classifies_and_reports_confidence(self) -> None:
        model = FreeSpaceModel(free_mean=(1.0, 0.0), blocked_mean=(0.0, 1.0), bins=2)
        blocked, confidence = predict_free_space(frame(190), model)
        self.assertTrue(blocked)
        self.assertGreater(confidence, 0.5)

    def test_rejects_invalid_model(self) -> None:
        with self.assertRaises(ValueError):
            FreeSpaceModel(free_mean=(1.0,), blocked_mean=(2.0,), bins=1)
