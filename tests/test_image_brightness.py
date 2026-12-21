"""Pruebas de la medida de brillo (foto oscura → IMAGEN_OSCURA)."""
import tempfile
import unittest
from pathlib import Path

from robotica import image_brightness as ib

try:
    from PIL import Image
except ImportError:  # pragma: no cover - el CI instala Pillow
    Image = None


@unittest.skipIf(Image is None, "Pillow no disponible")
class BrightnessTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def photo(self, level, name="f.jpg"):
        path = self.dir / name
        Image.new("RGB", (320, 240), (level, level, level)).save(path, "JPEG")
        return path

    def test_dark_photo_is_dark_with_warning(self):
        check = ib.measure_brightness(self.photo(10))
        self.assertTrue(check.is_dark)
        self.assertAlmostEqual(check.mean, 10, delta=2)
        self.assertIn("POCA LUZ", check.warning())
        self.assertIn("IMAGEN_OSCURA", check.warning())

    def test_lit_photo_is_not_dark(self):
        check = ib.measure_brightness(self.photo(150))
        self.assertFalse(check.is_dark)
        self.assertIsNone(check.warning())

    def test_threshold_is_configurable(self):
        path = self.photo(60)
        self.assertFalse(ib.measure_brightness(path).is_dark)
        self.assertTrue(ib.measure_brightness(path, 80).is_dark)

    def test_threshold_zero_disables(self):
        self.assertIsNone(ib.measure_brightness(self.photo(0), 0))

    def test_unreadable_photo_gives_none(self):
        bad = self.dir / "roto.jpg"
        bad.write_bytes(b"\xff\xd8 no es una foto")
        self.assertIsNone(ib.measure_brightness(bad))
        self.assertIsNone(ib.measure_brightness(self.dir / "no-existe.jpg"))


class ThresholdTests(unittest.TestCase):
    def test_invalid_thresholds(self):
        for value in (-1, 129, float("nan"), True, "35"):
            with self.assertRaises(ValueError):
                ib.validate_threshold(value)
        self.assertEqual(ib.validate_threshold(0), 0.0)
        self.assertEqual(ib.validate_threshold(128), 128.0)


if __name__ == "__main__":
    unittest.main()
