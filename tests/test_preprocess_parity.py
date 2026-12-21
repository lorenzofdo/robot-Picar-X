"""Paridad de preprocesado entrenamiento <-> Pi (Pillow BILINEAR con antialias).

Necesitan numpy y Pillow (se omiten si faltan). Las partes que usan TensorFlow se
omiten si TensorFlow no está instalado (en la Pi y en CI no lo está).
"""
import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

HAS_IMAGING = all(importlib.util.find_spec(m) is not None for m in ("numpy", "PIL"))
HAS_TF = importlib.util.find_spec("tensorflow") is not None

from robotica import vision_model as vm  # noqa: E402
import train_mobilenet as tm  # noqa: E402  (no importa TensorFlow al cargarse)

if HAS_IMAGING:
    import numpy as np
    from PIL import Image


def checkerboard(path: Path, size=(640, 480)) -> None:
    """Tablero de 1 píxel: el redimensionado con y sin antialias da valores muy distintos."""
    width, height = size
    grid = (np.indices((height, width)).sum(axis=0) % 2) * 255
    rgb = np.stack([grid, 255 - grid, np.full_like(grid, 90)], axis=-1).astype(np.uint8)
    Image.fromarray(rgb, "RGB").save(path, quality=95)


@unittest.skipUnless(HAS_IMAGING, "requiere numpy y Pillow")
class SharedLoaderTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.photo = Path(tmp.name) / "foto.jpg"
        checkerboard(self.photo)

    def test_load_rgb_resized_is_pillow_bilinear_with_antialias(self):
        pixels = vm.load_rgb_resized(self.photo, vm.INPUT_SIZE, vm.INPUT_SIZE)
        self.assertEqual(pixels.shape, (vm.INPUT_SIZE, vm.INPUT_SIZE, 3))
        self.assertEqual(pixels.dtype, np.float32)
        with Image.open(self.photo) as image:
            expected = np.asarray(image.convert("RGB").resize((224, 224), Image.BILINEAR), dtype=np.float32)
        np.testing.assert_array_equal(pixels, expected)
        # con antialias el tablero se promedia hacia gris (~127): no quedan píxeles casi puros
        self.assertLess(float(np.abs(pixels[..., 0] - 127.5).mean()), 40.0)

    def test_pi_loader_uses_the_shared_function(self):
        spec = vm.InputSpec(224, 224, "float32")
        tensor = vm.default_image_loader(self.photo, spec)
        expected = vm.load_rgb_resized(self.photo, 224, 224) / vm.NORMALIZATION_SCALE + vm.NORMALIZATION_OFFSET
        np.testing.assert_allclose(tensor[0], expected, atol=1e-6)

    def test_quantized_pi_loader_matches_shared_function(self):
        spec = vm.InputSpec(224, 224, "uint8", scale=1 / 127.5, zero_point=127)
        tensor = vm.default_image_loader(self.photo, spec)
        self.assertEqual(tensor.dtype, np.uint8)
        real = vm.load_rgb_resized(self.photo, 224, 224) / 127.5 - 1
        expected = np.clip(np.rint(real / spec.scale) + 127, 0, 255)
        np.testing.assert_array_equal(tensor[0], expected.astype(np.uint8))

    def test_training_pixels_are_the_pi_pixels(self):
        np.testing.assert_array_equal(tm.pi_pixels(str(self.photo)), vm.load_rgb_resized(self.photo, 224, 224))
        np.testing.assert_array_equal(tm.pi_pixels(str(self.photo).encode()),
                                      vm.load_rgb_resized(self.photo, 224, 224))
        np.testing.assert_allclose(tm.pi_normalized(str(self.photo)),
                                   vm.load_rgb_resized(self.photo, 224, 224) / 127.5 - 1, atol=1e-6)

    def test_tflite_evaluation_feeds_exactly_the_pi_tensor(self):
        fed = []

        class FakeInterpreter:
            def allocate_tensors(self): pass
            def get_input_details(self):
                return [{"index": 0, "shape": [1, 224, 224, 3], "dtype": np.uint8,
                         "quantization": (1 / 127.5, 127)}]
            def get_output_details(self): return [{"index": 1}]
            def set_tensor(self, index, tensor): fed.append(tensor)
            def invoke(self): pass
            def get_tensor(self, index): return np.array([[10, 200]], dtype=np.uint8)

        metrics = tm.evaluate_tflite(Path("m.tflite"), [(self.photo, 1)], ["sin_residuo", "metal"],
                                     interpreter_factory=lambda path: FakeInterpreter())
        expected = vm.default_image_loader(self.photo, vm.InputSpec(224, 224, "uint8", 1 / 127.5, 127))
        np.testing.assert_array_equal(fed[0], expected)
        self.assertEqual(metrics["exactitud"], 1.0)

    def test_metadata_describes_the_shared_resize(self):
        self.assertIn("Pillow", tm.RESIZE_DESCRIPTION)
        self.assertIn("antialias", tm.RESIZE_DESCRIPTION)


@unittest.skipUnless(HAS_IMAGING and HAS_TF, "requiere TensorFlow (solo en el portátil de entrenamiento)")
class TensorflowParityTests(unittest.TestCase):
    def test_tf_pipeline_loads_the_pi_pixels(self):
        with tempfile.TemporaryDirectory() as tmp:
            photo = Path(tmp) / "foto.jpg"
            checkerboard(photo)
            image, label = tm.load_image(str(photo), 3)
            np.testing.assert_array_equal(image.numpy(), vm.load_rgb_resized(photo, 224, 224))
            self.assertEqual(int(label), 3)


if __name__ == "__main__":
    unittest.main()
