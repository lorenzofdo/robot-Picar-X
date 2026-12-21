"""Pruebas del CLI de inferencia con clasificador falso."""
import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path

from robotica import infer_image_cli as cli
from robotica.vision_model import ModelUnavailableError
from test_local_inference import make_jpeg


class FakeClassifier:
    model_sha256 = "f" * 64

    def __init__(self, scores):
        self.scores = scores
        self.calls = 0

    def classify(self, path):
        self.calls += 1
        return self.scores


class CliTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.image = Path(tmp.name) / "foto.jpg"
        make_jpeg(self.image)
        self.lines = []

    def call(self, argv, classifier=None, **kwargs):
        classifier = classifier or FakeClassifier({"ok": 0.9, "incidencia": 0.1})
        code = cli.main(argv, classifier_factory=lambda d: classifier, temperature_reader=lambda: 51.2,
                        out=self.lines.append, **kwargs)
        return code, classifier

    def test_percentile_nearest_rank(self):
        values = list(range(1, 21))
        self.assertEqual(cli.percentile(values, 0.95), 19)
        self.assertEqual(cli.percentile([5], 0.95), 5)
        with self.assertRaises(ValueError):
            cli.percentile([], 0.5)

    def test_json_output_with_warmup_and_repeats(self):
        code, classifier = self.call([str(self.image), "--json", "--repeticiones", "5", "--calentamiento", "2"])
        data = json.loads("\n".join(self.lines))
        self.assertEqual(code, 0)
        self.assertEqual(classifier.calls, 7)
        self.assertEqual(data["modelo_sha256"], "f" * 64)
        self.assertEqual(data["temperatura_soc_c"], 51.2)
        item = data["resultados"][0]
        self.assertEqual((item["decision"], item["repeticiones"]), ("OK", 5))
        self.assertLessEqual(item["latencia_ms"]["mediana"], item["latencia_ms"]["p95"])
        self.assertNotIn("_fallo", item)

    def test_text_output_reports_median_and_p95(self):
        code, _ = self.call([str(self.image), "--repeticiones", "3", "--calentamiento", "0"])
        text = "\n".join(self.lines)
        self.assertEqual(code, 0)
        self.assertIn("mediana", text)
        self.assertIn("p95", text)
        self.assertIn("51.2", text)

    def test_waste_category_is_reported_and_exit_zero(self):
        code, _ = self.call([str(self.image), "--repeticiones", "1", "--calentamiento", "0", "--json"],
                            FakeClassifier({"sin_residuo": 0.05, "metal": 0.95}))
        item = json.loads("\n".join(self.lines))["resultados"][0]
        self.assertEqual(code, 0)
        self.assertEqual((item["decision"], item["motivo"], item["categoria"], item["puede_dar_ok"]),
                         ("INCIDENCIA", "WASTE_DETECTED", "metal", True))

    def test_low_confidence_is_reported_and_exit_zero(self):
        code, _ = self.call([str(self.image), "--repeticiones", "1", "--calentamiento", "0", "--json"],
                            FakeClassifier({"ok": 0.5, "incidencia": 0.5}))
        item = json.loads("\n".join(self.lines))["resultados"][0]
        self.assertEqual((item["decision"], item["motivo"]), ("INCIDENCIA", "LOW_CONFIDENCE"))
        self.assertEqual(code, 0)

    def test_invalid_image_gives_nonzero_exit(self):
        bad = self.image.with_name("x.jpg")
        bad.write_bytes(b"nada")
        code, _ = self.call([str(bad), "--repeticiones", "1", "--calentamiento", "0", "--json"])
        self.assertEqual(code, 1)
        self.assertEqual(json.loads("\n".join(self.lines))["resultados"][0]["motivo"], "IMAGE_INVALID")

    def test_missing_model_is_incidencia(self):
        def factory(directory):
            raise ModelUnavailableError("no hay")
        code = cli.main([str(self.image)], classifier_factory=factory, out=self.lines.append)
        self.assertEqual(code, 1)
        self.assertIn("MODEL_MISSING", self.lines[0])

    def test_capture_option_uses_capturer(self):
        def capturer(destination, width, height):
            make_jpeg(destination)
        code, classifier = self.call(["--capturar", "--repeticiones", "1", "--calentamiento", "0"],
                                     capturer=capturer)
        self.assertEqual((code, classifier.calls), (0, 1))

    def test_requires_images_or_capture(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            self.call([])


if __name__ == "__main__":
    unittest.main()
