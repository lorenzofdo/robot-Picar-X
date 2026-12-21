"""Pruebas del clasificador .tflite con dobles: no requieren numpy, Pillow ni ai_edge_litert."""
import hashlib
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robotica import vision_model
from robotica.vision_model import (
    InputSpec, ModelDependencyError, ModelLabelsError, ModelUnavailableError,
    TfliteImageClassifier, dequantize_value, model_fingerprint, quantize_value,
)

SRC = Path(__file__).resolve().parents[1] / "src"


class FakeInterpreter:
    def __init__(self, in_dtype="float32", in_quant=(0.0, 0), out_dtype="float32", out_quant=(0.0, 0),
                 output=(0.9, 0.1), classes=2):
        self.input = {"index": 0, "shape": [1, 224, 224, 3], "dtype": in_dtype, "quantization": in_quant}
        self.output = {"index": 1, "shape": [1, classes], "dtype": out_dtype, "quantization": out_quant}
        self.raw = [list(output)]
        self.fed = None
        self.invocations = 0

    def allocate_tensors(self): pass
    def get_input_details(self): return [self.input]
    def get_output_details(self): return [self.output]
    def set_tensor(self, index, tensor): self.fed = (index, tensor)
    def invoke(self): self.invocations += 1
    def get_tensor(self, index): return self.raw


class ClassifierCase(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.model = Path(self.tmp.name) / "model.tflite"
        self.model.write_bytes(b"modelo falso")
        self.labels = Path(self.tmp.name) / "labels.txt"
        self.labels.write_text("ok\nincidencia\n", encoding="utf-8")
        self.specs = []

    def build(self, interpreter, **kwargs):
        def loader(path, spec):
            self.specs.append(spec)
            return ("tensor", str(path))
        return TfliteImageClassifier(self.model, self.labels, interpreter_factory=lambda p, n: interpreter,
                                     image_loader=loader, **kwargs)


class TfliteClassifierTests(ClassifierCase):
    def test_float32_returns_scores_by_label(self):
        interpreter = FakeInterpreter()
        classifier = self.build(interpreter)
        scores = classifier.classify("foto.jpg")
        self.assertEqual(scores, {"ok": 0.9, "incidencia": 0.1})
        self.assertEqual(self.specs[0], InputSpec(224, 224, "float32", 0.0, 0))
        self.assertEqual(interpreter.fed, (0, ("tensor", "foto.jpg")))
        self.assertEqual(interpreter.invocations, 1)

    def test_uint8_quantized_input_and_output(self):
        interpreter = FakeInterpreter("uint8", (0.0078125, 128), "uint8", (1 / 256, 0), output=(200, 56))
        classifier = self.build(interpreter)
        scores = classifier.classify("foto.jpg")
        self.assertEqual(self.specs[0], InputSpec(224, 224, "uint8", 0.0078125, 128))
        self.assertAlmostEqual(scores["ok"], 0.78125)
        self.assertAlmostEqual(scores["incidencia"], 0.21875)

    def test_numpy_style_dtype_names_are_accepted(self):
        class Dtype:
            name = "float32"
        classifier = self.build(FakeInterpreter(in_dtype=Dtype()))
        self.assertEqual(classifier.input_spec.dtype, "float32")

    def test_quantize_and_dequantize_helpers(self):
        self.assertEqual(quantize_value(0.0, 0.0078125, 128, "uint8"), 128)
        self.assertEqual(quantize_value(1.0, 0.0078125, 128, "uint8"), 255)  # satura
        self.assertEqual(quantize_value(-1.0, 0.0078125, -1, "int8"), -128)
        self.assertEqual(dequantize_value(255, 1 / 256, 0), 255 / 256)
        with self.assertRaises(ValueError):
            quantize_value(0.5, 0.0, 0, "uint8")

    def test_labels_must_match_model_classes(self):
        with self.assertRaises(ModelLabelsError):
            self.build(FakeInterpreter(output=(0.2, 0.3, 0.5), classes=3))

    def test_duplicate_or_short_labels_rejected(self):
        self.labels.write_text("ok\nOK\n", encoding="utf-8")
        with self.assertRaises(ModelLabelsError):
            self.build(FakeInterpreter())
        self.labels.write_text("ok\n", encoding="utf-8")
        with self.assertRaises(ModelLabelsError):
            self.build(FakeInterpreter())

    def test_wrong_output_length_at_runtime(self):
        classifier = self.build(FakeInterpreter(output=(1.0,)))
        with self.assertRaises(ModelLabelsError):
            classifier.classify("foto.jpg")

    def test_non_finite_output_rejected(self):
        classifier = self.build(FakeInterpreter(output=(float("nan"), 0.1)))
        with self.assertRaises(ValueError):
            classifier.classify("foto.jpg")

    def test_unsupported_input_shape_rejected(self):
        interpreter = FakeInterpreter()
        interpreter.input["shape"] = [1, 224, 224, 1]
        with self.assertRaises(ModelUnavailableError):
            self.build(interpreter)

    def test_missing_model_file(self):
        self.model.unlink()
        with self.assertRaises(ModelUnavailableError):
            self.build(FakeInterpreter())

    def test_interpreter_failure_is_wrapped(self):
        def broken(path, threads):
            raise RuntimeError("archivo corrupto")
        with self.assertRaises(ModelUnavailableError):
            TfliteImageClassifier(self.model, self.labels, interpreter_factory=broken)

    def test_exposes_model_sha256(self):
        classifier = self.build(FakeInterpreter())
        self.assertEqual(classifier.model_sha256, hashlib.sha256(b"modelo falso").hexdigest())

    def test_invalid_thread_count(self):
        with self.assertRaises(ValueError):
            self.build(FakeInterpreter(), num_threads=0)


class FingerprintAndImportTests(unittest.TestCase):
    def test_fingerprint_matches_sha256(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "m.tflite"
            data = b"abc" * 1_000_000  # más de un bloque de lectura
            path.write_bytes(data)
            self.assertEqual(model_fingerprint(path), hashlib.sha256(data).hexdigest())

    def test_import_is_lazy(self):
        code = ("import sys; import robotica.vision_model, robotica.local_inference, robotica.infer_image_cli; "
                "bad=[m for m in ('ai_edge_litert','numpy','PIL') if m in sys.modules]; "
                "sys.exit(1 if bad else 0)")
        env = {**os.environ, "PYTHONPATH": str(SRC)}
        result = subprocess.run([sys.executable, "-B", "-c", code], env=env, capture_output=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stderr.decode(errors="replace"))

    def test_missing_litert_gives_clear_error(self):
        with patch.dict(sys.modules, {"ai_edge_litert": None, "ai_edge_litert.interpreter": None}):
            with self.assertRaises(ModelDependencyError) as caught:
                vision_model._default_interpreter_factory("m.tflite", 1)
        self.assertIn("ai_edge_litert", str(caught.exception))


if __name__ == "__main__":
    unittest.main()
