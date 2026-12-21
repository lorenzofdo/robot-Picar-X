"""Coherencia modelo / labels.txt / metadata.json con archivos falsos diminutos.

No requieren numpy, Pillow ni ai_edge_litert: el intérprete es un doble.
"""
import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from robotica import local_inference as li
from robotica.vision_model import (
    METADATA_FILENAME,
    ModelIntegrityError,
    ModelLabelsError,
    TfliteImageClassifier,
    verify_model_metadata,
)
from test_local_inference import Fake, make_jpeg
from test_vision_model import FakeInterpreter

MODEL_BYTES = b"modelo int8 falso"
INT8_SHA = hashlib.sha256(MODEL_BYTES).hexdigest()
FLOAT_SHA = hashlib.sha256(b"otro modelo float32").hexdigest()
CLASSES = ["sin_residuo", "carton_papel", "plastico", "metal"]


def metadata(classes=CLASSES, files=None) -> dict:
    """Estructura real que escribe tools/train_mobilenet.py (claves ``clases`` y ``archivos``)."""
    if files is None:
        files = {"model.tflite": {"tipo": "float32", "sha256": FLOAT_SHA, "bytes": 19},
                 "model_int8.tflite": {"tipo": "uint8 cuantizado", "sha256": INT8_SHA, "bytes": len(MODEL_BYTES)}}
    return {"clases": list(classes), "archivos": files, "normalizacion": "x / 127.5 - 1"}


class ModelDirCase(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.model = self.dir / "model.tflite"
        self.model.write_bytes(MODEL_BYTES)  # model_int8.tflite renombrado a model.tflite (mismos bytes)
        self.labels = self.dir / "labels.txt"
        self.labels.write_text("\n".join(CLASSES) + "\n", encoding="utf-8")

    def write_metadata(self, data) -> None:
        text = data if isinstance(data, str) else json.dumps(data)
        (self.dir / METADATA_FILENAME).write_text(text, encoding="utf-8")


class VerifyMetadataTests(ModelDirCase):
    def test_missing_metadata_is_only_a_warning(self):
        with self.assertLogs("robotica.vision_model", level="WARNING") as logs:
            check = verify_model_metadata(self.model, CLASSES)
        self.assertEqual(check.status, "sin_metadatos")
        self.assertFalse(check.verified)
        self.assertIn("metadata.json", logs.output[0])

    def test_renamed_int8_model_matches_its_entry(self):
        self.write_metadata(metadata())
        check = verify_model_metadata(self.model, CLASSES)
        self.assertTrue(check.verified)
        self.assertEqual(check.matched_file, "model_int8.tflite")

    def test_float_model_matches_its_entry(self):
        self.model.write_bytes(b"otro modelo float32")
        self.write_metadata(metadata())
        self.assertEqual(verify_model_metadata(self.model, CLASSES).matched_file, "model.tflite")

    def test_hash_mismatch_is_a_hard_error(self):
        self.model.write_bytes(b"modelo de OTRO entrenamiento")
        self.write_metadata(metadata())
        with self.assertRaises(ModelIntegrityError) as caught:
            verify_model_metadata(self.model, CLASSES)
        self.assertIn("SHA-256", str(caught.exception))

    def test_precomputed_sha_is_used(self):
        self.write_metadata(metadata())
        with self.assertRaises(ModelIntegrityError):
            verify_model_metadata(self.model, CLASSES, model_sha256="0" * 64)

    def test_labels_in_other_order_are_rejected(self):
        self.write_metadata(metadata())
        swapped = [CLASSES[1], CLASSES[0], *CLASSES[2:]]
        with self.assertRaises(ModelLabelsError) as caught:
            verify_model_metadata(self.model, swapped)
        self.assertIn("orden", str(caught.exception))

    def test_labels_with_missing_class_are_rejected(self):
        self.write_metadata(metadata())
        with self.assertRaises(ModelLabelsError):
            verify_model_metadata(self.model, CLASSES[:3])

    def test_unreadable_or_malformed_metadata_is_a_hard_error(self):
        for bad in ("{no es json", "[1, 2]", json.dumps({"clases": "metal", "archivos": {}}),
                    json.dumps({"clases": CLASSES, "archivos": []})):
            with self.subTest(contenido=bad):
                self.write_metadata(bad)
                with self.assertRaises(ModelIntegrityError):
                    verify_model_metadata(self.model, CLASSES)

    def test_metadata_without_hashes_only_warns(self):
        self.write_metadata({"clases": CLASSES})
        with self.assertLogs("robotica.vision_model", level="WARNING"):
            check = verify_model_metadata(self.model, CLASSES)
        self.assertEqual(check.status, "sin_huella")
        self.assertFalse(check.verified)

    def test_metadata_without_classes_still_checks_hash(self):
        self.write_metadata({"archivos": metadata()["archivos"]})
        self.assertTrue(verify_model_metadata(self.model, CLASSES).verified)
        self.model.write_bytes(b"cambiado")
        with self.assertRaises(ModelIntegrityError):
            verify_model_metadata(self.model, CLASSES)


class ClassifierVerifiesMetadataTests(ModelDirCase):
    def build(self):
        return TfliteImageClassifier(self.model, self.labels,
                                     interpreter_factory=lambda p, n: FakeInterpreter(classes=len(CLASSES)),
                                     image_loader=lambda path, spec: "tensor")

    def test_matching_metadata_loads_and_reports_check(self):
        self.write_metadata(metadata())
        classifier = self.build()
        self.assertEqual(classifier.metadata_check.matched_file, "model_int8.tflite")

    def test_hash_mismatch_blocks_loading(self):
        self.write_metadata(metadata(files={"model.tflite": {"sha256": FLOAT_SHA}}))
        with self.assertRaises(ModelIntegrityError):
            self.build()

    def test_labels_order_mismatch_blocks_loading(self):
        self.write_metadata(metadata(classes=list(reversed(CLASSES))))
        with self.assertRaises(ModelLabelsError):
            self.build()


class ClassifyPhotoMetadataTests(ModelDirCase):
    """Un modelo o labels.txt que no corresponden nunca pueden dar un OK falso."""

    def setUp(self):
        super().setUp()
        li.clear_classifier_cache()
        self.addCleanup(li.clear_classifier_cache)
        self.image = self.dir / "foto.jpg"
        make_jpeg(self.image)
        self.confident_ok = {"sin_residuo": 0.97, "carton_papel": 0.01, "plastico": 0.01, "metal": 0.01}

    def classify(self):
        return li.classify_photo(self.dir, self.image, classifier_factory=lambda m, l: Fake(self.confident_ok),
                                 dark_threshold=0)

    def test_hash_mismatch_is_incidencia_even_with_confident_ok(self):
        self.write_metadata(metadata(files={"model.tflite": {"sha256": FLOAT_SHA}}))
        result = self.classify()
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "MODEL_HASH_MISMATCH"))
        self.assertEqual(result.confidence, 0.0)
        self.assertIn("SHA-256", result.description)

    def test_labels_order_mismatch_is_labels_invalid(self):
        self.write_metadata(metadata(classes=[CLASSES[1], CLASSES[0], *CLASSES[2:]]))
        result = self.classify()
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "LABELS_INVALID"))

    def test_malformed_metadata_is_incidencia(self):
        self.write_metadata("{roto")
        result = self.classify()
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "MODEL_HASH_MISMATCH"))

    def test_matching_metadata_keeps_the_normal_decision(self):
        self.write_metadata(metadata())
        self.assertEqual(self.classify().decision, "OK")

    def test_missing_metadata_keeps_working_for_model_v1(self):
        with self.assertLogs("robotica.vision_model", level="WARNING"):
            self.assertEqual(self.classify().decision, "OK")

    def test_cache_notices_a_new_labels_or_metadata_file(self):
        self.write_metadata(metadata())
        self.assertEqual(self.classify().decision, "OK")
        self.write_metadata(metadata(classes=list(reversed(CLASSES))))
        self.assertEqual(self.classify().reason, "LABELS_INVALID")


if __name__ == "__main__":
    unittest.main()
