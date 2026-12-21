"""Pruebas de la inferencia local con clasificadores falsos (sin numpy/Pillow/litert)."""
import tempfile
import threading
import unittest
from pathlib import Path

from robotica import local_inference as li
from robotica.vision_model import ModelLabelsError


def make_jpeg(path, size=1500):
    """JPEG mínimo con estructura válida para camera_validation."""
    app0 = b"\xff\xe0" + (2 + size).to_bytes(2, "big") + b"\x00" * size
    sof = b"\xff\xc0" + (11).to_bytes(2, "big") + b"\x08\x00\x10\x00\x10\x01\x01\x11\x00"
    sos = b"\xff\xda" + (8).to_bytes(2, "big") + b"\x01\x01\x00\x00\x3f\x00" + b"\x12\x34\x56"
    Path(path).write_bytes(b"\xff\xd8" + app0 + sof + sos + b"\xff\xd9")


class Fake:
    model_sha256 = "abc123"

    def __init__(self, scores=None, error=None, delay=0.0):
        self.scores, self.error, self.delay = scores, error, delay
        self.release = threading.Event()

    def classify(self, path):
        if self.delay:
            self.release.wait(self.delay)
        if self.error:
            raise self.error
        return self.scores


class InferenceTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.image = Path(tmp.name) / "foto.jpg"
        make_jpeg(self.image)

    def run_it(self, classifier, **kwargs):
        kwargs.setdefault("min_confidence", 0.7)
        kwargs.setdefault("timeout_s", 2.0)
        return li.run_local_inference(classifier, self.image, **kwargs)

    def test_ok_decision(self):
        result = self.run_it(Fake({"ok": 0.93, "incidencia": 0.07}))
        self.assertEqual((result.decision, result.reason), ("OK", "CLASSIFIED"))
        self.assertAlmostEqual(result.confidence, 0.93)
        self.assertEqual(result.model_sha256, "abc123")
        self.assertGreaterEqual(result.latency_ms, 0)

    def test_incidencia_decision_case_insensitive(self):
        result = self.run_it(Fake({"OK": 0.1, "Incidencia": 0.9}))
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "CLASSIFIED"))
        self.assertEqual(result.scores, {"ok": 0.1, "incidencia": 0.9})

    def test_low_confidence_is_incidencia(self):
        result = self.run_it(Fake({"ok": 0.55, "incidencia": 0.45}))
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "LOW_CONFIDENCE"))
        self.assertAlmostEqual(result.confidence, 0.55)

    def test_exception_is_model_error(self):
        result = self.run_it(Fake(error=RuntimeError("fallo")))
        self.assertEqual((result.decision, result.reason, result.confidence), ("INCIDENCIA", "MODEL_ERROR", 0.0))

    def test_labels_error_from_classifier(self):
        result = self.run_it(Fake(error=ModelLabelsError("x")))
        self.assertEqual(result.reason, "LABELS_INVALID")

    def test_timeout(self):
        fake = Fake({"ok": 1.0, "incidencia": 0.0}, delay=5.0)
        self.addCleanup(fake.release.set)
        result = self.run_it(fake, timeout_s=0.05)
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "TIMEOUT"))
        self.assertGreaterEqual(result.latency_ms, 40)

    def test_invalid_image(self):
        bad = self.image.with_name("mala.jpg")
        bad.write_bytes(b"no soy un jpeg" * 200)
        result = li.run_local_inference(Fake({"ok": 1.0, "incidencia": 0.0}), bad,
                                        min_confidence=0.7, timeout_s=1)
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "IMAGE_INVALID"))
        missing = li.run_local_inference(Fake({}), self.image.with_name("no.jpg"), min_confidence=0.7, timeout_s=1)
        self.assertEqual(missing.reason, "IMAGE_INVALID")

    def test_unknown_labels(self):
        for scores in ({"sano": 0.9, "enfermo": 0.1}, {"ok": 0.5, "incidencia": 0.3, "otra": 0.2}):
            result = self.run_it(Fake(scores))
            self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "LABELS_INVALID"))

    def test_non_finite_or_empty_scores(self):
        self.assertEqual(self.run_it(Fake({"ok": float("nan"), "incidencia": 0.2})).reason, "MODEL_ERROR")
        self.assertEqual(self.run_it(Fake({})).reason, "MODEL_ERROR")
        self.assertEqual(self.run_it(Fake(None)).reason, "MODEL_ERROR")

    def test_latency_uses_injected_clock(self):
        # inicio total, inicio inferencia, fin inferencia, fin total
        ticks = iter([10.0, 10.1, 10.35, 10.4])
        result = self.run_it(Fake({"ok": 0.9, "incidencia": 0.1}), clock=lambda: next(ticks))
        self.assertAlmostEqual(result.latency_ms, 250.0)
        self.assertAlmostEqual(result.total_ms, 400.0)

    def test_total_ms_covers_validation_and_brightness(self):
        now = [0.0]

        def clock():
            return now[0]

        def slow_validator(path):
            now[0] += 0.030  # 30 ms validando la foto
            from robotica.camera_validation import validate_camera_image
            return validate_camera_image(path)

        def slow_brightness(path, threshold):
            now[0] += 0.020  # 20 ms midiendo el brillo
            return None

        class SlowFake(Fake):
            def classify(self, path):
                now[0] += 0.100  # 100 ms de inferencia
                return super().classify(path)

        result = self.run_it(SlowFake({"ok": 0.9, "incidencia": 0.1}), clock=clock,
                             image_validator=slow_validator, brightness=slow_brightness)
        self.assertAlmostEqual(result.latency_ms, 100.0)
        self.assertAlmostEqual(result.total_ms, 150.0)
        self.assertEqual(result.to_dict()["total_ms"], result.total_ms)

    def test_total_ms_is_recorded_on_early_failures(self):
        ticks = iter([1.0, 1.005])
        result = self.run_it(Fake({"ok": 0.9}), clock=lambda: next(ticks),
                             image_validator=lambda path: type("V", (), {"ok": False})())
        self.assertEqual(result.reason, "IMAGE_INVALID")
        self.assertAlmostEqual(result.total_ms, 5.0)
        self.assertEqual(result.latency_ms, 0.0)

    def test_decision_rule_and_threshold_are_unchanged(self):
        self.assertEqual(self.run_it(Fake({"ok": 0.7, "incidencia": 0.3})).decision, "OK")
        self.assertEqual(self.run_it(Fake({"ok": 0.69, "incidencia": 0.31})).reason, "LOW_CONFIDENCE")
        import inspect
        self.assertEqual(inspect.signature(li.classify_photo).parameters["min_confidence"].default, 0.7)

    def test_invalid_parameters_raise(self):
        with self.assertRaises(ValueError):
            self.run_it(Fake({}), min_confidence=0)
        with self.assertRaises(ValueError):
            self.run_it(Fake({}), timeout_s=0)

    def test_to_dict_is_json_friendly(self):
        data = self.run_it(Fake({"ok": 0.9, "incidencia": 0.1})).to_dict()
        self.assertEqual(data["decision"], "OK")
        self.assertIn("description", data)


class WasteDecisionTests(unittest.TestCase):
    setUp = InferenceTests.setUp
    run_it = InferenceTests.run_it

    def test_clean_class_is_ok(self):
        result = self.run_it(Fake({"sin_residuo": 0.9, "plastico": 0.1}))
        self.assertEqual((result.decision, result.reason, result.category), ("OK", "CLASSIFIED", "sin_residuo"))
        self.assertTrue(result.can_report_ok)

    def test_material_is_incidencia_waste_detected(self):
        scores = {"sin_residuo": 0.05, "plastico": 0.85, "metal": 0.1}
        result = self.run_it(Fake(scores))
        self.assertEqual((result.decision, result.reason, result.category),
                         ("INCIDENCIA", "WASTE_DETECTED", "plastico"))
        data = result.to_dict()
        self.assertEqual((data["category"], data["can_report_ok"]), ("plastico", True))

    def test_low_confidence_keeps_informative_category(self):
        result = self.run_it(Fake({"sin_residuo": 0.4, "vidrio": 0.35, "metal": 0.25}))
        self.assertEqual((result.decision, result.reason, result.category),
                         ("INCIDENCIA", "LOW_CONFIDENCE", "sin_residuo"))

    def test_unknown_or_mixed_labels_are_invalid(self):
        for scores in ({"sin_residuo": 0.5, "papel": 0.5}, {"ok": 0.5, "plastico": 0.5},
                       {"plastico": 1.0}):
            self.assertEqual(self.run_it(Fake(scores)).reason, "LABELS_INVALID")

    def test_legacy_model_still_works(self):
        result = self.run_it(Fake({"ok": 0.9, "incidencia": 0.1}))
        self.assertEqual((result.decision, result.category, result.can_report_ok), ("OK", None, True))

    def test_model_without_clean_class_never_reports_ok(self):
        result = self.run_it(Fake({"plastico": 0.2, "metal": 0.8}))
        self.assertEqual((result.decision, result.reason, result.can_report_ok),
                         ("INCIDENCIA", "WASTE_DETECTED", False))
        self.assertFalse(result.to_dict()["can_report_ok"])

    def test_failures_cannot_report_ok(self):
        result = self.run_it(Fake(error=RuntimeError("x")))
        self.assertEqual((result.category, result.can_report_ok), (None, False))


class ClassifyPhotoTests(unittest.TestCase):
    def setUp(self):
        li.clear_classifier_cache()
        self.addCleanup(li.clear_classifier_cache)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.image = self.dir / "foto.jpg"
        make_jpeg(self.image)

    def test_missing_model(self):
        result = li.classify_photo(self.dir, self.image)
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "MODEL_MISSING"))

    def test_loads_once_and_caches(self):
        (self.dir / "model.tflite").write_bytes(b"x")
        (self.dir / "labels.txt").write_text("ok\nincidencia\n")
        calls = []

        def factory(model, labels):
            calls.append((model, labels))
            return Fake({"ok": 0.9, "incidencia": 0.1})

        first = li.classify_photo(self.dir, self.image, classifier_factory=factory)
        second = li.classify_photo(self.dir, self.image, classifier_factory=factory)
        self.assertEqual((first.decision, second.decision), ("OK", "OK"))
        self.assertEqual(len(calls), 1)

    def test_load_failure_maps_to_reason(self):
        (self.dir / "model.tflite").write_bytes(b"x")
        (self.dir / "labels.txt").write_text("ok\nincidencia\n")

        def labels_bad(m, l):
            raise ModelLabelsError("x")

        def boom(m, l):
            raise RuntimeError("x")

        self.assertEqual(li.classify_photo(self.dir, self.image, classifier_factory=labels_bad).reason,
                         "LABELS_INVALID")
        self.assertEqual(li.classify_photo(self.dir, self.image, classifier_factory=boom).reason,
                         "MODEL_ERROR:RuntimeError: x")

    def test_model_error_reason_is_truncated_and_logged_once(self):
        (self.dir / "model.tflite").write_bytes(b"x")
        (self.dir / "labels.txt").write_text("ok\nincidencia\n")
        li._logged_model_errors.clear()

        def boom(m, l):
            raise RuntimeError("y" * 300)

        with self.assertLogs("robotica.local_inference", level="WARNING") as captured:
            first = li.classify_photo(self.dir, self.image, classifier_factory=boom)
            li.classify_photo(self.dir, self.image, classifier_factory=boom)
        self.assertEqual(first.reason, "MODEL_ERROR:RuntimeError: " + "y" * 80)
        self.assertEqual(first.description, "sin decisión: error del modelo")
        self.assertEqual(len(captured.records), 1)



class DarkImageTests(unittest.TestCase):
    """Foto oscura: INCIDENCIA IMAGEN_OSCURA sin ejecutar el modelo (nunca OK)."""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.image = Path(tmp.name) / "foto.jpg"
        make_jpeg(self.image)

    def run_it(self, classifier, mean, **kwargs):
        from robotica.image_brightness import BrightnessCheck

        calls = []

        def brightness(path, threshold):
            calls.append(threshold)
            return None if mean is None else BrightnessCheck(mean, threshold)

        kwargs.setdefault("min_confidence", 0.7)
        kwargs.setdefault("timeout_s", 2.0)
        result = li.run_local_inference(classifier, self.image, brightness=brightness, **kwargs)
        return result, calls

    def test_dark_photo_is_incidencia_without_running_the_model(self):
        fake = Fake(error=AssertionError("el modelo no debe ejecutarse a oscuras"))
        result, calls = self.run_it(fake, 6.0)
        self.assertEqual((result.decision, result.reason), ("INCIDENCIA", "IMAGEN_OSCURA"))
        self.assertEqual(result.confidence, 0.0)
        self.assertEqual(result.brightness, 6.0)
        self.assertIn("oscura", result.description)
        self.assertEqual(result.to_dict()["brightness"], 6.0)
        self.assertEqual(calls, [li.DEFAULT_DARK_THRESHOLD])

    def test_even_a_confident_ok_is_not_trusted_in_the_dark(self):
        result, _ = self.run_it(Fake({"sin_residuo": 0.99, "plastico": 0.01}), 20.0)
        self.assertEqual(result.decision, "INCIDENCIA")

    def test_lit_photo_runs_the_model_and_keeps_the_brightness(self):
        result, _ = self.run_it(Fake({"sin_residuo": 0.95, "plastico": 0.05}), 140.0)
        self.assertEqual((result.decision, result.reason), ("OK", "CLASSIFIED"))
        self.assertEqual(result.brightness, 140.0)

    def test_unmeasurable_photo_behaves_as_before(self):
        result, _ = self.run_it(Fake({"sin_residuo": 0.95, "plastico": 0.05}), None)
        self.assertEqual(result.decision, "OK")
        self.assertIsNone(result.brightness)

    def test_brightness_failure_never_breaks_inference(self):
        def boom(path, threshold):
            raise OSError("disco")

        result = li.run_local_inference(Fake({"sin_residuo": 0.95, "plastico": 0.05}), self.image,
                                        min_confidence=0.7, timeout_s=2.0, brightness=boom)
        self.assertEqual(result.decision, "OK")

    def test_threshold_zero_disables_the_check(self):
        result, calls = self.run_it(Fake({"sin_residuo": 0.95, "plastico": 0.05}), 1.0, dark_threshold=0)
        self.assertEqual(result.decision, "OK")
        self.assertEqual(calls, [])

    def test_invalid_threshold_is_a_programming_error(self):
        with self.assertRaises(ValueError):
            self.run_it(Fake({"sin_residuo": 0.95, "plastico": 0.05}), 100.0, dark_threshold=200)


if __name__ == "__main__":
    unittest.main()
