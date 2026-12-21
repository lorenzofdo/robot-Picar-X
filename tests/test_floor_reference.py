"""Referencia de suelo limpio: rasgos, umbral, decisión combinada, misión y captura."""

from __future__ import annotations

import argparse
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

try:
    import numpy as np
    from PIL import Image, ImageDraw
except ImportError:  # pragma: no cover - la pasada con -S no tiene Pillow/numpy
    np = None

from robotica.local_inference import (DECISION_INCIDENCIA, DECISION_OK, REASON_FLOOR_DIFFERENT,
                                      REASON_FLOOR_MATCH, REASON_IMAGE_DARK, LocalInferenceResult,
                                      apply_floor_reference)
from robotica.waste_classes import CLEAN_CLASS


def carpet(seed: int, *, shift: int = 0, light: float = 1.0) -> "Image.Image":
    """Moqueta sintética verde con textura (como la del aula), desplazable y con luz variable."""
    rng = np.random.default_rng(seed)
    h, w = 240, 320
    base = np.array([168, 176, 140], dtype=np.float32)
    noise = rng.normal(0, 9, (h, w, 1)).astype(np.float32)
    stripes = (np.sin((np.arange(w) + shift) / 3.0) * 5).astype(np.float32)[None, :, None]
    img = np.clip((base + noise + stripes) * light, 0, 255).astype(np.uint8)
    return Image.fromarray(img, "RGB")


def with_object(image: "Image.Image", box, color) -> "Image.Image":
    out = image.copy()
    ImageDraw.Draw(out).rectangle(box, fill=color)
    return out


@unittest.skipIf(np is None, "necesita numpy y Pillow")
class FloorReferenceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        from robotica import floor_reference as fr

        cls.fr = fr
        cls.ref_images = [carpet(i, shift=i * 2) for i in range(14)]
        cls.reference = fr.build_reference(cls.ref_images)

    def test_needs_enough_clean_photos(self) -> None:
        with self.assertRaises(self.fr.FloorReferenceError):
            self.fr.build_reference(self.ref_images[: self.fr.MIN_IMAGES - 1])

    def test_threshold_comes_from_the_reference_with_margin(self) -> None:
        ref = self.reference
        self.assertEqual(ref.n_images, 14)
        self.assertEqual(len(ref.loo_scores), 14)
        self.assertGreaterEqual(ref.threshold, max(ref.loo_scores) * ref.margin - 1e-6)
        self.assertGreaterEqual(ref.threshold, self.fr.MIN_THRESHOLD)

    def test_outlier_requires_new_capture_instead_of_a_permissive_threshold(self):
        contaminated = self.ref_images + [carpet(51, light=0.25)]
        with self.assertRaises(self.fr.FloorReferenceError):
            self.fr.build_reference(contaminated)

    def test_clean_floor_not_in_the_reference_is_clean(self) -> None:
        for seed in (100, 101, 102):
            with self.subTest(seed=seed):
                self.assertTrue(self.fr.score_image(self.reference, carpet(seed, shift=seed)).clean)

    def test_objects_on_the_floor_are_not_clean(self) -> None:
        floor = carpet(200)
        cases = {
            "lata roja": ((140, 100, 200, 140), (200, 40, 40)),
            "papel blanco": ((150, 110, 190, 135), (245, 245, 245)),
            "tapón oscuro": ((150, 110, 172, 132), (30, 30, 30)),
        }
        for name, (box, color) in cases.items():
            with self.subTest(objeto=name):
                score = self.fr.score_image(self.reference, with_object(floor, box, color))
                self.assertFalse(score.clean, f"{name}: {score}")
                self.assertGreaterEqual(score.patches_over, 1)

    def test_moderate_light_change_stays_clean(self) -> None:
        self.assertTrue(self.fr.score_image(self.reference, carpet(300, light=0.92)).clean)
        self.assertTrue(self.fr.score_image(self.reference, carpet(301, light=1.08)).clean)

    def test_a_single_noisy_patch_does_not_decide(self) -> None:
        # TOP_K = 2: un solo parche raro (p. ej. una mota) no basta para INCIDENCIA.
        score = self.fr.score_image(self.reference, with_object(carpet(400), (2, 2, 9, 9), (60, 60, 60)))
        self.assertTrue(score.clean, score)

    def test_save_and_load_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = self.fr.save_reference(self.reference, tmp)
            loaded = self.fr.load_reference(tmp)
            self.assertEqual(path.name, "referencia.json")
            self.assertEqual(loaded.n_images, self.reference.n_images)
            self.assertAlmostEqual(loaded.threshold, self.reference.threshold)
            self.assertEqual(self.fr.score_image(loaded, carpet(500)).clean,
                             self.fr.score_image(self.reference, carpet(500)).clean)

    def test_broken_or_foreign_references_are_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            self.fr.save_reference(self.reference, tmp)
            target = Path(tmp) / "referencia.json"
            good = json.loads(target.read_text(encoding="utf-8"))
            mutations = {
                "sin fichero": None,
                "json roto": "{",
                "otro formato": {**good, "formato": 99},
                "otra rejilla": {**good, "rejilla": [4, 3]},
                "pocas fotos": {**good, "fotos": 3},
                "umbral bajo": {**good, "umbral": 0.5},
                "umbral alto": {**good, "umbral": 4.001},
                "estructura": [],
                "margen": {**good, "margen": "NaN"},
                "desviación cero": {**good, "desviacion": [[0.0] * 5] * 48},
                "media incompleta": {**good, "media": good["media"][:10]},
            }
            for name, data in mutations.items():
                with self.subTest(caso=name):
                    if data is None:
                        target.unlink()
                    else:
                        target.write_text(data if isinstance(data, str) else json.dumps(data), encoding="utf-8")
                    with self.assertRaises(self.fr.FloorReferenceError):
                        self.fr.load_reference(tmp)

    def test_unreadable_photo_raises(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "rota.jpg"
            bad.write_bytes(b"no es una foto")
            with self.assertRaises(Exception):
                self.fr.score_image(self.reference, bad)


def _result(decision=DECISION_INCIDENCIA, reason="WASTE_DETECTED", category="organico", confidence=0.76,
            scores=None) -> LocalInferenceResult:
    scores = scores if scores is not None else {"organico": 0.76, "sin_residuo": 0.1, "plastico": 0.14}
    return LocalInferenceResult(decision, confidence, 10.0, reason, scores, "sha", category, True)


class _Floor:
    def __init__(self, score: float, threshold: float = 3.0) -> None:
        self.score, self.threshold = score, threshold
        self.clean = score <= threshold

    def to_dict(self):
        return {"puntuacion": self.score, "umbral": self.threshold, "limpio": self.clean}


class ApplyFloorReferenceTest(unittest.TestCase):
    def test_scoring_error_is_explicit_in_mission_and_station(self):
        from robotica import mission_cli
        from robotica.station_inspection import inspect_station

        args = mission_cli._parser().parse_args(
            ["--simulado", "--modelo-dir", "models/actual", "--referencia-suelo", "suelo"])
        clean = _result(DECISION_OK, "CLASSIFIED", CLEAN_CLASS, 0.97)
        broken = _result(reason="MODEL_ERROR:RuntimeError", confidence=0.0, category=None)
        with mock.patch("robotica.floor_reference.load_reference"), \
                mock.patch("robotica.floor_reference.score_image", side_effect=OSError), \
                mock.patch("robotica.local_inference.classify_photo", side_effect=[clean, clean, broken]):
            classify = mission_cli._classifier(args)
            photo = Path("foto.jpg")
            failure = classify(photo)
            self.assertEqual(failure.decision, DECISION_INCIDENCIA)
            self.assertEqual(failure.reason, "FLOOR_REFERENCE_INVALID:OSError")
            self.assertIsNone(failure.category)
            inspection = inspect_station(capture=lambda: photo, classify=classify, photos=1,
                                         station_id="bahia")
            self.assertEqual(inspection.decision, DECISION_INCIDENCIA)
            self.assertEqual(inspection.reason, "FLOOR_REFERENCE_INVALID")
            self.assertIs(classify(photo), broken)

    def test_scoring_error_in_single_photo_diagnostic_is_a_failure(self):
        from robotica import infer_image_cli

        model = _result(DECISION_OK, "CLASSIFIED", CLEAN_CLASS, 0.97)
        with mock.patch("robotica.floor_reference.score_image", side_effect=OSError), \
                mock.patch.object(infer_image_cli, "run_local_inference", return_value=model):
            report = infer_image_cli.measure_image(object(), Path("foto.jpg"), repeats=1, warmup=0,
                                                  min_confidence=0.7, timeout_s=5, floor_reference=object())
        self.assertEqual(report["decision"], DECISION_INCIDENCIA)
        self.assertEqual(report["motivo"], "FLOOR_REFERENCE_INVALID:OSError")
        self.assertTrue(report["_fallo"])

    def test_confident_waste_survives_clean_floor(self):
        for confidence in (0.90, 0.99):
            for reason in ("WASTE_DETECTED", "CLASSIFIED", "LOW_CONFIDENCE"):
                with self.subTest(confidence=confidence, reason=reason):
                    model = _result(reason=reason, confidence=confidence,
                                    scores={"organico": confidence, "sin_residuo": 1-confidence})
                    out = apply_floor_reference(model, _Floor(0.1), min_confidence=0.95)
                    self.assertEqual((out.decision, out.category, out.confidence),
                                     (DECISION_INCIDENCIA, "organico", confidence))
                    self.assertTrue(out.floor_reference["limpio"])

    def test_clean_class_not_vetoed_and_bad_floor_cannot_clear_incident(self):
        clean = _result(reason="LOW_CONFIDENCE", category=CLEAN_CLASS, confidence=0.92)
        self.assertEqual(apply_floor_reference(clean, _Floor(0.1), min_confidence=0.95).decision,
                         DECISION_OK)
        for invalid in (_Floor(0.1, 100), _Floor(-1), _Floor(float("nan"))):
            self.assertEqual(apply_floor_reference(_result(), invalid, min_confidence=0.7).decision,
                             DECISION_INCIDENCIA)

    def test_clean_floor_gives_ok_even_if_the_model_said_waste(self) -> None:
        out = apply_floor_reference(_result(), _Floor(0.8), min_confidence=0.7)
        self.assertEqual((out.decision, out.reason, out.category), (DECISION_OK, REASON_FLOOR_MATCH, CLEAN_CLASS))
        self.assertGreaterEqual(out.confidence, 0.7)
        self.assertTrue(out.can_report_ok)
        self.assertEqual(out.floor_reference["limpio"], True)
        self.assertEqual(out.to_dict()["floor_reference"]["puntuacion"], 0.8)

    def test_different_floor_gives_incidencia_with_the_models_waste_class(self) -> None:
        model = _result(DECISION_OK, "CLASSIFIED", CLEAN_CLASS, 0.9,
                        {"sin_residuo": 0.9, "plastico": 0.07, "metal": 0.03})
        out = apply_floor_reference(model, _Floor(6.0), min_confidence=0.7)
        self.assertEqual((out.decision, out.reason, out.category), (DECISION_INCIDENCIA, REASON_FLOOR_DIFFERENT,
                                                                     "plastico"))
        self.assertGreaterEqual(out.confidence, 0.7)

    def test_different_floor_without_model_scores_uses_otros_residuos(self) -> None:
        out = apply_floor_reference(_result(reason="LOW_CONFIDENCE", scores={}, category=None, confidence=0.3),
                                    _Floor(5.0), min_confidence=0.7)
        self.assertEqual((out.decision, out.category), (DECISION_INCIDENCIA, "otros_residuos"))

    def test_broken_model_is_never_turned_into_ok_by_a_clean_floor(self) -> None:
        # Modelo roto, ausente, con SHA distinto o etiquetas inválidas: la referencia no decide.
        for reason in ("MODEL_ERROR", "MODEL_MISSING", "LABELS_INVALID", "MODEL_HASH_MISMATCH",
                       "MODEL_ERROR:RuntimeError", "ALGO_NUEVO"):
            with self.subTest(reason=reason):
                broken = _result(reason=reason, scores={}, category=None, confidence=0.0)
                out = apply_floor_reference(broken, _Floor(0.1), min_confidence=0.7)
                self.assertIs(out, broken)
                self.assertEqual(out.decision, DECISION_INCIDENCIA)

    def test_dark_or_invalid_photo_is_kept_as_is(self) -> None:
        for reason in (REASON_IMAGE_DARK, "IMAGE_INVALID", "TIMEOUT"):
            with self.subTest(reason=reason):
                dark = _result(reason=reason, scores={}, category=None, confidence=0.0)
                self.assertIs(apply_floor_reference(dark, _Floor(0.1), min_confidence=0.7), dark)

    def test_station_vote_counts_the_combined_results(self) -> None:
        from robotica.station_inspection import KIND_CLEAN, KIND_WASTE, _vote_from_result

        clean = apply_floor_reference(_result(), _Floor(0.5), min_confidence=0.7)
        waste = apply_floor_reference(_result(), _Floor(7.0), min_confidence=0.7)
        self.assertEqual(_vote_from_result(1, "f.jpg", clean, 0.7).kind, KIND_CLEAN)
        self.assertEqual(_vote_from_result(2, "f.jpg", waste, 0.7).kind, KIND_WASTE)


@unittest.skipIf(np is None, "necesita numpy y Pillow")
class MissionWiringTest(unittest.TestCase):
    def _reference_dir(self, tmp: str) -> Path:
        from robotica import floor_reference as fr

        fr.save_reference(fr.build_reference([carpet(i) for i in range(10)]), tmp)
        return Path(tmp)

    def _args(self, **over):
        from robotica import mission_cli

        argv = ["--simulado", "--modelo-dir", "models/actual"]
        for key, value in over.items():
            argv += [key, str(value)]
        return mission_cli._parser().parse_args(argv)

    def test_validate_rejects_a_missing_or_broken_reference(self) -> None:
        from robotica import mission_cli

        with tempfile.TemporaryDirectory() as tmp, mock.patch("sys.stderr"):
            self.assertEqual(mission_cli._validate(self._args(**{"--referencia-suelo": tmp})),
                             "FLOOR_REFERENCE_INVALID")

    def test_validate_requires_a_model_dir(self) -> None:
        from robotica import mission_cli

        with tempfile.TemporaryDirectory() as tmp:
            ref = self._reference_dir(tmp)
            args = mission_cli._parser().parse_args(["--simulado", "--referencia-suelo", str(ref)])
            self.assertEqual(mission_cli._validate(args), "FLOOR_REFERENCE_NEEDS_MODEL_DIR")

    def test_classifier_combines_model_and_reference(self) -> None:
        from robotica import mission_cli

        with tempfile.TemporaryDirectory() as tmp:
            ref = self._reference_dir(tmp)
            clean_photo, waste_photo = Path(tmp) / "limpio.jpg", Path(tmp) / "lata.jpg"
            carpet(77).save(clean_photo)
            with_object(carpet(78), (130, 90, 200, 150), (200, 40, 40)).save(waste_photo)
            args = self._args(**{"--referencia-suelo": ref})
            model_says = _result()  # el v1 decía INCIDENCIA con suelo limpio
            with mock.patch("robotica.local_inference.classify_photo", return_value=model_says):
                classify = mission_cli._classifier(args)
                self.assertEqual(classify(clean_photo).decision, DECISION_OK)
                self.assertEqual(classify(waste_photo).decision, DECISION_INCIDENCIA)

    def test_without_the_flag_the_model_decides_as_before(self) -> None:
        from robotica import mission_cli

        model_says = _result()
        with mock.patch("robotica.local_inference.classify_photo", return_value=model_says):
            self.assertIs(mission_cli._classifier(self._args())(Path("x.jpg")), model_says)


@unittest.skipIf(np is None, "necesita numpy y Pillow")
class CaptureTest(unittest.TestCase):
    def _args(self, tmp: str, *extra: str) -> argparse.Namespace:
        from robotica.floor_reference_capture import _parser

        return _parser().parse_args(["--salida", tmp, "--n", "10", *extra])

    def test_capture_aims_like_the_mission_and_builds_the_reference(self) -> None:
        from robotica import floor_reference_capture as cap

        counter = iter(range(1000))
        aimed: list[tuple[float, float]] = []

        def fake_capture(target: Path, w: int, h: int) -> None:
            self.assertEqual((w, h), cap.MISSION_PHOTO_RESOLUTION)
            carpet(next(counter)).save(target)

        with tempfile.TemporaryDirectory() as tmp:
            args = self._args(tmp, "--pan-pin", "P0", "--tilt-pin", "P2", "--camara-verificada")
            lines: list[str] = []
            code = cap.run(args, ask=lambda _q: "", capture=fake_capture,
                           aim=lambda a, log: aimed.append((a.pan_suelo, a.tilt_suelo)), out=lines.append)
            self.assertEqual(code, 0, lines)
            self.assertEqual(aimed, [(0.0, -30.0)])
            self.assertTrue((Path(tmp) / "referencia.json").is_file())
            self.assertIn("--referencia-suelo", lines[-1])

    def test_probe_scores_one_photo_against_the_saved_reference(self) -> None:
        from robotica import floor_reference as fr
        from robotica import floor_reference_capture as cap

        with tempfile.TemporaryDirectory() as tmp:
            fr.save_reference(fr.build_reference([carpet(i) for i in range(10)]), tmp)
            for photo, expected in ((carpet(90), "LIMPIO"),
                                    (with_object(carpet(91), (130, 90, 200, 150), (200, 40, 40)), "INCIDENCIA")):
                lines: list[str] = []
                args = self._args(tmp, "--probar", "--sin-orientar")
                code = cap.run(args, capture=lambda target, w, h, im=photo: im.save(target), out=lines.append)
                self.assertEqual(code, 0, lines)
                self.assertIn(expected, lines[-1])
            self.assertEqual(cap.run(self._args(tmp + "/no", "--probar", "--sin-orientar"), out=lambda _m: None), 2)

    def test_refuses_to_aim_without_verified_camera_pins(self) -> None:
        from robotica import floor_reference_capture as cap

        with tempfile.TemporaryDirectory() as tmp:
            lines: list[str] = []
            code = cap.run(self._args(tmp), ask=lambda _q: "", capture=lambda *a: None,
                           aim=lambda *a: self.fail("no debe mover la cámara"), out=lines.append)
            self.assertEqual(code, 2)
            self.assertIn("--pan-pin", lines[0])

    def test_failed_photos_are_skipped_and_too_few_is_an_error(self) -> None:
        from robotica import floor_reference_capture as cap

        def broken(*_a):
            raise OSError("cámara")

        with tempfile.TemporaryDirectory() as tmp:
            lines: list[str] = []
            code = cap.run(self._args(tmp, "--sin-orientar"), ask=lambda _q: "", capture=broken, out=lines.append)
            self.assertEqual(code, 2)
            self.assertTrue(any("al menos" in line for line in lines))


@unittest.skipIf(np is None, "necesita numpy y Pillow")
class InferImageCliTest(unittest.TestCase):
    def test_reference_changes_the_decision_like_the_mission(self) -> None:
        from robotica import floor_reference as fr
        from robotica import infer_image_cli

        class Model:
            model_sha256 = "sha"

            def classify(self, _path):
                return {"sin_residuo": 0.1, "organico": 0.76, "plastico": 0.14}

        with tempfile.TemporaryDirectory() as tmp:
            fr.save_reference(fr.build_reference([carpet(i) for i in range(10)]), tmp)
            photo = Path(tmp) / "suelo.jpg"
            carpet(55).save(photo)
            lines: list[str] = []
            code = infer_image_cli.main([str(photo), "--referencia-suelo", tmp, "--repeticiones", "2",
                                         "--calentamiento", "0", "--json"],
                                        classifier_factory=lambda _d: Model(), temperature_reader=lambda: None,
                                        out=lines.append)
            payload = json.loads(lines[0])
            item = payload["resultados"][0]
            self.assertEqual(code, 0)
            self.assertEqual((item["decision"], item["motivo"]), ("OK", "SUELO_COMO_REFERENCIA"))
            self.assertTrue(item["referencia_suelo"]["limpio"])

    def test_broken_reference_is_an_error(self) -> None:
        from robotica import infer_image_cli

        with tempfile.TemporaryDirectory() as tmp:
            lines: list[str] = []
            code = infer_image_cli.main(["x.jpg", "--referencia-suelo", tmp],
                                        classifier_factory=lambda _d: object(), out=lines.append)
            self.assertEqual(code, 2)
            self.assertIn("ERROR", lines[0])


if __name__ == "__main__":
    unittest.main()
