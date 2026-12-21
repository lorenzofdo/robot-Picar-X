"""Evaluación con fotos reales etiquetadas, usando un clasificador falso (sin TFLite ni cámara)."""

import csv
import json
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path

from robotica import real_photo_eval as ev
from robotica.local_inference import LocalInferenceResult
from test_local_inference import make_jpeg

WHEN = datetime(2026, 11, 26, 18, 0, tzinfo=timezone.utc)


class ScriptedClassifier:
    """Devuelve puntuaciones según el nombre del archivo; cuenta llamadas."""

    model_sha256 = "e" * 64

    def __init__(self, by_name, default=None):
        self.by_name, self.default, self.calls = by_name, default, 0

    def classify(self, path):
        self.calls += 1
        scores = self.by_name.get(Path(path).name, self.default)
        if scores is None:
            raise RuntimeError("modelo roto")
        return scores


def scores(winner, confidence=0.9):
    rest = (1 - confidence) / 7
    return {name: (confidence if name == winner else rest) for name in ev.WASTE_CLASSES}


def photo_result(expected, predicted, confidence=0.9, decision=None, reason=None, group="g1", latency=40.0):
    if decision is None:
        decision = "OK" if predicted == "sin_residuo" and confidence >= 0.7 else "INCIDENCIA"
    if reason is None:
        reason = ("LOW_CONFIDENCE" if confidence < 0.7 else
                  "CLASSIFIED" if predicted == "sin_residuo" else "WASTE_DETECTED")
    result = LocalInferenceResult(decision, confidence, latency, reason, scores(predicted, confidence),
                                  "e" * 64, predicted, True)
    return ev.PhotoResult(ev.LabeledPhoto(Path(f"{expected}_{group}_x_001.jpg"), expected, group), result)


class GroupAndCollectTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.root = Path(self._dir.name) / "validacion_real"

    def tearDown(self):
        self._dir.cleanup()

    def add(self, cls, name):
        folder = self.root / cls
        folder.mkdir(parents=True, exist_ok=True)
        make_jpeg(folder / name)
        return folder / name

    def test_group_matches_capture_naming(self):
        self.assertEqual(ev.group_of("sin_residuo", "sin_residuo_suelo-01_20261119T183000_001.jpg"), "suelo-01")
        self.assertEqual(ev.group_of("carton_papel", "carton_papel_caja-2_20261119T183000_004.jpg"), "caja-2")
        self.assertEqual(ev.group_of("metal", "foto_suelta.jpg"), "foto")

    def test_collect_photos_by_class_folder_and_warns_unknown_folders(self):
        self.add("plastico", "plastico_botella-1_20261119T183000_001.jpg")
        self.add("sin_residuo", "sin_residuo_suelo-01_20261119T183000_001.jpg")
        self.add("plantas", "x.jpg")
        (self.root / "plastico" / "notas.txt").write_text("no es foto")
        photos, warnings = ev.collect_photos(self.root)
        self.assertEqual([(p.expected, p.group) for p in photos], [("sin_residuo", "suelo-01"), ("plastico", "botella-1")])
        self.assertTrue(any("plantas" in w for w in warnings))

    def test_missing_or_empty_folder_raises(self):
        with self.assertRaises(ValueError):
            ev.collect_photos(self.root)
        self.root.mkdir(parents=True)
        with self.assertRaises(ValueError):
            ev.collect_photos(self.root)


class DecisionAtTests(unittest.TestCase):
    def test_threshold_rule_matches_local_inference(self):
        self.assertEqual(ev.decision_at(scores("sin_residuo", 0.8), 0.7), ("OK", "sin_residuo"))
        self.assertEqual(ev.decision_at(scores("sin_residuo", 0.8), 0.9), ("INCIDENCIA", "sin_residuo"))
        self.assertEqual(ev.decision_at(scores("metal", 0.95), 0.7), ("INCIDENCIA", "metal"))
        self.assertEqual(ev.decision_at({"ok": 0.9, "incidencia": 0.1}, 0.7), ("OK", "ok"))
        self.assertEqual(ev.decision_at({}, 0.7), ("INCIDENCIA", None))


class SummarizeTests(unittest.TestCase):
    def test_false_ok_is_counted_separately_from_false_incident(self):
        results = [
            photo_result("plastico", "sin_residuo", 0.85),        # falso OK: el error peligroso
            photo_result("plastico", "plastico", 0.9, group="g2"),
            photo_result("sin_residuo", "metal", 0.8),            # falsa incidencia
            photo_result("sin_residuo", "sin_residuo", 0.95, group="g2"),
        ]
        summary = ev.summarize(results, min_confidence=0.7)
        self.assertEqual(summary["decision"]["falsos_ok"], 1)
        self.assertEqual(summary["decision"]["falsas_incidencias"], 1)
        self.assertEqual(summary["decision"]["aciertos"], 2)
        self.assertAlmostEqual(summary["residuos_detectados"], 0.5)
        self.assertAlmostEqual(summary["limpios_aceptados"], 0.5)
        self.assertEqual(summary["matriz_confusion"]["plastico"]["sin_residuo"], 1)
        self.assertTrue(summary["por_clase"]["plastico"]["evidencia_suficiente"])

    def test_low_confidence_wrong_class_still_counts_as_correct_decision_for_waste(self):
        summary = ev.summarize([photo_result("vidrio", "plastico", 0.5)], min_confidence=0.7)
        self.assertEqual(summary["decision"]["aciertos"], 1)    # INCIDENCIA por baja confianza: seguro
        self.assertEqual(summary["acierto_clase"], 0.0)
        self.assertFalse(summary["por_clase"]["vidrio"]["evidencia_suficiente"])

    def test_failures_are_no_decision_and_excluded_from_latency(self):
        fail = ev.PhotoResult(ev.LabeledPhoto(Path("a.jpg"), "metal", "g1"),
                              LocalInferenceResult("INCIDENCIA", 0.0, 9999.0, "TIMEOUT", {}, None))
        summary = ev.summarize([fail, photo_result("metal", "metal", latency=50.0)], min_confidence=0.7)
        self.assertEqual(summary["fallos_de_inferencia"], 1)
        self.assertEqual(summary["matriz_confusion"]["metal"][ev.NO_DECISION], 1)
        self.assertEqual(summary["latencia_ms"]["max"], 50.0)

    def test_threshold_sweep_trades_false_ok_for_false_incidents(self):
        results = [photo_result("plastico", "sin_residuo", 0.75), photo_result("sin_residuo", "sin_residuo", 0.85)]
        sweep = ev.summarize(results, min_confidence=0.7)["barrido_umbral"]
        self.assertEqual((sweep["0.70"]["falsos_ok"], sweep["0.70"]["falsas_incidencias"]), (1, 0))
        self.assertEqual((sweep["0.80"]["falsos_ok"], sweep["0.80"]["falsas_incidencias"]), (0, 0))
        self.assertEqual((sweep["0.90"]["falsos_ok"], sweep["0.90"]["falsas_incidencias"]), (0, 1))

    def test_custom_threshold_is_included_in_sweep(self):
        sweep = ev.summarize([photo_result("metal", "metal")], min_confidence=0.65)["barrido_umbral"]
        self.assertIn("0.65", sweep)

    def test_empty_results_raise(self):
        with self.assertRaises(ValueError):
            ev.summarize([], min_confidence=0.7)


class MainTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        base = Path(self._dir.name)
        self.photos, self.out = base / "validacion_real", base / "datos" / "evaluacion_real"
        self.lines = []
        for cls, name in (("sin_residuo", "sin_residuo_suelo-01_20261126T180000_001.jpg"),
                          ("sin_residuo", "sin_residuo_suelo-02_20261126T180000_001.jpg"),
                          ("plastico", "plastico_botella-1_20261126T180000_001.jpg"),
                          ("plastico", "plastico_bolsa-1_20261126T180000_001.jpg")):
            (self.photos / cls).mkdir(parents=True, exist_ok=True)
            make_jpeg(self.photos / cls / name)

    def tearDown(self):
        self._dir.cleanup()

    def run_main(self, classifier, *extra):
        return ev.main(["--fotos", str(self.photos), "--salida", str(self.out), *extra],
                       classifier_factory=lambda d: classifier, clock=lambda: WHEN, out=self.lines.append)

    def test_end_to_end_writes_json_csv_and_markdown(self):
        classifier = ScriptedClassifier({
            "sin_residuo_suelo-01_20261126T180000_001.jpg": scores("sin_residuo", 0.95),
            "sin_residuo_suelo-02_20261126T180000_001.jpg": scores("sin_residuo", 0.9),
            "plastico_botella-1_20261126T180000_001.jpg": scores("plastico", 0.9),
            "plastico_bolsa-1_20261126T180000_001.jpg": scores("sin_residuo", 0.8),   # falso OK
        })
        self.assertEqual(self.run_main(classifier), 0)
        self.assertEqual(classifier.calls, 5)                   # 4 fotos + 1 calentamiento
        data = json.loads((self.out / "evaluacion.json").read_text(encoding="utf-8"))
        self.assertEqual(data["resumen"]["decision"]["falsos_ok"], 1)
        self.assertEqual(data["fecha"], WHEN.isoformat())
        self.assertNotIn(str(self.photos.parent), json.dumps(data))   # sin rutas absolutas
        rows = list(csv.DictReader((self.out / "fotos.csv").open(encoding="utf-8")))
        self.assertEqual(len(rows), 4)
        markdown = (self.out / "resumen.md").read_text(encoding="utf-8")
        self.assertIn("**Falsos OK**", markdown)
        self.assertIn("plastico_bolsa-1", markdown)
        self.assertIn("La IA no ordena movimiento", markdown)

    def test_model_failures_are_reported_not_raised(self):
        self.assertEqual(self.run_main(ScriptedClassifier({}, default=None)), 0)
        data = json.loads((self.out / "evaluacion.json").read_text(encoding="utf-8"))
        self.assertEqual(data["resumen"]["fallos_de_inferencia"], 4)
        self.assertEqual(data["resumen"]["decision"]["falsos_ok"], 0)

    def test_missing_model_returns_error_code(self):
        def broken(_):
            raise FileNotFoundError("faltan model.tflite o labels.txt")
        code = ev.main(["--fotos", str(self.photos), "--salida", str(self.out)],
                       classifier_factory=broken, out=self.lines.append)
        self.assertEqual(code, 1)
        self.assertFalse(self.out.exists())

    def test_invalid_arguments_and_missing_folder(self):
        self.assertEqual(self.run_main(ScriptedClassifier({}), "--confianza-minima", "0"), 2)
        code = ev.main(["--fotos", str(self.photos / "no_existe"), "--salida", str(self.out)],
                       classifier_factory=lambda d: ScriptedClassifier({}), out=self.lines.append)
        self.assertEqual(code, 2)

    def test_warns_when_class_has_too_few_groups(self):
        for f in (self.photos / "plastico").iterdir():
            f.unlink()
        make_jpeg(self.photos / "plastico" / "plastico_botella-1_20261126T180000_001.jpg")
        self.run_main(ScriptedClassifier({}, default=scores("plastico")))
        self.assertTrue(any("plastico solo tiene 1 grupo" in line for line in self.lines))


if __name__ == "__main__":
    unittest.main()
