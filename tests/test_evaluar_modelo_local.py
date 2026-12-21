import importlib.util
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest


class EvaluarModeloTests(unittest.TestCase):
    def tool(self):
        spec = importlib.util.spec_from_file_location("evaluar_modelo", Path("tools/evaluar_modelo_local.py"))
        module = importlib.util.module_from_spec(spec); sys.modules[spec.name] = module; spec.loader.exec_module(module); return module

    def test_metrics_and_thresholds_with_injected_classifier(self):
        evaluate = self.tool().evaluate
        samples = [(Path("a.jpg"), "plastico"), (Path("b.jpg"), "vidrio")]
        scores = {"a.jpg": {"plastico": .9, "vidrio": .1}, "b.jpg": {"plastico": .6, "vidrio": .4}}
        result = evaluate(samples, lambda path: scores[path.name])
        self.assertEqual(result["matrix"]["plastico"]["plastico"], 1)
        self.assertEqual(result["matrix"]["vidrio"]["plastico"], 1)
        self.assertIn("plastico", result["thresholds"])

    def test_discovers_labelled_files(self):
        labelled_samples = self.tool().labelled_samples
        with TemporaryDirectory() as directory:
            root = Path(directory); (root / "metal").mkdir(); (root / "metal" / "one.jpg").write_bytes(b"x")
            self.assertEqual(labelled_samples(root), [(root / "metal" / "one.jpg", "metal")])
