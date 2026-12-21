"""Pruebas de prepare_realwaste y dataset_split con un árbol falso (sin TensorFlow)."""
import contextlib
import io
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import dataset_split as ds  # noqa: E402
import prepare_realwaste as pr  # noqa: E402


class PrepareRealWasteTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.origin = Path(tmp.name) / "RealWaste"
        self.dest = Path(tmp.name) / "dataset"
        for folder in ("Cardboard", "Paper", "Plastic", "food  organics", "TEXTILE TRASH", "Vegetation", "Raro"):
            (self.origin / folder).mkdir(parents=True)
            for n in range(3):
                (self.origin / folder / f"{folder.split()[0]}_{n}.jpg").write_bytes(b"jpg")
        (self.origin / "Plastic" / "notas.txt").write_text("no es imagen")
        self.messages = []

    def run_prepare(self, **kwargs):
        return pr.prepare(self.origin, self.dest, report=self.messages.append, **kwargs)

    def test_mapping_names_and_exclusions(self):
        summary = self.run_prepare()
        self.assertEqual(summary["por_clase"],
                         {"carton_papel": 6, "plastico": 3, "organico": 3, "textil": 3})
        self.assertTrue((self.dest / "carton_papel" / "realwaste_cardboard_Cardboard_0.jpg").is_file())
        self.assertTrue((self.dest / "carton_papel" / "realwaste_paper_Paper_0.jpg").is_file())
        self.assertFalse((self.dest / "vegetation").exists())
        self.assertEqual(summary["excluidas"], ["Vegetation"])
        self.assertEqual(summary["desconocidas"], ["Raro"])
        self.assertTrue(any("Raro" in m for m in self.messages))
        self.assertTrue((self.origin / "Cardboard" / "Cardboard_0.jpg").exists())  # copia, no mueve

    def test_attribution_file(self):
        self.run_prepare()
        text = (self.dest / "ATTRIBUTION.txt").read_text(encoding="utf-8")
        self.assertIn("10.24432/C5SS4G", text)
        self.assertIn("CC BY 4.0", text)

    def test_idempotent(self):
        first = self.run_prepare()
        second = self.run_prepare()
        self.assertEqual((second["nuevas"], second["existentes"]), (0, first["nuevas"]))
        self.assertEqual(len(list((self.dest / "plastico").iterdir())), 3)

    def test_max_per_class_and_link(self):
        summary = self.run_prepare(max_per_class=1, link=True)
        self.assertEqual(summary["por_clase"]["carton_papel"], 2)  # 1 de Cardboard + 1 de Paper

    def test_errors(self):
        with self.assertRaises(ValueError):
            pr.prepare(self.origin / "no-existe", self.dest)
        with self.assertRaises(ValueError):
            self.run_prepare(max_per_class=0)

    def test_cli(self):
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(pr.main(["--origen", str(self.origin), "--destino", str(self.dest)]), 0)
            self.assertEqual(pr.main(["--origen", str(self.origin / "x"), "--destino", str(self.dest)]), 2)


class DatasetSplitTests(unittest.TestCase):
    CLASSES = ("sin_residuo", "carton_papel", "plastico")

    def make_files(self):
        files = {name: [] for name in self.CLASSES}
        for group in range(10):
            for n in range(4):
                files["sin_residuo"].append(Path(f"sin_residuo_suelo-{group}_20261118T090507_{n:03d}.jpg"))
                files["carton_papel"].append(Path(f"carton_papel_caja-{group}_20261118T090507_{n:03d}.jpg"))
        files["plastico"] = [Path(f"realwaste_plastic_Plastic_{n}.jpg") for n in range(40)]
        return files

    def test_group_of(self):
        self.assertEqual(ds.group_of("carton_papel", "carton_papel_caja-1_20261118T090507_001.jpg"),
                         "carton_papel:caja-1")
        self.assertEqual(ds.group_of("plastico", "realwaste_plastic_Plastic_3.jpg"),
                         "realwaste_plastic_Plastic_3")

    def test_no_group_in_two_splits_and_reproducible(self):
        files = self.make_files()
        first = ds.split_by_group(files, self.CLASSES, 7, 0.15, 0.15)
        again = ds.split_by_group(files, self.CLASSES, 7, 0.15, 0.15)
        self.assertEqual(first, again)
        owner = {}
        for split, items in first.items():
            for path, index in items:
                key = ds.group_of(self.CLASSES[index], path.name)
                self.assertEqual(owner.setdefault(key, split), split)
        self.assertEqual(sum(len(v) for v in first.values()), 120)
        for name in ds.SPLIT_NAMES:
            counts = ds.count_by_class(first[name], self.CLASSES)
            self.assertTrue(all(v > 0 for v in counts.values()), (name, counts))
        self.assertNotEqual(first, ds.split_by_group(files, self.CLASSES, 8, 0.15, 0.15))

    def test_single_group_class_stays_in_train(self):
        files = {"sin_residuo": [Path("sin_residuo_a_x_1.jpg")], "metal": [Path("metal_b_x_1.jpg")]}
        splits = ds.split_by_group(files, ("sin_residuo", "metal"), 1, 0.15, 0.15, strict=False)
        self.assertEqual(len(splits["train"]), 2)
        # por defecto, una clase sin val/test detiene el entrenamiento (antes pasaba en silencio)
        with self.assertRaises(ValueError):
            ds.split_by_group(files, ("sin_residuo", "metal"), 1, 0.15, 0.15)

    def test_class_weights_and_metrics(self):
        weights = ds.class_weights({"a": 90, "b": 10, "c": 0}, ("a", "b", "c"))
        self.assertAlmostEqual(weights[0], 100 / (2 * 90))
        self.assertAlmostEqual(weights[1], 5.0)
        self.assertNotIn(2, weights)
        classes = ("sin_residuo", "plastico", "metal")
        matrix = ds.confusion_matrix([0, 0, 1, 1, 2], [0, 1, 1, 2, 2], 3)
        self.assertEqual(matrix, [[1, 1, 0], [0, 1, 1], [0, 0, 1]])
        metrics = ds.metrics_from_matrix(matrix, classes)
        self.assertAlmostEqual(metrics["exactitud"], 0.6)
        self.assertAlmostEqual(metrics["por_clase"]["plastico"]["precision"], 0.5)
        self.assertAlmostEqual(metrics["por_clase"]["plastico"]["recall"], 0.5)
        self.assertAlmostEqual(metrics["f1_macro"], (2 / 3 + 0.5 + 2 / 3) / 3)
        self.assertAlmostEqual(ds.residue_recall(matrix, classes), 1.0)
        self.assertIsNone(ds.residue_recall([[1, 0], [0, 1]], ("plastico", "metal")))


if __name__ == "__main__":
    unittest.main()
