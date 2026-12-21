"""Inventario del dataset: origen, licencia y huella a partir de los nombres de archivo."""

from __future__ import annotations

import csv
import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import dataset_manifest as dm  # noqa: E402


class ClassifyNameTests(unittest.TestCase):
    def test_sources_from_project_naming(self):
        cases = {
            ("plastico", "realwaste_plastic_Plastic_12.jpg"): ("realwaste", None),
            ("vidrio", "trashnet_glass_glass12.jpg"): ("trashnet", None),
            ("plastico", "plastico_rw-plastic-plastic-12_paste3.jpg"): ("composicion", "realwaste"),
            ("vidrio", "vidrio_own-trashnet-glass-glass12_paste1.jpg"): ("composicion", "trashnet"),
            ("metal", "metal_own-lata-2_paste0.jpg"): ("composicion", "propia"),
            ("sin_residuo", "sin_residuo_fondo-wood-floor_paste4.jpg"): ("fondo", None),
            ("sin_residuo", "sin_residuo_suelo-01_20261119T183000_001.jpg"): ("propia", None),
            ("metal", "IMG_1234.jpg"): ("desconocido", None),
            ("metal", "metal_lata_2026_1.jpg"): ("desconocido", None),
        }
        for (cls, name), expected in cases.items():
            with self.subTest(archivo=name):
                self.assertEqual(dm.classify_name(cls, name)[:2], expected)

    def test_groups(self):
        self.assertEqual(dm.classify_name("sin_residuo", "sin_residuo_suelo-01_20261119T183000_001.jpg")[2], "suelo-01")
        self.assertEqual(dm.classify_name("metal", "metal_own-lata-2_paste0.jpg")[2], "own-lata-2")


class ManifestTests(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.root = Path(self._dir.name) / "dataset"
        self.out = Path(self._dir.name) / "salida"
        self.files = {
            "plastico/realwaste_plastic_Plastic_1.jpg": b"a",
            "plastico/plastico_rw-plastic-1_paste0.jpg": b"b",
            "sin_residuo/sin_residuo_suelo-01_20261119T183000_001.jpg": b"c",
            "sin_residuo/sin_residuo_fondo-wood_paste0.jpg": b"d",
            "vidrio/trashnet_glass_glass1.jpg": b"e",
        }
        for rel, data in self.files.items():
            path = self.root / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        (self.root / "vegetation").mkdir()
        (self.root / "plastico" / "ATTRIBUTION.txt").write_text("x")

    def tearDown(self):
        self._dir.cleanup()

    def run_main(self):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = dm.main(["--dataset", str(self.root), "--salida", str(self.out)])
        return code, out.getvalue(), err.getvalue()

    def test_manifest_counts_licenses_and_ignores_non_images(self):
        entries, warnings = dm.build_manifest(self.root)
        self.assertEqual(len(entries), 5)
        self.assertTrue(any("vegetation" in w for w in warnings))
        by_name = {e.file_name: e for e in entries}
        self.assertEqual(by_name["realwaste_plastic_Plastic_1.jpg"].license, "CC BY 4.0")
        self.assertEqual(by_name["plastico_rw-plastic-1_paste0.jpg"].license, "objeto CC BY 4.0; fondo CC0")
        self.assertEqual(by_name["trashnet_glass_glass1.jpg"].license, "MIT")
        summary = dm.summarize(entries)
        self.assertTrue(summary["requiere_atribucion_realwaste"])
        self.assertEqual(summary["por_clase_y_origen"]["sin_residuo"], {"propia": 1, "fondo": 1})
        self.assertEqual(summary["origen_desconocido"], [])

    def test_fingerprint_changes_when_one_photo_changes(self):
        before = dm.fingerprint(dm.build_manifest(self.root)[0])
        self.assertEqual(before, dm.fingerprint(dm.build_manifest(self.root)[0]))
        (self.root / "vidrio" / "trashnet_glass_glass1.jpg").write_bytes(b"cambiada")
        self.assertNotEqual(before, dm.fingerprint(dm.build_manifest(self.root)[0]))

    def test_duplicates_are_counted(self):
        (self.root / "vidrio" / "trashnet_glass_glass2.jpg").write_bytes(b"e")
        self.assertEqual(dm.summarize(dm.build_manifest(self.root)[0])["fotos_repetidas_mismo_contenido"], 1)

    def test_main_writes_outputs_and_succeeds(self):
        code, out, _ = self.run_main()
        self.assertEqual(code, 0)
        rows = list(csv.DictReader((self.out / "manifiesto.csv").open(encoding="utf-8")))
        self.assertEqual(len(rows), 5)
        self.assertTrue(all(len(r["sha256"]) == 64 for r in rows))
        data = json.loads((self.out / "resumen.json").read_text(encoding="utf-8"))
        self.assertEqual(data["fotos"], 5)
        self.assertIn("Huella del dataset", out)

    def test_unknown_origin_fails(self):
        (self.root / "metal").mkdir()
        (self.root / "metal" / "IMG_0001.jpg").write_bytes(b"z")
        code, _, err = self.run_main()
        self.assertEqual(code, 1)
        self.assertIn("metal/IMG_0001.jpg", err)

    def test_missing_or_empty_dataset(self):
        self.assertEqual(dm.main(["--dataset", str(self.root / "no"), "--salida", str(self.out)]), 2)
        empty = Path(self._dir.name) / "vacio"
        empty.mkdir()
        with redirect_stderr(io.StringIO()):
            self.assertEqual(dm.main(["--dataset", str(empty), "--salida", str(self.out)]), 2)


if __name__ == "__main__":
    unittest.main()
