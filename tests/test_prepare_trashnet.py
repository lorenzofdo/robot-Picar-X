from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import prepare_trashnet  # noqa: E402


class PrepareTrashnetTests(unittest.TestCase):
    def test_maps_classes_ignores_junk_and_is_idempotent(self):
        with tempfile.TemporaryDirectory() as tmp:
            zip_path = Path(tmp) / "dataset-resized.zip"
            with zipfile.ZipFile(zip_path, "w") as archive:
                archive.writestr("dataset-resized/paper/paper1.jpg", b"a")
                archive.writestr("dataset-resized/cardboard/cardboard1.jpg", b"b")
                archive.writestr("dataset-resized/trash/trash1.jpg", b"c")
                archive.writestr("__MACOSX/dataset-resized/glass/._glass1.jpg", b"x")
                archive.writestr("dataset-resized/unknown/x.jpg", b"x")
                archive.writestr("dataset-resized/glass/notes.txt", b"x")
            destination = Path(tmp) / "out"
            first = prepare_trashnet.prepare(zip_path, destination)
            second = prepare_trashnet.prepare(zip_path, destination)
            self.assertEqual(first, {"carton_papel": 2, "otros_residuos": 1})
            self.assertEqual(first, second)
            self.assertTrue((destination / "carton_papel" / "trashnet_paper_paper1.jpg").is_file())
            self.assertEqual(len(list((destination / "carton_papel").iterdir())), 2)
            self.assertIn("MIT", (destination / "ATTRIBUTION.txt").read_text(encoding="utf-8"))

    def test_missing_zip_fails_cleanly(self):
        self.assertEqual(prepare_trashnet.main(["--zip", "no-existe.zip", "--destino", "x"]), 2)


if __name__ == "__main__":
    unittest.main()
