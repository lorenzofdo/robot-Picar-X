from __future__ import annotations

import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


def drill():
    spec = importlib.util.spec_from_file_location("simulacro_app", Path("tools/simulacro_app.py"))
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


class SimulacroAppTests(unittest.TestCase):
    def test_three_assignees_ack_and_collect_without_duplicates(self) -> None:
        with TemporaryDirectory() as directory:
            report = drill().run_drill(Path(directory), seed=4)
        self.assertEqual(report["incidents"], 3)
        self.assertEqual(report["duplicates"], 0)
        self.assertEqual(report["forbidden_collect_rejected"], 3)
        self.assertEqual(report["acknowledged"], 3)
        self.assertEqual(report["collected"], 3)

    def test_refuses_directory_with_real_incidents(self) -> None:
        tool = drill()
        with TemporaryDirectory() as directory:
            real = Path(directory) / "incidencias.jsonl"; real.write_text("real\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                tool.run_drill(Path(directory))
            self.assertEqual(real.read_text(encoding="utf-8"), "real\n")
            self.assertEqual(tool.main(["--salida", str(Path(directory) / "informe.json")]), 2)
            self.assertFalse((Path(directory) / "informe.json").exists())

    def test_main_uses_temp_dir_and_leaves_output_folder_clean(self) -> None:
        with TemporaryDirectory() as directory:
            out = Path(directory) / "informe.json"
            self.assertEqual(drill().main(["--salida", str(out)]), 0)
            self.assertEqual(sorted(p.name for p in Path(directory).iterdir()), ["informe.json"])
