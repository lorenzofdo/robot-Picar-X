import importlib.util
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest



def tool():
    spec = importlib.util.spec_from_file_location("limpiar_datos", Path("tools/limpiar_datos.py"))
    module = importlib.util.module_from_spec(spec); sys.modules[spec.name] = module; spec.loader.exec_module(module)
    return module


class CleanupDataTests(unittest.TestCase):
    def test_never_archives_active_files(self):
        with TemporaryDirectory() as directory:
            root = Path(directory) / "datos"; root.mkdir(); (root / "old.jsonl").write_text("x"); (root / "robot_estado.json").write_text("{}")
            cleaner = tool(); planned = cleaner.plan(root, root.parent / "archive.tar.gz")
            self.assertEqual([item.name for item in planned.files], ["old.jsonl"])
            self.assertEqual(cleaner.apply(planned, root), 1); self.assertTrue(planned.archive.is_file())
