import importlib.util
from pathlib import Path
import sys
import unittest


def tool():
    spec = importlib.util.spec_from_file_location("banco_dudas", Path("tools/banco_dudas.py"))
    module = importlib.util.module_from_spec(spec); sys.modules[spec.name] = module; spec.loader.exec_module(module)
    return module


class BancoDudasTests(unittest.TestCase):
    def test_ejecuta_tres_modos_y_cuenta_matriz(self):
        report = tool().run_bank()
        self.assertEqual(set(report), {"acierta", "falla", "caida"})
        self.assertEqual(sum(report["acierta"]["matriz"].values()), 3)
        self.assertGreater(report["caida"]["api_fallos"], 0)
