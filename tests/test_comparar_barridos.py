import importlib.util
from pathlib import Path
import unittest


def tool():
    spec = importlib.util.spec_from_file_location("comparar", Path("tools/comparar_barridos.py"))
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


class CompararBarridosTests(unittest.TestCase):
    def test_bootstrap_detecta_mejora_reproducible(self):
        before = {"escenarios": {"a": {"ejecuciones": [{"contactos": 8}, {"contactos": 7}]}}}
        after = {"escenarios": {"a": {"ejecuciones": [{"contactos": 2}, {"contactos": 1}]}}}
        result = tool().compare(before, after, metrics=("contactos",), samples=300, seed=4)
        report = result["a"]["contactos"]
        self.assertEqual(report["veredicto"], "MEJORA")
        self.assertLess(report["diferencia_media"], 0)

    def test_recomienda_mas_semillas_para_efecto_pequeno(self):
        self.assertGreater(tool().recommended_seeds(1.0, 8.0, 0.8), 2)
