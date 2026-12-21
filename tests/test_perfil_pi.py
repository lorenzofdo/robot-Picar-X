from pathlib import Path
import importlib.util
import sys
import unittest


def tool():
    spec = importlib.util.spec_from_file_location("perfil_pi", Path("tools/perfil_pi.py"))
    module = importlib.util.module_from_spec(spec); sys.modules[spec.name] = module; spec.loader.exec_module(module)
    return module


class ProfileTests(unittest.TestCase):
    def test_percentiles_and_budget_verdict(self):
        report = tool().summarise({"paso": [1.0, 2.0, 3.0, 60.0]})
        self.assertEqual(report["paso"]["p50_ms"], 2.5)
        self.assertEqual(report["paso"]["veredicto"], "SUPERA_50MS")
