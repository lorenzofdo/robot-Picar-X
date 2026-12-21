import importlib.util
from pathlib import Path
import unittest

def tool():
    spec=importlib.util.spec_from_file_location("bank", Path("tools/analizar_banco.py")); mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod); return mod

class BankTests(unittest.TestCase):
    def test_rejects_long_reverse_and_cliff_motion(self):
        report=tool().analyse([{ "t":0,"action":"RETROCEDER","speed":.2},{"t":2,"action":"AVANZAR","speed":.2,"cliff":"left"}])
        self.assertEqual(report["veredicto"], "NO PASA"); self.assertEqual(report["movimientos_con_precipicio"],[2])

    def test_accepts_short_safe_span(self):
        events=[{"t":0,"action":"RETROCEDER","speed":.2,"cliff":None},
                {"t":.5,"action":"PARAR","speed":0,"cliff":None,"stop_requested_at":.4,"stop_applied_at":.45}]
        self.assertEqual(tool().analyse(events)["veredicto"],"PASA")

    def test_missing_critical_fields_is_incomplete_not_pass(self):
        report=tool().analyse([{ "t":0,"action":"RETROCEDER","speed":.2},{"t":.5,"action":"PARAR","speed":0}])
        self.assertEqual(report["veredicto"],"INCOMPLETO")
        self.assertEqual(tool().analyse([])["veredicto"],"INCOMPLETO")

    def test_rejects_three_reverse_spans_in_same_window_and_reports_missing_data(self):
        events = [{"t": 0, "action": "RETROCEDER", "speed": .2}, {"t": 1, "action": "PARAR", "speed": 0},
                  {"t": 2, "action": "RETROCEDER", "speed": .2}, {"t": 3.5, "action": "PARAR", "speed": 0},
                  {"t": 4, "action": "RETROCEDER", "speed": .2}, {"t": 5, "action": "PARAR", "speed": 0}]
        report = tool().analyse(events)
        self.assertEqual(report["veredicto"], "NO PASA")
        self.assertGreater(report["retroceso_max_40s"], 3)
        self.assertIn("cliff", report["campos_faltantes"])
