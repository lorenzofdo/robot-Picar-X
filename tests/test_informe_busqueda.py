import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


def tool():
    spec = importlib.util.spec_from_file_location("informe_busqueda", Path("tools/informe_busqueda.py"))
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module); return module


class InformeBusquedaTests(unittest.TestCase):
    def test_creates_self_contained_html_from_synthetic_session(self):
        with TemporaryDirectory() as directory:
            root = Path(directory); (root / "telemetria").mkdir()
            (root / "telemetria" / "run.jsonl").write_text('{"recorded_at":"2026-01-01T00:00:00+00:00","x_cm":1,"y_cm":2,"estado":"AVANZAR"}\n{"recorded_at":"2026-01-01T00:00:01+00:00","motion_state":"HOLD"}\n{"recorded_at":"2026-01-01T00:00:03+00:00","incident_id":"i1","event":"creada"}\n', encoding="utf-8")
            (root / "robot_mapa.json").write_text('{"width_cm":100,"height_cm":100,"cell_cm":10,"cells":[[0,0,1],[10,0,-1]]}', encoding="utf-8")
            output = root / "informe.html"; summary = tool().build_report(root, output)
            text = output.read_text(encoding="utf-8")
            self.assertEqual(summary["incidents"], 1); self.assertEqual(summary["stopped_s"], 2.0)
            self.assertEqual(summary["coverage_pct"], 2.0); self.assertIn("<svg", text); self.assertNotIn("http://", text)
