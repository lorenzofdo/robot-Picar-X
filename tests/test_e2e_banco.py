"""E2E del banco: busqueda simulada -> JSONL de search_telemetry -> tools/analizar_banco (sin hardware)."""

from __future__ import annotations

import importlib.util
import json
import unittest
from pathlib import Path

from robotica.search_sim import default_layout
from robotica.search_telemetry import SearchTelemetry
from test_e2e_busqueda import Sim


def analyzer():  # noqa: ANN201
    spec = importlib.util.spec_from_file_location("bank_e2e", Path(__file__).resolve().parents[1] / "tools" / "analizar_banco.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class BankE2ETests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.sim = Sim(default_layout(invalid_prob=0.3), max_s=120.0, stop_at_s=60.0)
        cls.path = cls.sim.base / "banco" / "banco_test.jsonl"
        cls.sim.kit["hooks"].telemetry = SearchTelemetry(cls.path, clock=cls.sim.clock)
        cls.sim.run()
        cls.tool = analyzer()
        cls.events = cls.tool.load_events(cls.path)

    def test_formato_y_parada_medida(self) -> None:
        self.assertTrue(self.sim.outcome.startswith("STOPPED:PANEL"), self.sim.outcome)
        rows = [json.loads(x) for x in self.path.read_text(encoding="utf-8").splitlines()]
        self.assertEqual(rows[-1]["event"], "fin")
        stops = [r for r in rows if r.get("event") == "parada"]
        self.assertEqual(len(stops), 1)
        self.assertGreaterEqual(stops[0]["stop_applied_at"], stops[0]["stop_requested_at"])
        self.assertTrue(all(isinstance(r["t"], float) for r in rows))
        self.assertLess(len(rows), 2000)  # acotado: cambios + latido, no un registro por ciclo
        self.assertIn("RETROCEDER", {r.get("action") for r in rows})
        self.assertTrue(all(r["speed"] < 0 for r in rows if r.get("action") == "RETROCEDER" and r["speed"]))

    def test_por_huella_sale_de_back_free_y_solo_en_marcha_atras(self) -> None:
        rows = [json.loads(x) for x in self.path.read_text(encoding="utf-8").splitlines()]
        for row in rows:
            if row.get("por_huella"):
                self.assertEqual(row.get("action"), "RETROCEDER", row)
            if row.get("action") == "RETROCEDER" and "por la huella" in str(row.get("reason", "")):
                self.assertTrue(row.get("por_huella"), row)

    def test_analizador_da_pasa(self) -> None:
        report = self.tool.analyse(self.events)
        self.assertEqual(report["veredicto"], "PASA", report)
        self.assertEqual(report["movimientos_con_precipicio"], [])
        self.assertEqual(len(report["latencias_parada_s"]), 1)

    def test_tramo_sintetico_de_1_5_s_no_pasa(self) -> None:
        events = list(self.events)
        last = events[-3]["t"]
        events += [{"t": last + 1, "action": "RETROCEDER", "speed": -0.2, "cliff": False},
                   {"t": last + 2.5, "action": "PARAR", "speed": 0.0, "cliff": False}]
        self.assertEqual(self.tool.analyse(sorted(events, key=lambda e: e["t"]))["veredicto"], "NO PASA")


if __name__ == "__main__":
    unittest.main()
