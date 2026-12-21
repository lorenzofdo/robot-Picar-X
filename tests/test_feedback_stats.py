"""Pruebas de estadísticas de feedback humano sobre incidencias."""

import tempfile
import unittest
from pathlib import Path

from robotica.feedback_stats import INSUFFICIENT, build_feedback_stats, read_jsonl, write_feedback_stats


class FeedbackStatsTests(unittest.TestCase):
    def test_calcula_precision_acuerdo_y_umbrales(self) -> None:
        incidents = [
            {"event": "creada", "incident_id": "A", "category": "plastico", "confidence": 0.9,
             "verdict_source": "CONJUNTA", "local_decision": "INCIDENCIA", "api_decision": "INCIDENCIA"},
            {"event": "creada", "incident_id": "B", "category": "plastico", "confidence": 0.2,
             "verdict_source": "LOCAL", "local_decision": "INCIDENCIA", "api_decision": "OK"},
        ]
        app = [{"incident_id": "A", "status": "retirada"}, {"incident_id": "B", "status": "descartada"}]
        report = build_feedback_stats(incidents, app, minimum_samples=2)
        self.assertEqual(report["evaluadas"], 2)
        self.assertEqual(report["precision_por_categoria"]["plastico"], {"precision": 0.5, "n": 2})
        self.assertEqual(report["acuerdo_local_api"]["acuerdos"], 1)
        self.assertEqual(report["acuerdo_local_api"]["desacuerdos"], 1)
        self.assertEqual(report["recomendacion_umbrales"], {"low": 0.2, "high": 0.9, "n": 2})

    def test_no_inventa_estadistica_ni_falla_con_jsonl_roto(self) -> None:
        report = build_feedback_stats([], [], minimum_samples=3)
        self.assertEqual(report["recomendacion_umbrales"], f"{INSUFFICIENT} (n=0)")
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "incidencias.jsonl"
            path.write_text('{"event":"creada"}\n{roto}\n', encoding="utf-8")
            items, broken = read_jsonl(path)
            self.assertEqual(len(items), 1)
            self.assertEqual(broken, 1)
            markdown, structured = write_feedback_stats(report, Path(temporary))
            self.assertTrue(markdown.is_file())
            self.assertTrue(structured.is_file())

    def test_no_recomienda_umbrales_solapados(self) -> None:
        incidents = [{"event": "creada", "incident_id": "A", "confidence": .9},
                     {"event": "creada", "incident_id": "B", "confidence": .8}]
        app = [{"incident_id": "A", "status": "descartada"}, {"incident_id": "B", "status": "retirada"}]
        report = build_feedback_stats(incidents, app, minimum_samples=2)
        self.assertTrue(report["recomendacion_umbrales"].startswith(INSUFFICIENT))


if __name__ == "__main__":
    unittest.main()
