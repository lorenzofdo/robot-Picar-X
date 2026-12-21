"""Informe H4 reproducible con registros JSONL sintéticos."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from robotica.session_report import SIN_DATOS, build_session_report, write_session_report


class SessionReportTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.session = Path(self.tmp.name)
        (self.session / "telemetria").mkdir()

    def write_jsonl(self, relative: str, entries: list[object]) -> None:
        path = self.session / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("\n".join(json.dumps(entry) if not isinstance(entry, str) else entry for entry in entries) + "\n",
                        encoding="utf-8")

    def test_aggregates_synthetic_session_and_ignores_corrupt_lines(self) -> None:
        self.write_jsonl("telemetria/mision.jsonl", [
            {"recorded_at": "2026-12-02T10:00:00+00:00", "exploracion": {"estado": "AVANZAR"},
             "distance_quality": "VALID", "odometria": {"x_cm": 0, "y_cm": 0},
             "obstaculo": {"vision_manda": True}, "local_decision": "INCIDENCIA",
             "api_report": {"decision": "INCIDENCIA", "latency_ms": 10}},
            "{no-json",
            {"recorded_at": "2026-12-02T10:00:10+00:00", "exploracion": {"estado": "ESQUIVAR"},
             "distance_state": "STALE", "odometria": {"x_cm": 3, "y_cm": 4},
             "local_decision": "OK", "api_report": {"decision": "INCIDENCIA", "latency_ms": 30}},
            {"recorded_at": "2026-12-02T10:00:20+00:00", "exploracion": {"estado": "ATASCADO"},
             "distance_state": "INVALID", "odometria": {"x_cm": 6, "y_cm": 8}},
            {"recorded_at": "2026-12-02T10:00:30+00:00", "exploracion": {"estado": "AVANZAR"},
             "distance_quality": "VALID", "odometria": {"x_cm": 9, "y_cm": 12}},
        ])
        self.write_jsonl("incidencias.jsonl", [
            {"event": "creada", "incident_id": "I-1", "created_at": "2026-12-02T10:00:01+00:00",
             "category": "plastic", "verdict_source": "local"},
            {"event": "estado", "incident_id": "I-1", "status": "retirada",
             "updated_at": "2026-12-02T10:00:21+00:00"},
        ])
        self.write_jsonl("incidencias_app.jsonl", [
            {"event": "aviso_recibido", "incident_id": "I-1", "recorded_at": "2026-12-02T10:00:06+00:00"},
        ])
        report = build_session_report(self.session)

        self.assertEqual(report["duracion_s"], 30.0)
        self.assertEqual(report["exploracion"]["porcentaje_tiempo"],
                         {"AVANZAR": 33.33, "ESQUIVAR": 33.33, "ATASCADO": 33.33})
        self.assertEqual(report["exploracion"]["esquivas"], 1)
        self.assertEqual(report["exploracion"]["atascos"], 1)
        self.assertEqual(report["exploracion"]["salidas_atasco"], 1)
        self.assertEqual(report["ultrasonido"], {"OK": 2, "RETENIDA": 1, "SIN_DATO": 1})
        self.assertEqual(report["vision_sobrescribe"], 1)
        self.assertEqual(report["incidencias"]["por_categoria"], {"plastic": 1})
        self.assertEqual(report["incidencias"]["por_verdict_source"], {"local": 1})
        self.assertEqual(report["acuerdo_local_api"], {"acuerdos": 1, "desacuerdos": 1})
        self.assertEqual(report["api_latencia_ms"], {"mediana": 20.0, "p95": 30.0, "muestras": 2})
        self.assertEqual(report["tiempo_hasta_reconocimiento_s"]["mediana"], 5.0)
        self.assertEqual(report["tiempo_hasta_recogida_s"]["mediana"], 20.0)
        self.assertEqual(report["distancia_estimada_cm"], 15.0)
        self.assertEqual(report["lineas_ilegibles"], 1)

    def test_missing_data_is_explicit_and_writes_both_formats(self) -> None:
        self.write_jsonl("telemetria/mision.jsonl", [{"recorded_at": "not-a-time"}])
        report = build_session_report(self.session)
        self.assertEqual(report["duracion_s"], SIN_DATOS)
        self.assertEqual(report["ultrasonido"], SIN_DATOS)
        self.assertEqual(report["distancia_estimada_cm"], SIN_DATOS)
        markdown, structured = write_session_report(self.session)
        self.assertTrue(markdown.is_file())
        self.assertTrue(structured.is_file())
        self.assertIn("SIN_DATOS", markdown.read_text(encoding="utf-8"))
        self.assertEqual(json.loads(structured.read_text(encoding="utf-8"))["duracion_s"], SIN_DATOS)

    def test_reads_incidents_inside_real_records_directory(self) -> None:
        self.write_jsonl("registros/incidencias.jsonl", [
            {"event": "creada", "incident_id": "I-2", "created_at": "2026-12-02T10:00:01+00:00",
             "category": "textil", "verdict_source": "local"},
        ])
        report = build_session_report(self.session)
        self.assertEqual(report["incidencias"]["por_categoria"], {"textil": 1})


if __name__ == "__main__":
    unittest.main()
