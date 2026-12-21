"""Regresión: la deduplicación lee de verdad el registro y la búsqueda encuentra la calibración de velocidad."""

from __future__ import annotations

import os
import sys
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotica.incident_log import IncidentLog  # noqa: E402
from robotica.search_inspect import Inspector  # noqa: E402


class RecordedLocationsTests(unittest.TestCase):
    def test_lee_las_incidencias_pendientes_con_ubicacion(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            log = IncidentLog(Path(tmp) / "incidencias.jsonl")
            now = datetime(2026, 12, 3, 10, 0, tzinfo=timezone.utc)
            log.record(decision="INCIDENCIA", confidence=0.9, reason="prueba", station_id="BUSQUEDA", now=now,
                       location={"x_cm": 120.0, "y_cm": -30.0, "rumbo_deg": 15.0, "fuente": "estimada"})
            log.record(decision="INCIDENCIA", confidence=0.9, reason="sin ubicacion", station_id="BUSQUEDA", now=now)
            inspector = Inspector(photo_dir=Path(tmp), save_photo=lambda frame, path: None,
                                  classify_photo=lambda path: None, incident_log=log,
                                  zones=None, station_id="BUSQUEDA", monotonic=lambda: 0.0)
            self.assertEqual(inspector.recorded_locations(), [(120.0, -30.0, 15.0)])


class SpeedCalibrationTests(unittest.TestCase):
    def test_busca_en_datos_como_la_mision(self) -> None:
        from robotica import search_cli
        with tempfile.TemporaryDirectory() as tmp:
            old = os.getcwd()
            os.chdir(tmp)
            try:
                Path("datos").mkdir()
                Path("datos/velocidad_robot.txt").write_text("12.5\n", encoding="utf-8")
                calibration = search_cli._speed_calibration(Path(tmp) / "otra")
            finally:
                os.chdir(old)
        self.assertAlmostEqual(calibration.reference_cm_s, 12.5)


if __name__ == "__main__":
    unittest.main()
