"""Informe de misión: un registro de incidencias ilegible se dice, no se convierte en «0 incidencias»."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robotica.incident_log import IncidentLog
from robotica.mission_report import build_summary, collect_mission, render_html


class RegistroIlegibleTests(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "secreto-ruta" / "incidencias.jsonl"
        self.path.parent.mkdir()

    def collect(self):
        return collect_mission(None, mission_id="M1", outcome="ROUTE_COMPLETED", simulated=True,
                               incidents_path=self.path)

    def test_error_al_leer_se_informa_con_motivo_sin_ruta(self) -> None:
        self.path.write_text("{}\n", encoding="utf-8")
        error = PermissionError(13, "Permission denied", str(self.path))
        with patch.object(IncidentLog, "load", side_effect=error):
            data = self.collect()
        problema = data["summary"]["registro_incidencias"]
        self.assertTrue(problema.startswith("registro ilegible: "), problema)
        self.assertIn("PermissionError", problema)
        self.assertNotIn("secreto-ruta", problema)
        resumen = build_summary(data)
        self.assertEqual(resumen["registro_incidencias"], problema)
        html = render_html(data)
        self.assertIn("registro ilegible", html)
        self.assertNotIn("Sin incidencias registradas en esta misión.", html)

    def test_lineas_ilegibles_se_cuentan(self) -> None:
        self.path.write_text("esto no es json\n{\"event\": \"raro\"}\n", encoding="utf-8")
        data = self.collect()
        self.assertIn("registro ilegible: 2 línea(s)", data["summary"]["registro_incidencias"])

    def test_registro_sano_no_anade_campo(self) -> None:
        data = self.collect()  # el archivo no existe: no hay incidencias, sin problema
        self.assertNotIn("registro_incidencias", data["summary"])
        self.assertNotIn("registro_incidencias", build_summary(data))
        self.assertIn("Sin incidencias registradas en esta misión.", render_html(data))
        json.dumps(build_summary(data))


if __name__ == "__main__":
    unittest.main()
