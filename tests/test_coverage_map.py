"""Pruebas de comportamiento del mapa de cobertura de H4."""

import json
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotica.coverage_map import build_coverage, main, render_svg


class CoverageMapTests(unittest.TestCase):
    def _zones(self) -> dict[str, object]:
        return {
            "mapa": {"ancho_cm": 40, "alto_cm": 30},
            "zonas": [
                {"id": "A", "nombre": "Zona A", "x_cm": 0, "y_cm": 0,
                 "ancho_cm": 20, "alto_cm": 30},
                {"id": "B", "nombre": "Zona B", "x_cm": 20, "y_cm": 0,
                 "ancho_cm": 20, "alto_cm": 30},
            ],
        }

    def test_celdas_de_diez_cm_y_porcentaje_por_zona(self) -> None:
        telemetry = [
            {"odometria": {"x_cm": 5, "y_cm": 5}},
            {"odometria": {"x_cm": 15, "y_cm": 5}},
            {"odometria": {"x_cm": 25, "y_cm": 5}, "exploracion": {"estado": "ESQUIVAR"}},
            {"odometria": {"x_cm": 25, "y_cm": 15}, "exploracion": {"estado": "ATASCADO"}},
        ]
        result = build_coverage(telemetry, [], self._zones())

        self.assertEqual(result.cell_cm, 10)
        self.assertEqual(result.visited_cells, frozenset({(0, 0), (1, 0), (2, 0), (2, 1)}))
        self.assertAlmostEqual(result.zone_percentages["A"], 100 / 3)
        self.assertAlmostEqual(result.zone_percentages["B"], 100 / 3)
        self.assertEqual(len(result.avoidance_points), 1)
        self.assertEqual(len(result.stuck_points), 1)

    def test_recorta_coordenadas_fuera_del_mapa_y_svg_es_xml(self) -> None:
        result = build_coverage(
            [{"odometry": {"x": -4, "y": 99}}, {"pose": {"x_cm": 99, "y_cm": -4}}],
            [{"incident_id": "I-1", "status": "retirada", "x_cm": 999, "y_cm": -3,
              "category": "plastico"}], self._zones())
        svg = render_svg(result)

        ET.fromstring(svg)
        self.assertEqual(result.route[0], (0.0, 30.0))
        self.assertEqual(result.route[1], (40.0, 0.0))
        self.assertEqual(result.incidents[0].x_cm, 40.0)
        self.assertEqual(result.incidents[0].y_cm, 0.0)
        self.assertIn("Posición estimada (odometría)", svg)

    def test_sin_datos_da_aviso_y_cli_escribe_svg(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            zones = root / "zonas.json"
            output = root / "mapa.svg"
            zones.write_text(json.dumps(self._zones()), encoding="utf-8")

            self.assertIn("SIN DATOS", render_svg(build_coverage([], [], self._zones())))
            code = main(["--sesion", str(root), "--zonas", str(zones), "--salida", str(output)])

            self.assertEqual(code, 0)
            self.assertTrue(output.is_file())
            ET.parse(output)
