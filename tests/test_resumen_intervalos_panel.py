"""Pruebas de tools/resumen_intervalos_panel.py (formato de web_panel.handle_intervals)."""

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import resumen_intervalos_panel as rip  # noqa: E402


def lote(n=10, p50=500.0, p95=800.0, maximo=900.0, perdidas=0):
    return {"recibido_en": "2026-12-10T10:00:00+01:00", "instance_id": "x", "n": n, "media_ms": p50,
            "p50_ms": p50, "p95_ms": p95, "max_ms": maximo, "perdidas": perdidas, "nominal_ms": 500}


class ResumenIntervalosTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="riv")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)

    def archivo(self, lineas):
        ruta = self.tmp / "mision_1_panel_intervalos.jsonl"
        ruta.write_text("\n".join(l if isinstance(l, str) else json.dumps(l) for l in lineas) + "\n",
                        encoding="utf-8")
        return ruta

    def ejecutar(self, *args):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            codigo = rip.main(list(args))
        return codigo, out.getvalue(), err.getvalue()

    def test_pasa_si_el_maximo_es_exactamente_1000(self):
        ruta = self.archivo([lote(p95=700, maximo=900), lote(p95=1000, maximo=1000)])
        codigo, texto, _ = self.ejecutar("--archivo", str(ruta))
        self.assertEqual(codigo, 0)
        self.assertIn("n: 20", texto)
        self.assertIn("p95: 1000", texto)
        self.assertIn("máximo: 1000", texto)
        self.assertIn("≤1 s: PASA", texto)

    def test_no_pasa_si_un_intervalo_supera_1000_aunque_p95_sea_inferior(self):
        ruta = self.archivo([lote(p95=700), lote(p95=800, maximo=1000.1)])
        codigo, texto, _ = self.ejecutar("--archivo", str(ruta))
        self.assertEqual(codigo, 1)
        self.assertIn("p95: 800", texto)
        self.assertIn("máximo: 1000.1", texto)
        self.assertIn("≤1 s: NO PASA", texto)

    def test_cero_muestras_es_inconcluso_y_muestra_las_perdidas(self):
        ruta = self.archivo([lote(n=0, p50=0, p95=0, maximo=0, perdidas=4)])
        codigo, texto, _ = self.ejecutar("--archivo", str(ruta))
        self.assertEqual(codigo, 2)
        self.assertIn("n: 0", texto)
        self.assertIn("pérdidas: 4", texto)
        self.assertIn("≤1 s: INCONCLUSO", texto)
        self.assertNotIn("p95: 0", texto)

    def test_p50_es_la_mediana_de_las_p50_de_lotes(self):
        ruta = self.archivo([lote(p50=100), lote(p50=300), lote(p50=200)])
        _, texto, _ = self.ejecutar("--archivo", str(ruta))
        self.assertIn("p50: 200", texto)

    def test_ignora_lineas_invalidas_y_lotes_vacios(self):
        ruta = self.archivo(["no es json", "[1]", {"n": 1}, lote(n=0, p50=0, p95=0, maximo=0, perdidas=3), lote()])
        codigo, texto, _ = self.ejecutar("--archivo", str(ruta))
        self.assertEqual(codigo, 0)
        self.assertIn("n: 10", texto)
        self.assertIn("pérdidas: 3", texto)

    def test_sin_lotes_validos_o_archivo_ausente(self):
        codigo, _, err = self.ejecutar("--archivo", str(self.tmp / "no.jsonl"))
        self.assertEqual(codigo, 2)
        self.assertIn("No existe", err)
        codigo, _, err = self.ejecutar("--archivo", str(self.archivo(["basura"])))
        self.assertEqual(codigo, 2)
        self.assertIn("sin lotes válidos", err)

    def test_bool_y_nan_no_son_lotes_validos(self):
        malo = lote(); malo["n"] = True
        ruta = self.archivo([malo, '{"n": 5, "p50_ms": NaN, "p95_ms": 1, "max_ms": 1, "perdidas": 0}'])
        codigo, _, err = self.ejecutar("--archivo", str(ruta))
        self.assertEqual(codigo, 2)


if __name__ == "__main__":
    unittest.main()
