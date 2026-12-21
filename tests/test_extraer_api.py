"""Pruebas de tools/extraer_api.py con registros en el formato real de ApiReportLog."""

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import extraer_api as ea  # noqa: E402

CLAVE = "sk-secreto-1234567890abcdef"


def entrada(mision, n, **extra):
    datos = {
        "logged_at": f"2026-12-01T10:00:{n:02d}+00:00", "sent_at": f"2026-12-01T10:00:{n:02d}.5+00:00",
        "created_at": "2026-12-01T10:00:00+00:00", "station_id": "BAHIA-1", "distance_cm": 14.5,
        "local_category": "botella", "distance_observed_at": "2026-12-01T10:00:00+00:00",
        "image_sha256": "ab" * 32, "image_size_bytes": 100, "media_type": "image/jpeg",
        "prompt": "p", "state": "AVAILABLE", "reason": "OK", "latency_ms": 812.3,
        "report": {"observacion": f"obs {n}", "riesgo": "BAJO", "recomendacion": "nada"},
        "raw_excerpt": None, "response_text": None, "mission_id": mision, "round": 1,
        "photo_index": 0, "photo_name": "f.jpg", "attempt": 1, "provider": "gemini", "model": "modelo-x",
    }
    datos.update(extra)
    return json.dumps(datos, ensure_ascii=False, sort_keys=True)


class ExtraerApiTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="ea")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.reg = self.tmp / "informes_api.jsonl"

    def escribir(self, lineas):
        self.reg.write_text("\n".join(lineas) + "\n", encoding="utf-8")

    def ejecutar(self, *args):
        salida, errores = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(salida), contextlib.redirect_stderr(errores):
            codigo = ea.main(list(args))
        return codigo, salida.getvalue(), errores.getvalue()

    def generar(self, *extra):
        destino = self.tmp / "api.md"
        codigo, _, errores = self.ejecutar("--registro", str(self.reg), "--salida", str(destino), *extra)
        self.assertEqual(codigo, 0, errores)
        return destino.read_text(encoding="utf-8")

    def test_campos_pedidos_en_markdown(self):
        self.escribir([entrada("m1", 1)])
        texto = self.generar()
        for esperado in ("2026-12-01T10:00:01+00:00", "2026-12-01T10:00:01.5+00:00", "modelo-x", "gemini",
                         "812.3", "14.5", "AVAILABLE", "obs 1", "BAJO", "nada"):
            self.assertIn(esperado, texto)

    def test_evidencia_exige_dos_fotos_distintas_y_respuestas_reales(self):
        rows = [entrada("m1", 1), entrada("m1", 2),
                entrada("m1", 3, image_sha256="cc"*32, state="API_NO_DISPONIBLE"),
                entrada("m1", 4, image_sha256="dd"*32, reason="FALLO_FORZADO_ENSAYO"),
                entrada("m1", 6, image_sha256="ff"*32, distance_cm=None)]
        self.escribir(rows)
        args = ("--registro", str(self.reg), "--salida", str(self.tmp / "x.md"), "--mision", "m1",
                "--evidencia-h4")
        self.assertEqual(self.ejecutar(*args)[0], 2)
        self.escribir(rows + [entrada("m1", 5, image_sha256="ef"*32)])
        text = self.generar("--mision", "m1", "--evidencia-h4")
        self.assertIn("ef"*32, text)
        self.assertIn("obs 2", text)
        self.assertNotIn("obs 1", text)
        self.assertNotIn("obs 4", text)

    def test_filtra_por_mision_y_toma_las_n_ultimas(self):
        self.escribir([entrada("m1", 1), entrada("m2", 2), entrada("m1", 3), entrada("m1", 4)])
        texto = self.generar("--mision", "m1", "--n", "2")
        self.assertNotIn("obs 1", texto)
        self.assertNotIn("obs 2", texto)
        self.assertIn("obs 3", texto)
        self.assertIn("obs 4", texto)

    def test_fallo_sin_informe_muestra_estado_y_razon(self):
        self.escribir([entrada("m1", 1, state="UNAVAILABLE", reason="TIMEOUT", report=None, latency_ms=8000.0)])
        texto = self.generar()
        self.assertIn("UNAVAILABLE", texto)
        self.assertIn("TIMEOUT", texto)

    def test_no_filtra_claves_en_el_markdown(self):
        self.escribir([entrada("m1", 1, report={
            "observacion": f"usa api_key={CLAVE} aqui", "riesgo": "BAJO", "recomendacion": "x"},
            raw_excerpt=f"Authorization: Bearer {CLAVE}")])
        texto = self.generar()
        self.assertNotIn(CLAVE, texto)

    def test_lineas_corruptas_se_saltan_con_aviso(self):
        self.escribir(["{no json", entrada("m1", 1), "[1,2]"])
        destino = self.tmp / "api.md"
        codigo, _, errores = self.ejecutar("--registro", str(self.reg), "--salida", str(destino))
        self.assertEqual(codigo, 0)
        self.assertIn("AVISO", errores)
        self.assertIn("obs 1", destino.read_text(encoding="utf-8"))

    def test_errores_devuelven_2(self):
        destino = str(self.tmp / "api.md")
        self.assertEqual(self.ejecutar("--registro", str(self.tmp / "no.jsonl"), "--salida", destino)[0], 2)
        self.escribir([entrada("m1", 1)])
        self.assertEqual(self.ejecutar("--registro", str(self.reg), "--mision", "otra", "--salida", destino)[0], 2)
        self.assertEqual(self.ejecutar("--registro", str(self.reg), "--n", "0", "--salida", destino)[0], 2)

    def test_barra_vertical_en_texto_no_rompe_tabla(self):
        self.escribir([entrada("m1", 1, report={"observacion": "a|b", "riesgo": "BAJO", "recomendacion": "c"})])
        self.assertIn("a/b", self.generar())


if __name__ == "__main__":
    unittest.main()
