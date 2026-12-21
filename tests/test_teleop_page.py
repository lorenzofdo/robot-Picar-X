"""Tests de la página del mando móvil (HTML estático)."""

import os
import re
import shutil
import subprocess
import tempfile
import unittest

from robotica.teleop_page import PAGE_HTML

ROUTES = (
    "/api/mando",
    "/api/camara",
    "/api/parada",
    "/api/rearmar",
    "/api/inspeccionar",
    "/api/fotograma",
    "/api/estado",
    "/api/inspeccion/foto",
)


class TeleopPageTest(unittest.TestCase):
    def test_es_documento_html(self) -> None:
        self.assertIsInstance(PAGE_HTML, str)
        self.assertTrue(PAGE_HTML.startswith("<!DOCTYPE html>"))
        self.assertIn('name="viewport"', PAGE_HTML)
        self.assertIn('lang="es"', PAGE_HTML)

    def test_sin_recursos_externos_ni_patrones_inseguros(self) -> None:
        for prohibido in ("http://", "https://", "innerHTML", "eval(", "document.write", "<link", "src=\"//"):
            self.assertNotIn(prohibido, PAGE_HTML, prohibido)

    def test_contiene_rutas_y_token(self) -> None:
        for ruta in ROUTES:
            self.assertIn(ruta, PAGE_HTML, ruta)
        self.assertIn("X-Panel-Token", PAGE_HTML)
        self.assertIn("clave", PAGE_HTML)
        self.assertIn("replaceState", PAGE_HTML)

    def test_envia_cero_al_soltar_y_al_ocultar(self) -> None:
        self.assertRegex(PAGE_HTML, r"sendDrive\(0,\s*0\)")
        for evento in ("visibilitychange", "pagehide", "blur"):
            self.assertIn(evento, PAGE_HTML)
        self.assertIn("pointerup", PAGE_HTML)
        self.assertIn("pointercancel", PAGE_HTML)

    def test_cuerpo_de_mando_y_cliente(self) -> None:
        for campo in ("acelerador", "direccion", "velocidad", "cliente"):
            self.assertIn(campo, PAGE_HTML)

    def test_cada_orden_lleva_seq_creciente(self) -> None:
        self.assertRegex(PAGE_HTML, r"seq:\s*\+\+\w+")  # contador por cliente, sube en cada envío
        self.assertRegex(PAGE_HTML, r"\bseq\s*=\s*0\b")

    def test_parada_y_accesibilidad(self) -> None:
        self.assertIn('id="parada"', PAGE_HTML)
        self.assertIn('aria-label="PARADA', PAGE_HTML)
        self.assertIn("SIN CONEXI", PAGE_HTML)
        self.assertIn("?clave=", PAGE_HTML)

    def test_sintaxis_js_con_node(self) -> None:
        node = shutil.which("node")
        if node is None:
            self.skipTest("node no está en el PATH")
        scripts = re.findall(r"<script>(.*?)</script>", PAGE_HTML, re.S)
        self.assertTrue(scripts)
        with tempfile.TemporaryDirectory() as tmp:
            for n, code in enumerate(scripts):
                ruta = os.path.join(tmp, f"s{n}.js")
                with open(ruta, "w", encoding="utf-8") as f:
                    f.write(code)
                res = subprocess.run(
                    [node, "--check", ruta], capture_output=True, text=True, timeout=30
                )
                self.assertEqual(res.returncode, 0, res.stderr)


if __name__ == "__main__":
    unittest.main()
