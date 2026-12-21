"""Página de la app de incidencias: sin recursos externos, sin innerHTML ni eval, scripts válidos."""

import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from robotica.incident_app_page import PAGE_HTML


class PageTests(unittest.TestCase):
    def test_no_external_resources(self):
        self.assertNotRegex(PAGE_HTML, r"https?://")
        tags = re.findall(r"<(?:img|script|link|iframe|a)\b[^>]*>", PAGE_HTML)
        for tag in tags:
            self.assertNotRegex(tag, r"\s(?:src|href)\s*=")

    def test_note_placeholder_warns_about_personal_data(self):
        self.assertIn("sin datos personales", PAGE_HTML)

    def test_page_shows_when_there_are_more_incidents_and_uses_has_photo(self):
        self.assertIn("hay_mas", PAGE_HTML)
        self.assertIn('id="more"', PAGE_HTML)
        self.assertIn("has_photo", PAGE_HTML)
        self.assertNotIn("item.photo_sha256", PAGE_HTML)

    def test_no_dangerous_sinks(self):
        for forbidden in ("innerHTML", "outerHTML", "insertAdjacentHTML", "eval(", "document.write",
                          "new Function"):
            self.assertNotIn(forbidden, PAGE_HTML)

    def test_routes_and_header_present(self):
        for route in ("/api/yo", "/api/mapa", "/api/incidencias", "/api/foto", "'/api/' + path"):
            self.assertIn(route, PAGE_HTML)
        for name in ("aviso", "recogida", "descartar"):
            self.assertIn(name, PAGE_HTML)
        for needle in ("X-App-Token", "replaceState", "AbortController", "navigator.vibrate", "odometría",
                       "Abre el enlace con tu clave personal"):
            self.assertIn(needle, PAGE_HTML)
        for tab in ("Mis asignadas", "Todas", "Pendientes", "Cerradas"):
            self.assertIn(tab, PAGE_HTML)

    def test_search_map_and_header_stats(self):
        self.assertIn('<svg id="map"', PAGE_HTML)
        for needle in ("/api/mapa_busqueda", "explorado", "recuperaciones", "ultrasonido_degradado",
                       "bateria", 'id="stats"', "createElementNS", "target", "AVISO_RECIBIDO"):
            self.assertIn(needle, PAGE_HTML)

    @unittest.skipUnless(shutil.which("node"), "node no está instalado")
    def test_inline_scripts_are_valid_javascript(self):
        scripts = re.findall(r"<script>(.*?)</script>", PAGE_HTML, re.S)
        self.assertTrue(scripts)
        with tempfile.TemporaryDirectory() as tmp:
            for n, code in enumerate(scripts):
                path = Path(tmp) / f"s{n}.js"
                path.write_text(code, encoding="utf-8")
                done = subprocess.run(["node", "--check", str(path)], capture_output=True, text=True,
                                      timeout=30)
                self.assertEqual(done.returncode, 0, done.stderr)


if __name__ == "__main__":
    unittest.main()
