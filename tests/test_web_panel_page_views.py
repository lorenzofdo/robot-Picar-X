"""Panel: interruptor Frente/Varias y carrusel de vistas por examen (solo HTML/JS embebido)."""

import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from robotica.web_panel_page import PAGE_HTML


def _script() -> str:
    match = re.search(r"<script>(.*?)</script>", PAGE_HTML, re.S)
    assert match is not None
    return match.group(1)


class PanelViewsPageTest(unittest.TestCase):
    def test_switch_elements_and_routes(self) -> None:
        for fragment in (
            'id="vistas_caja"',
            'id="vistas_frente"',
            'id="vistas_varias"',
            "/api/vistas_frente",
            "/api/vistas_varias",
            "views_mode",
            "available === true",
        ):
            self.assertIn(fragment, PAGE_HTML)

    def test_switch_hidden_by_default(self) -> None:
        self.assertRegex(PAGE_HTML, r'id="vistas_caja"[^>]*\bhidden\b')

    def test_carousel_pieces(self) -> None:
        for fragment in (
            "car_pose",
            "car_pts",
            "car_ref",
            "ref. suelo",
            "floor_reference",
            "touchstart",
            "touchend",
            "Vista anterior",
            "Vista siguiente",
            "carIdx",
            "arr(x.views)",
        ):
            self.assertIn(fragment, PAGE_HTML)

    def test_photos_use_cached_lazy_loader(self) -> None:
        self.assertIn("setThumb(img, v.photo)", PAGE_HTML)
        self.assertIn("/api/foto?nombre=", PAGE_HTML)

    def test_in_place_update_and_stable_keys(self) -> None:
        for fragment in ("examStructKey", "updateExamsInPlace", '"anon" + (anonSeq++)', "thumbOrder.length > 64"):
            self.assertIn(fragment, PAGE_HTML)
        self.assertNotIn('"n" + i', PAGE_HTML)

    def test_no_html_injection_for_view_data(self) -> None:
        script = _script()
        self.assertNotIn("innerHTML", script)
        self.assertNotIn("insertAdjacentHTML", script)

    def test_script_passes_node_check(self) -> None:
        node = shutil.which("node")
        if node is None:
            self.skipTest("node no disponible")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "panel.js"
            path.write_text(_script(), encoding="utf-8")
            result = subprocess.run(
                [node, "--check", str(path)], capture_output=True, text=True, timeout=30
            )
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
