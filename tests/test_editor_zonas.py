from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


def editor():
    spec = importlib.util.spec_from_file_location("editor_zonas", Path("tools/editor_zonas.py"))
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def zones() -> dict:
    return {"mapa": {"ancho_cm": 100, "alto_cm": 100}, "responsables": [
        {"id": "A", "alias": "Responsable A"}], "por_defecto": ["A"], "zonas": [
        {"id": "uno", "nombre": "Uno", "x_cm": [0, 50], "y_cm": [0, 100], "responsables": ["A"]},
        {"id": "dos", "nombre": "Dos", "x_cm": [50, 100], "y_cm": [0, 100], "responsables": ["A"]}]}


class EditorZonasTests(unittest.TestCase):
    def test_valida_formato_real_y_detecta_solape_y_hueco(self) -> None:
        tool = editor()
        self.assertEqual(tool.layout_warnings(zones()), ())
        broken = zones(); broken["zonas"][1]["x_cm"] = [40, 80]
        warnings = tool.layout_warnings(broken)
        self.assertTrue(any("SOLAPE" in item for item in warnings))
        self.assertTrue(any("HUECO" in item for item in warnings))

    def test_guarda_solo_json_validado_por_el_cargador(self) -> None:
        tool = editor()
        with TemporaryDirectory() as directory:
            target = Path(directory) / "zonas.json"
            tool.save_zones(target, zones())
            self.assertEqual(json.loads(target.read_text(encoding="utf-8"))["zonas"][0]["id"], "uno")


class EditorHttpTests(unittest.TestCase):
    def _serve(self, path: Path, token: str = "tok"):
        import threading
        from http.server import ThreadingHTTPServer
        server = ThreadingHTTPServer(("127.0.0.1", 0), editor().make_handler(path, token))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close); self.addCleanup(server.shutdown)
        return server.server_port

    def _req(self, port, method, url, body=None, headers=None):
        import http.client
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn.request(method, url, body=body, headers=headers or {})
        response = conn.getresponse(); data = response.read().decode("utf-8")
        result = (response.status, response.getheader("Content-Type"), data); conn.close(); return result

    def test_root_is_html_and_requires_token(self) -> None:
        with TemporaryDirectory() as directory:
            port = self._serve(Path(directory) / "z.json")
            status, ctype, _ = self._req(port, "GET", "/?token=tok")
            self.assertEqual(status, 200); self.assertIn("text/html", ctype)
            self.assertEqual(self._req(port, "GET", "/?token=mal")[0], 403)

    def test_missing_file_is_clean_404(self) -> None:
        with TemporaryDirectory() as directory:
            port = self._serve(Path(directory) / "z.json")
            self.assertEqual(self._req(port, "GET", "/api/zonas", headers={"X-Editor-Token": "tok"})[0], 404)

    def test_post_needs_token_json_type_and_local_host(self) -> None:
        with TemporaryDirectory() as directory:
            target = Path(directory) / "z.json"; port = self._serve(target); body = json.dumps(zones())
            ok = {"X-Editor-Token": "tok", "Content-Type": "application/json"}
            self.assertEqual(self._req(port, "POST", "/api/zonas", body, {"Content-Type": "application/json"})[0], 403)
            self.assertEqual(self._req(port, "POST", "/api/zonas", body, {"X-Editor-Token": "tok", "Content-Type": "text/plain"})[0], 415)
            self.assertEqual(self._req(port, "POST", "/api/zonas", body, {**ok, "Origin": "http://evil.example"})[0], 403)
            self.assertEqual(self._req(port, "POST", "/api/zonas", body, {**ok, "Host": "evil.example"})[0], 403)
            self.assertFalse(target.exists())
            self.assertEqual(self._req(port, "POST", "/api/zonas", body, ok)[0], 200)
            self.assertFalse(target.with_name("z.json.tmp").exists())
            self.assertEqual(json.loads(target.read_text(encoding="utf-8"))["zonas"][0]["id"], "uno")
