import http.client
import json
import importlib.util
import sys
import threading
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


class DemoScreenTests(unittest.TestCase):
    def test_requires_token_and_uses_strict_csp(self):
        spec = importlib.util.spec_from_file_location("pantalla_demo", Path("tools/pantalla_demo.py"))
        module = importlib.util.module_from_spec(spec); sys.modules[spec.name] = module; spec.loader.exec_module(module)
        make_server = module.make_server
        with TemporaryDirectory() as directory:
            server = make_server(Path(directory), token="token-prueba", port=0)
            thread = threading.Thread(target=server.serve_forever); thread.start()
            try:
                connection = http.client.HTTPConnection("127.0.0.1", server.server_port)
                connection.request("GET", "/"); response = connection.getresponse()
                self.assertEqual(response.status, 401); response.read()
                connection.request("GET", "/?token=token-prueba"); response = connection.getresponse(); page = response.read().decode()
                self.assertEqual(response.status, 200); self.assertIn("default-src 'self'", response.getheader("Content-Security-Policy"))
                self.assertNotIn("innerHTML", page); self.assertNotIn("<img", page)
            finally:
                server.shutdown(); thread.join(); server.server_close()


def _module():
    spec = importlib.util.spec_from_file_location("pantalla_demo_2", Path("tools/pantalla_demo.py"))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class DemoScreenRoutingTests(unittest.TestCase):
    def _get(self, server, path, headers=None):
        connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=5)
        connection.request("GET", path, headers=headers or {})
        response = connection.getresponse()
        body = response.read()
        connection.close()
        return response.status, body

    def test_bearer_header_authorizes_and_unknown_routes_are_404(self):
        with TemporaryDirectory() as directory:
            server = _module().make_server(Path(directory), token="tok", port=0)
            thread = threading.Thread(target=server.serve_forever)
            thread.start()
            try:
                auth = {"Authorization": "Bearer tok"}
                self.assertEqual(self._get(server, "/", auth)[0], 200)
                self.assertEqual(self._get(server, "/api/estado", auth)[0], 200)
                self.assertEqual(self._get(server, "/otra", auth)[0], 404)
                self.assertEqual(self._get(server, "/../etc/passwd", auth)[0], 404)
                self.assertEqual(self._get(server, "/", {"Authorization": "Bearer mal"})[0], 401)
                self.assertEqual(self._get(server, "/?token=tok")[0], 200)
            finally:
                server.shutdown()
                thread.join()
                server.server_close()


class DemoScreenIncidentsTests(unittest.TestCase):
    def test_reads_only_last_lines_and_filters_public_fields(self):
        module = _module()
        with TemporaryDirectory() as directory:
            data = Path(directory)
            lines = [json.dumps({"incident_id": str(i), "status": "ok", "secreto": "x"}) for i in range(1000)]
            (data / "incidencias.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")
            payload = module._payload(data)
        ids = [item["incident_id"] for item in payload["incidents"]]
        self.assertLessEqual(len(ids), module.MAX_INCIDENTS)
        self.assertEqual(ids[-1], "999")
        self.assertNotIn("0", ids)
        self.assertTrue(all("secreto" not in item for item in payload["incidents"]))

    def test_tail_discards_partial_first_line_when_size_capped(self):
        module = _module()
        with TemporaryDirectory() as directory:
            path = Path(directory) / "x.jsonl"
            path.write_text("\n".join(json.dumps({"n": i}) for i in range(5000)) + "\n", encoding="utf-8")
            lines = module._tail_lines(path, max_bytes=200)
        self.assertTrue(all(json.loads(line)["n"] >= 4900 for line in lines))
        self.assertEqual(json.loads(lines[-1])["n"], 4999)
