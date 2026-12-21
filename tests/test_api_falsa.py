"""Pruebas de la API falsa local; no realizan llamadas de red externa."""

from __future__ import annotations

import http.client
import json
import socket
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from api_falsa import FakeApiServer  # noqa: E402


class FakeApiTests(unittest.TestCase):
    def request(self, server: FakeApiServer, path: str = "/v1/chat/completions", timeout: float = 1.0):
        connection = http.client.HTTPConnection(server.host, server.port, timeout=timeout)
        body = json.dumps({"model": "demo", "messages": [{"role": "user", "content": "hola"}]}).encode()
        try:
            connection.request("POST", path, body=body, headers={"Content-Type": "application/json"})
            response = connection.getresponse()
            return response.status, response.read()
        finally:
            connection.close()

    def test_openai_and_anthropic_formats_and_safe_request_log(self):
        with FakeApiServer(mode="siempre-residuo", seed=7) as server:
            self.assertNotEqual(server.port, 0)
            status, raw = self.request(server)
            self.assertEqual(status, 200)
            report = json.loads(json.loads(raw)["choices"][0]["message"]["content"])
            self.assertEqual(report["es_residuo"], True)
            self.assertEqual(set(report), {"es_residuo", "categoria", "suelo_seguro", "motivo", "confianza"})
            status, raw = self.request(server, "/v1/messages")
            self.assertEqual(status, 200)
            report = json.loads(json.loads(raw)["content"][0]["text"])
            self.assertEqual(report["es_residuo"], True)
            entry = server.requests[0]
            self.assertEqual(set(entry), {"method", "path", "body_size_bytes", "body_sha256"})
            self.assertNotIn("body", entry)

    def test_nunca_and_aleatorio_are_valid_and_seeded(self):
        with FakeApiServer(mode="nunca", seed=3) as server:
            _, raw = self.request(server)
            report = json.loads(json.loads(raw)["choices"][0]["message"]["content"])
            self.assertEqual(report["es_residuo"], False)
        with FakeApiServer(mode="aleatorio", seed=23) as first, FakeApiServer(mode="aleatorio", seed=23) as second:
            self.assertEqual(self.request(first)[1], self.request(second)[1])

    def test_lento_error500_and_json_roto(self):
        with FakeApiServer(mode="lento", delay_s=0.01) as server:
            self.assertEqual(self.request(server)[0], 200)
        with FakeApiServer(mode="error500") as server:
            self.assertEqual(self.request(server)[0], 500)
        with FakeApiServer(mode="json-roto") as server:
            _, raw = self.request(server)
            self.assertEqual(json.loads(raw)["choices"][0]["message"]["content"], "{json-roto")

    def test_timeout_delays_beyond_client_timeout(self):
        with FakeApiServer(mode="timeout", timeout_delay_s=0.15) as server:
            with self.assertRaises((TimeoutError, socket.timeout)):
                self.request(server, timeout=0.02)


if __name__ == "__main__":
    unittest.main()
