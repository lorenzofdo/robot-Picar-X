"""Fuzz HTTP local del mando: peticiones malformadas no derriban el servidor."""

import http.client
import random
import socket
import unittest
from types import SimpleNamespace

from robotica.teleop_server import TeleopServer


class _Controller:
    def request_stop(self, _reason): return SimpleNamespace(accepted=True, reason="OK")
    def snapshot(self): return {"modo": "MANDO"}


class FuzzTeleopServerTests(unittest.TestCase):
    def test_cuerpos_y_cabeceras_aleatorios_no_producen_500_valido(self) -> None:
        server = TeleopServer(_Controller(), host="127.0.0.1", port=0, token="token-prueba-largo")
        server.start(); self.addCleanup(server.stop)
        host, port = server.address; rng = random.Random(2606)
        for _ in range(20):
            body = bytes(rng.randrange(256) for _ in range(30))
            connection = http.client.HTTPConnection(host, port, timeout=2)
            connection.request("POST", "/api/parada", body=body, headers={"Content-Type": "application/json"})
            self.assertNotEqual(connection.getresponse().status, 500); connection.close()
        raw = socket.create_connection((host, port), timeout=2)
        raw.sendall(b"GET /api/estado HTTP/1.1\r\nHost: x\r\nX: \x00\r\n\r\n"); raw.close()
        connection = http.client.HTTPConnection(host, port, timeout=2)
        connection.request("GET", "/api/estado", headers={"X-Panel-Token": "token-prueba-largo"})
        self.assertEqual(connection.getresponse().status, 200); connection.close()
